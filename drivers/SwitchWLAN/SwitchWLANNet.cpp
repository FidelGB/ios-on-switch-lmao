// SPDX-License-Identifier: BSD-2-Clause-Patent
// en0's data path: frames between the radio's DMA buffers and IONetworkingFamily's queues, each copied once. Received
// frames go from the receive buffers into mbufs and onto the interface's input queue, one flush (one ifnet input) per
// interrupt; frames to send come from the stack's output queue through outputStart, written from the mbuf chains
// straight into the transmit buffers. The family's ifnet carries the stack's compat nexus and flowswitch, which take
// the mbufs as they are (attached, not copied). Taps, counters and link events are the family's.
#include "OriginalIOEthernetController.h"
#include "OriginalIOEthernetInterface.h"
#include <IOKit/IOLib.h>
#include <kern/clock.h>
#include <net/if.h>
#include <net/kpi_interface.h>
#include <sys/errno.h>
#include <sys/mbuf.h>
#include "SwitchWLANAddrMonitor.h"
#include "SwitchWLANNet.h"
#include "SwitchWLANStation.h"

namespace {

// IONetworkMedium.h (IONetworkingFamily 3.4): IFM_AVALID, IFM_ACTIVE.
constexpr UInt32 kIONetworkLinkValid = 0x1, kIONetworkLinkActive = 0x2;

IOEthernetController *gController;
IOEthernetInterface *gInterface;
uint32_t gRxFrames, gRxErrors, gRxNoBuffer, gTxOversize, gTxStarts, gTxBatches, gRxBatches;

uint32_t gStarted;
uint32_t gLinkUp;
uint64_t gLinkBps;
uint32_t gLinkGen;
uint32_t gLinkRatePending;
uint64_t gActiveMacPacked;

constexpr uint32_t kNetEvCap = 64u;

enum class NetEvKind : uint8_t {
    kScanDone,
    kAssociated,
    kRoamed,
    kConnectDone,
    kLinkLost,
    kMacChanged,
};

struct NetEv {
    NetEvKind kind;
    int arg;
    uint8_t mac[6];
};

NetEv gNetEvents[kNetEvCap];
uint32_t gNetEvHead;
uint32_t gNetEvTail;

// The multicast filter: the stack's groups and whether a filter wants every group.
uint8_t gGroups[SWLAN_MCAST_MAX][6];
unsigned gGroupCount;
bool gAllGroups;

uint64_t pack_mac(const uint8_t mac[6])
{
    uint64_t v = 1ULL << 63;
    for (unsigned i = 0; i < 6; ++i)
        v |= static_cast<uint64_t>(mac[i]) << (i * 8u);
    return v;
}

void report_link()
{
    IOEthernetController *controller = __atomic_load_n(&gController, __ATOMIC_ACQUIRE);
    if (!controller)
        return;
    for (;;) {
        const uint32_t gen = __atomic_load_n(&gLinkGen, __ATOMIC_ACQUIRE);
        const bool up = __atomic_load_n(&gLinkUp, __ATOMIC_ACQUIRE) != 0u;
        const uint64_t bps = __atomic_load_n(&gLinkBps, __ATOMIC_ACQUIRE);
        controller->setLinkStatus(kIONetworkLinkValid | (up ? kIONetworkLinkActive : 0), nullptr, up ? bps : 0);
        if (__atomic_load_n(&gLinkGen, __ATOMIC_ACQUIRE) == gen)
            break;
    }
}

void push_net_event(const NetEv &ev)
{
    const uint32_t head = __atomic_load_n(&gNetEvHead, __ATOMIC_RELAXED);
    const uint32_t tail = __atomic_load_n(&gNetEvTail, __ATOMIC_ACQUIRE);
    if (head - tail < kNetEvCap) {
        gNetEvents[head & (kNetEvCap - 1u)] = ev;
        __atomic_store_n(&gNetEvHead, head + 1u, __ATOMIC_RELEASE);
    }
    if (!swlan::net::signal_en0_events())
        swlan::net::drain_en0_events();
}

void push_multicast()
{
    const bool all = gAllGroups || gGroupCount > SWLAN_MCAST_MAX;
    switch_wlan_multicast(gGroups, all ? 0 : gGroupCount, all ? 1 : 0);
}

void on_host_ipv4(const uint32_t *ips_be, unsigned count)
{
    switch_wlan_host_ipv4(ips_be, count);
}

void on_host_ipv6(const uint8_t (*ips)[16], unsigned count)
{
    switch_wlan_host_ipv6(ips, count);
}

void on_addr_wake()
{
    swlan::net::signal_addr_sync();
}

constexpr unsigned kRxLoanSlots = 512;

struct RxLoanSlot {
    swlan_rx_release_fn release;
    void *context;
    uint32_t id;
};

RxLoanSlot gRxLoanSlots[kRxLoanSlots];

void rx_cluster_free(caddr_t, u_int, caddr_t arg)
{
    auto *slot = reinterpret_cast<RxLoanSlot *>(arg);
    if (slot && slot->release)
        slot->release(slot->context, slot->id);
}

// Work loop only: zero-copy receive directly from a loaned SMMU-mapped DMA buffer.
bool on_rx_loan(uint8_t *base, uint32_t offset, size_t length, size_t buffer_size, uint32_t id,
                swlan_rx_release_fn release, void *release_context)
{
    if (!gInterface || !base || !release || id >= kRxLoanSlots || length < 14 || offset > buffer_size ||
        length > buffer_size - offset)
        return false;
    mbuf_t m = swlan::net::attachRxLoan(base, offset, length, buffer_size, id, release, release_context);
    if (!m) {
        ++gRxNoBuffer;
        return false;
    }
    if (gInterface->enqueueInputPacket(m) == kIOReturnSuccess) {
        ++gRxFrames;
    } else {
        ++gRxErrors;
    }
    return true;
}

// Work loop only: a received frame onto the interface's input queue.
void on_rx(const uint8_t *eth, size_t length)
{
    if (!gInterface || length < 14)
        return;

    // Two bytes ahead of the Ethernet header put the IP header on a 4-byte boundary. The packet may come back as a
    // chain: each buffer gets only what fits in it (sheng i469: setting the whole length on the first one let the stack
    // read past that buffer's end).
    enum : size_t {
        Align = 2
    };

    mbuf_t m = nullptr;
    if (mbuf_allocpacket(MBUF_DONTWAIT, length + Align, nullptr, &m) || !m) {
        gRxNoBuffer++;
        return;
    }
    size_t done = 0;
    bool first = true;
    for (mbuf_t n = m; n; n = mbuf_next(n)) {
        size_t room = mbuf_maxlen(n) - mbuf_leadingspace(n);
        if (first) {
            if (room < Align + 14)
                break;
            mbuf_setdata(n, static_cast<uint8_t *>(mbuf_datastart(n)) + mbuf_leadingspace(n) + Align, 0);
            room -= Align;
        }
        const size_t take = length - done < room ? length - done : room;
        memcpy(mbuf_data(n), eth + done, take);
        mbuf_setlen(n, take);
        done += take;
        first = false;
    }
    if (done != length) {
        gRxNoBuffer++;
        mbuf_freem(m);
        return;
    }
    mbuf_pkthdr_setlen(m, length);
    if (gInterface->enqueueInputPacket(m) == kIOReturnSuccess) {
        ++gRxFrames;
    } else {
        ++gRxErrors;
    }
}

// Work loop, after each interrupt's frames: one input-thread wakeup for them all.
void on_rx_flush()
{
    if (gInterface && gInterface->flushInputQueue())
        ++gRxBatches;
}

// Work loop: the radio has room again (or the station is up): en0's start thread runs again.
void on_tx_ready()
{
    if (ifnet_t ifp = swlan::net::ifnet())
        ifnet_start(ifp);
}

void on_radio_scan_done()
{
    push_net_event({NetEvKind::kScanDone, 0, {}});
}

void on_radio_associated()
{
    push_net_event({NetEvKind::kAssociated, 0, {}});
}

void on_radio_roamed()
{
    push_net_event({NetEvKind::kRoamed, 0, {}});
}

void on_radio_connect_done(int result)
{
    push_net_event({NetEvKind::kConnectDone, result, {}});
}

void on_radio_link_lost(int reason)
{
    push_net_event({NetEvKind::kLinkLost, reason, {}});
}

void on_radio_mac_changed(const uint8_t mac[6])
{
    NetEv ev = {NetEvKind::kMacChanged, 0, {}};
    if (mac)
        memcpy(ev.mac, mac, 6);
    push_net_event(ev);
}

const struct swlan_events gEvents = {
    on_radio_scan_done, on_radio_associated, on_radio_connect_done, on_radio_link_lost, on_rx,
    on_rx_flush,        on_tx_ready,         on_radio_roamed,       on_rx_loan,         on_radio_mac_changed};

// Frames on their way out: written one at a time into the radio's DMA buffers (switch_wlan_tx_frames, under its
// gate), each copied once, straight from the mbuf chain. Sent and dropped frames are freed by the caller after the
// batch, outside the gate (tx_done).
struct TxCursor {
    mbuf_t next;                // not yet written
    mbuf_t sentHead, sentTail;  // written into the radio's buffers
    mbuf_t droppedHead;         // too short, too long or unreadable
    uint32_t packets, dropped;
};

size_t tx_fill(void *context, uint8_t *buffer, size_t room)
{
    auto *c = static_cast<TxCursor *>(context);
    while (mbuf_t m = c->next) {
        c->next = mbuf_nextpkt(m);
        mbuf_setnextpkt(m, nullptr);
        const size_t length = mbuf_pkthdr_len(m);
        if (length < 14 || length > room || mbuf_copydata(m, 0, length, buffer)) {
            mbuf_setnextpkt(m, c->droppedHead);
            c->droppedHead = m;
            ++c->dropped;
            continue;
        }
        if (c->sentTail) {
            mbuf_setnextpkt(c->sentTail, m);
        } else {
            c->sentHead = m;
        }
        c->sentTail = m;
        ++c->packets;
        return length;
    }
    return 0;
}

// The family counted the frames as sent when they were dequeued; the ones the radio could not take are errors.
void tx_done(const TxCursor &c)
{
    if (c.sentHead)
        mbuf_freem_list(c.sentHead);
    if (c.droppedHead)
        mbuf_freem_list(c.droppedHead);
    if (c.dropped) {
        if (ifnet_t ifp = swlan::net::ifnet())
            ifnet_stat_increment_out(ifp, 0, 0, c.dropped);
        __atomic_fetch_add(&gTxOversize, c.dropped, __ATOMIC_RELAXED);
    }
}

constexpr unsigned kTxBatch = 64;  // frames per dequeue: one gate hold and one doorbell
// Frames dequeued but not taken (the room went between the two calls: a handshake frame or AWDL took buffers): held
// here and sent first next time. Start thread only, except gTxPurge.
mbuf_t gTxHeld;
// en0's queued frames are for a network that went: the stack's queue is purged at once, what is held here at the
// start thread's next run, so none go out on the next network.
bool gTxPurge;

}  // namespace

void swlan::net::attached(IOEthernetController *controller, IOEthernetInterface *interface)
{
    __atomic_store_n(&gController, controller, __ATOMIC_RELEASE);
    __atomic_store_n(&gInterface, interface, __ATOMIC_RELEASE);
    report_link();
}

void swlan::net::attached(ifnet_t ifp)
{
    if (!ifp)
        return;
    const int err = switch_wlan_addr_monitor_start(ifp, on_host_ipv4, on_host_ipv6, on_addr_wake);
    if (err)
        IOLog("SwitchWLAN: en0 address monitor failed to start (%d)\n", err);
}

// en0 brought up (IFF_UP), on the work loop. IONetworkInterface's start thread begins halted and never calls
// outputStart until the driver starts it. The driver never stops it: stopOutputThread waits out a running outputStart,
// which may be waiting for this work loop's gate.
IOReturn swlan::net::enable(IOEthernetInterface *interface)
{
    const IOReturn r = interface->startOutputThread();
    if (r == kIOReturnSuccess) {
        IOLog("SwitchWLAN: en0 up, its output thread started\n");
    } else {
        IOLog("SwitchWLAN: en0's output thread did not start (%#x)\n", r);
    }
    return r;
}

// The start thread (one run at a time): frames from the stack's output queue into the radio, as many as it has
// buffers for. With none, kIOReturnNoResources: the family stops until tx_ready's ifnet_start, and the frames wait in
// the stack's queue meanwhile (its AQM and flow control decide what waits and what is dropped, not a full ring).
IOReturn swlan::net::output(IOEthernetInterface *interface)
{
    __atomic_fetch_add(&gTxStarts, 1u, __ATOMIC_RELAXED);
    if (__atomic_exchange_n(&gTxPurge, false, __ATOMIC_ACQ_REL) && gTxHeld) {
        mbuf_freem_list(gTxHeld);
        gTxHeld = nullptr;
    }
    for (;;) {
        const unsigned room = switch_wlan_tx_room();
        if (!room)
            return kIOReturnNoResources;
        if (!gTxHeld) {
            mbuf_t head = nullptr;
            const IOReturn r = interface->dequeueOutputPackets(room < kTxBatch ? room : kTxBatch, &head);
            if (r != kIOReturnSuccess || !head)
                return r == kIOReturnSuccess ? kIOReturnNoFrames : r;
            gTxHeld = head;
        }
        TxCursor c = {gTxHeld, nullptr, nullptr, nullptr, 0, 0};
        switch_wlan_tx_frames(tx_fill, &c, UINT32_MAX);
        gTxHeld = c.next;
        tx_done(c);
        __atomic_fetch_add(&gTxBatches, 1u, __ATOMIC_RELAXED);
        if (gTxHeld && !c.packets && !c.dropped)
            return kIOReturnNoResources;
    }
}

void swlan::net::multicast(const uint8_t (*groups)[6], unsigned count, bool all)
{
    gGroupCount = count;
    memcpy(gGroups, groups, (count < SWLAN_MCAST_MAX ? count : SWLAN_MCAST_MAX) * sizeof(gGroups[0]));
    gAllGroups = all;
    push_multicast();
}

void swlan::net::multicast_all(bool all)
{
    gAllGroups = all;
    push_multicast();
}

void swlan::net::drain_en0_events()
{
    for (;;) {
        const uint32_t tail = __atomic_load_n(&gNetEvTail, __ATOMIC_RELAXED);
        const uint32_t head = __atomic_load_n(&gNetEvHead, __ATOMIC_ACQUIRE);
        if (tail == head)
            break;
        const NetEv ev = gNetEvents[tail & (kNetEvCap - 1u)];
        __atomic_store_n(&gNetEvTail, tail + 1u, __ATOMIC_RELEASE);
        switch (ev.kind) {
        case NetEvKind::kScanDone:
            scan_done();
            break;
        case NetEvKind::kAssociated:
            associated();
            break;
        case NetEvKind::kRoamed:
            roamed();
            break;
        case NetEvKind::kConnectDone:
            connect_done(ev.arg);
            break;
        case NetEvKind::kLinkLost:
            link_lost(ev.arg);
            break;
        case NetEvKind::kMacChanged:
            mac_changed(ev.mac);
            break;
        }
    }
    if (__atomic_exchange_n(&gLinkRatePending, 0u, __ATOMIC_ACQ_REL))
        report_link();
}

void swlan::net::set_link(bool up)
{
    if (!__atomic_load_n(&gStarted, __ATOMIC_ACQUIRE))
        return;
    __atomic_store_n(&gLinkUp, up ? 1u : 0u, __ATOMIC_RELEASE);
    __atomic_fetch_add(&gLinkGen, 1u, __ATOMIC_RELEASE);
    report_link();
}

void swlan::net::purge()
{
    if (ifnet_t ifp = ifnet())
        ifnet_purge(ifp);
    __atomic_store_n(&gTxPurge, true, __ATOMIC_RELEASE);
}

bool swlan::net::set_mac(const uint8_t mac[6])
{
    if (!mac)
        return false;
    const uint64_t next = pack_mac(mac);
    const uint64_t prev = __atomic_exchange_n(&gActiveMacPacked, next, __ATOMIC_ACQ_REL);
    if (prev == next)
        return false;
    if (ifnet_t ifp = ifnet())
        ifnet_set_lladdr(ifp, mac, 6);
    return true;
}

int swlan::net::set_lladdr(void *request)
{
    const auto *ifr = static_cast<const struct ifreq *>(request);
    if (!ifr || ifr->ifr_addr.sa_len != 6)
        return EINVAL;
    const auto *mac = reinterpret_cast<const uint8_t *>(ifr->ifr_addr.sa_data);
    if ((mac[0] & 1u) != 0u || (static_cast<unsigned>(mac[0]) | mac[1] | mac[2] | mac[3] | mac[4] | mac[5]) == 0u)
        return EINVAL;
    const int r = switch_wlan_set_mac(mac);
    if (r)
        return r > 0 ? r : EINVAL;
    mac_changed(mac);
    return 0;
}

int swlan::net::get_tcp_kao_max(void *request)
{
    auto *ifr = static_cast<struct ifreq *>(request);
    if (!ifr)
        return EINVAL;
#ifdef ifr_tcp_kao_max
    ifr->ifr_tcp_kao_max = SWLAN_TCPKA_MAX_SESSIONS;
#else
    ifr->ifr_intval = static_cast<int>(SWLAN_TCPKA_MAX_SESSIONS);
#endif
    return 0;
}

ifnet_t swlan::net::ifnet()
{
    return gInterface ? gInterface->getIfnet() : nullptr;
}

unsigned swlan::net::collect_keepalives(const uint8_t src_mac[6], struct swlan_keepalive_frame *out, unsigned max_out,
                                        struct swlan_tcp_keepalive *tcp_out, unsigned tcp_max, unsigned *tcp_count)
{
    if (tcp_count)
        *tcp_count = 0;
    ifnet_t ifp = ifnet();
    const bool wantMka = out && max_out;
    const bool wantTcp = tcp_out && tcp_max;
    if (!ifp || (!wantMka && !wantTcp) || (wantMka && !src_mac))
        return 0;
    return switch_wlan_collect_keepalives(ifp, src_mac, out, max_out, tcp_out, tcp_max, tcp_count);
}

int swlan::net::notify_tcp_keepalive_timeout(const struct swlan_tcp_keepalive &ka)
{
    ifnet_t ifp = ifnet();
    if (!ifp)
        return ENXIO;
    return switch_wlan_notify_tcp_keepalive_timeout(ifp, &ka);
}

mbuf_t swlan::net::attachRxLoan(uint8_t *base, uint32_t offset, size_t length, size_t bufferSize, uint32_t id,
                                swlan_rx_release_fn release, void *releaseContext)
{
    if (!base || !release || id >= kRxLoanSlots || length < 14 || offset > bufferSize || length > bufferSize - offset)
        return nullptr;
    mbuf_t m = nullptr;
    if (mbuf_gethdr(MBUF_DONTWAIT, MBUF_TYPE_DATA, &m) || !m)
        return nullptr;
    RxLoanSlot &slot = gRxLoanSlots[id];
    slot = {release, releaseContext, id};
    if (mbuf_attachcluster(MBUF_DONTWAIT, MBUF_TYPE_DATA, &m, reinterpret_cast<caddr_t>(base), rx_cluster_free,
                           bufferSize, reinterpret_cast<caddr_t>(&slot))) {
        mbuf_freem(m);
        return nullptr;
    }
    mbuf_setdata(m, base + offset, length);
    mbuf_pkthdr_setlen(m, length);
    return m;
}

extern "C" void switch_wlan_net_counters(struct swlan_net_counters *out)
{
    out->rx_input = gRxFrames;
    out->rx_no_mbuf = gRxNoBuffer;
    out->rx_input_errors = gRxErrors;
    out->tx_oversize = __atomic_load_n(&gTxOversize, __ATOMIC_RELAXED);
    out->tx_starts = __atomic_load_n(&gTxStarts, __ATOMIC_RELAXED);
    out->tx_batches = __atomic_load_n(&gTxBatches, __ATOMIC_RELAXED);
    out->rx_batches = gRxBatches;
}

// The link's transmit PHY rate: the controller's IOLinkSpeed and the ifnet's bandwidths.
extern "C" void switch_wlan_net_rate(uint64_t bps)
{
    if (!bps || !__atomic_load_n(&gStarted, __ATOMIC_ACQUIRE))
        return;
    const uint64_t prev = __atomic_exchange_n(&gLinkBps, bps, __ATOMIC_ACQ_REL);
    if (prev == bps)
        return;
    __atomic_fetch_add(&gLinkGen, 1u, __ATOMIC_RELEASE);
    __atomic_store_n(&gLinkRatePending, 1u, __ATOMIC_RELEASE);
    if (!swlan::net::signal_en0_events()) {
        __atomic_store_n(&gLinkRatePending, 0u, __ATOMIC_RELAXED);
        report_link();
    }
}

void switch_wlan_net_start(IOService *radio, IOWorkLoop *loop, const uint8_t mac[6])
{
    if (__atomic_exchange_n(&gStarted, 1u, __ATOMIC_ACQ_REL))
        return;
    __atomic_store_n(&gActiveMacPacked, pack_mac(mac), __ATOMIC_RELEASE);
    switch_wlan_set_events(&gEvents);
    swlan::net::publish(radio, loop, mac);
}
