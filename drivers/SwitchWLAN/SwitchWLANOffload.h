// SPDX-License-Identifier: BSD-2-Clause-Patent
#ifndef SWITCH_WLAN_OFFLOAD_H
#define SWITCH_WLAN_OFFLOAD_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "SwitchWLANStation.h"

#ifdef __cplusplus
extern "C" {
#endif

#ifndef SWLAN_ARP_HOSTIP_MAX
#define SWLAN_ARP_HOSTIP_MAX 8
#endif

#ifndef SWLAN_ND_HOSTIP_MAX
#define SWLAN_ND_HOSTIP_MAX 8
#endif

enum {
    SWLAN_ARP_OL_AGENT = 0x01u,
    SWLAN_ARP_OL_SNOOP = 0x02u,
    SWLAN_ARP_OL_HOST_AUTO_REPLY = 0x04u,
    SWLAN_ARP_OL_PEER_AUTO_REPLY = 0x08u,
    SWLAN_ARP_OL_AWAKE = 0x0Fu,
    SWLAN_ARP_OL_WOW = 0x09u,
};

enum {
    SWLAN_PKT_FILTER_TYPE_PATTERN = 0u,
    SWLAN_PKT_FILTER_MODE_BLACKLIST = 0u,
    SWLAN_PKT_FILTER_MODE_WHITELIST = 1u,
    SWLAN_PKT_FILTER_HEADER_SIZE = 20u,
    SWLAN_PKT_FILTER_ENABLE_SIZE = 8u,
    SWLAN_PKT_FILTER_MAX_PATTERN = 58u,
    SWLAN_PKT_FILTER_MAX_BUF = 20u + 2u * 58u,
    SWLAN_PKT_FILTER_AWAKE_COUNT = 11u,
    // Firmware wowl_activate reserves filter IDs 128..255.
    SWLAN_PKT_FILTER_WOWL_MIN_ID = 128u,
};

enum {
    SWLAN_PKT_FILTER_ID_LLDP = 1u,
    SWLAN_PKT_FILTER_ID_IPX = 2u,
    SWLAN_PKT_FILTER_ID_WOL = 3u,
    SWLAN_PKT_FILTER_ID_CTP = 4u,
    SWLAN_PKT_FILTER_ID_NETBIOS_DGM = 5u,
    SWLAN_PKT_FILTER_ID_NETBIOS_NS = 6u,
    SWLAN_PKT_FILTER_ID_LLMNR_V4 = 7u,
    SWLAN_PKT_FILTER_ID_LLMNR_V6 = 8u,
    SWLAN_PKT_FILTER_ID_WSD_V4 = 9u,
    SWLAN_PKT_FILTER_ID_WSD_V6 = 10u,
    SWLAN_PKT_FILTER_ID_DROPBOX_LSP = 11u,
};

enum {
    SWLAN_WOWL_NET = 0x00000002u,
    SWLAN_WOWL_DEFAULT_MASK = 0x00000017u,
    SWLAN_WOWL_BASE_MASK = 0x0000001Fu,
    SWLAN_WOWL_GTK_FAILURE = 0x00000400u,
    SWLAN_WOWL_TCPKEEP_TIME = 0x00020000u,
    SWLAN_WOWL_TCPKEEP_DATA = 0x00100000u,
    SWLAN_WOWL_VALID_MASK = 0x0012041Fu,
};

enum {
    SWLAN_WOWL_PATTERN_MAX_COUNT = 8u,
    SWLAN_WOWL_PATTERN_MAX_LEN = 128u,
    SWLAN_WOWL_PATTERN_MAX_MASK = 16u,
    SWLAN_WOWL_PATTERN_HDR_SIZE = 28u,
    SWLAN_WOWL_PATTERN_MAX_BODY = 172u,
    SWLAN_WOWL_PATTERN_MAX_WIRE = 176u,
    SWLAN_WOWL_PATTERN_CLR_WIRE = 4u,
};

enum {
    SWLAN_MKEEP_ALIVE_VERSION = 1u,
    SWLAN_MKEEP_ALIVE_SIZE = 11u,
    SWLAN_MKEEP_ALIVE_SLOT = 0u,
    SWLAN_MKEEP_ALIVE_PERIOD_MS = 30000u,
    SWLAN_MKEEP_ALIVE_SLOT_COUNT = 4u,
    SWLAN_MKEEP_ALIVE_OFFLOAD_FIRST = 1u,
    SWLAN_MKEEP_ALIVE_OFFLOAD_COUNT = 3u,
    SWLAN_MKEEP_ALIVE_MIN_PERIOD_MS = 300u,
    SWLAN_MKEEP_ALIVE_MAX_FRAME = 128u,
    SWLAN_MKEEP_ALIVE_MAX_BUF = SWLAN_MKEEP_ALIVE_SIZE + SWLAN_MKEEP_ALIVE_MAX_FRAME,
};

enum {
    SWLAN_BCN_LI_BCN_AWAKE = 0u,
    SWLAN_BCN_LI_DTIM_AWAKE = 1u,
    SWLAN_BCN_LI_DTIM_WOW = 3u,
};

enum {
    SWLAN_TCPKA_CONN_ADD_SIZE = 116u,
    SWLAN_TCPKA_CONN_ENABLE_SIZE = 20u,
    SWLAN_TCPKA_WAKE_CAUSE_SIZE = 8u,
    SWLAN_TCPKA_MAX_PAYLOAD = 64u,
    SWLAN_TCPKA_TH_ACK = 0x0010u,
    SWLAN_TCPKA_MIN_ACK_GRACE_SEC = 5u,
    SWLAN_TCPKA_WAKE_NONE = 0u,
    SWLAN_TCPKA_WAKE_RX_DATA = 1u,
    SWLAN_TCPKA_WAKE_RX_RST = 2u,
    SWLAN_TCPKA_WAKE_TIMEOUT = 4u,
};

enum {
    SWLAN_TCPKA_RST_IMMEDIATE = -2,
};

struct __attribute__((packed)) swlan_mkeep_alive_pkt {
    uint16_t version;
    uint16_t length;
    uint32_t period_msec;
    uint16_t len_bytes;
    uint8_t keep_alive_id;
};

struct __attribute__((packed)) swlan_tcpka_conn_add {
    uint32_t reserved;
    uint16_t interval;
    uint16_t retry_interval;
    uint8_t dst_mac[6];
    uint8_t src_ip[4];
    uint8_t dst_ip[4];
    uint16_t ipid;
    uint16_t src_port;
    uint16_t dst_port;
    uint8_t ip_ttl;
    uint8_t pad[3];
    uint32_t seq;
    uint32_t ack;
    uint32_t tcpka_payload_len;
    uint16_t tcp_flags;
    uint16_t tcp_win;
    uint8_t tcpka_payload[SWLAN_TCPKA_MAX_PAYLOAD];
    int32_t rst_delay;
};

struct __attribute__((packed)) swlan_tcpka_conn_enable {
    uint32_t sess_id;
    uint32_t enable;
    uint16_t ipid;
    uint16_t pad;
    uint32_t seq;
    uint32_t ack;
};

struct __attribute__((packed)) swlan_tcpka_wake_cause {
    uint32_t sess_id;
    uint32_t cause;
};

#ifdef __cplusplus
static_assert(sizeof(struct swlan_mkeep_alive_pkt) == SWLAN_MKEEP_ALIVE_SIZE, "swlan_mkeep_alive_pkt must be 11 bytes");
static_assert(sizeof(struct swlan_tcpka_conn_add) == SWLAN_TCPKA_CONN_ADD_SIZE,
              "swlan_tcpka_conn_add must be 116 bytes");
static_assert(sizeof(struct swlan_tcpka_conn_enable) == SWLAN_TCPKA_CONN_ENABLE_SIZE,
              "swlan_tcpka_conn_enable must be 20 bytes");
static_assert(sizeof(struct swlan_tcpka_wake_cause) == SWLAN_TCPKA_WAKE_CAUSE_SIZE,
              "swlan_tcpka_wake_cause must be 8 bytes");
#else
_Static_assert(sizeof(struct swlan_mkeep_alive_pkt) == SWLAN_MKEEP_ALIVE_SIZE,
               "swlan_mkeep_alive_pkt must be 11 bytes");
_Static_assert(sizeof(struct swlan_tcpka_conn_add) == SWLAN_TCPKA_CONN_ADD_SIZE,
               "swlan_tcpka_conn_add must be 116 bytes");
_Static_assert(sizeof(struct swlan_tcpka_conn_enable) == SWLAN_TCPKA_CONN_ENABLE_SIZE,
               "swlan_tcpka_conn_enable must be 20 bytes");
_Static_assert(sizeof(struct swlan_tcpka_wake_cause) == SWLAN_TCPKA_WAKE_CAUSE_SIZE,
               "swlan_tcpka_wake_cause must be 8 bytes");
#endif

struct swlan_pkt_filter_spec {
    uint32_t id;
    uint32_t type;
    uint32_t negate_match;
    int32_t offset;
    uint32_t size_bytes;
    const uint8_t *mask;
    const uint8_t *pattern;
};

static inline void swlan_offload_put16(uint8_t *p, uint16_t v)
{
    p[0] = (uint8_t)(v & 0xFFu);
    p[1] = (uint8_t)((v >> 8) & 0xFFu);
}

static inline void swlan_offload_put32(uint8_t *p, uint32_t v)
{
    p[0] = (uint8_t)(v & 0xFFu);
    p[1] = (uint8_t)((v >> 8) & 0xFFu);
    p[2] = (uint8_t)((v >> 16) & 0xFFu);
    p[3] = (uint8_t)((v >> 24) & 0xFFu);
}

static inline uint32_t swlan_offload_be32_to_host(uint32_t be)
{
    const uint8_t *p = (const uint8_t *)&be;
    return ((uint32_t)p[0] << 24) | ((uint32_t)p[1] << 16) | ((uint32_t)p[2] << 8) | (uint32_t)p[3];
}

static inline uint16_t swlan_offload_be16(const uint8_t *p)
{
    return (uint16_t)(((uint16_t)p[0] << 8) | (uint16_t)p[1]);
}

static inline uint32_t swlan_offload_be32(const uint8_t *p)
{
    return ((uint32_t)p[0] << 24) | ((uint32_t)p[1] << 16) | ((uint32_t)p[2] << 8) | (uint32_t)p[3];
}

static inline uint32_t swlan_offload_get32(const uint8_t *p)
{
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

static inline bool swlan_cap_has(const uint8_t *cap, size_t cap_len, const char *token)
{
    if (!cap || !token)
        return false;
    size_t tlen = 0;
    while (token[tlen])
        ++tlen;
    if (!tlen)
        return false;
    size_t i = 0;
    while (i < cap_len && cap[i]) {
        while (i < cap_len && cap[i] == ' ')
            ++i;
        const size_t start = i;
        while (i < cap_len && cap[i] && cap[i] != ' ')
            ++i;
        if (i - start == tlen) {
            bool match = true;
            for (size_t k = 0; k < tlen; ++k) {
                if (cap[start + k] != (uint8_t)token[k]) {
                    match = false;
                    break;
                }
            }
            if (match)
                return true;
        }
    }
    return false;
}

static inline bool swlan_arp_ipv4_usable(uint32_t ip_be)
{
    const uint32_t host = swlan_offload_be32_to_host(ip_be);
    const uint8_t first = (uint8_t)(host >> 24);
    if (host == 0u || first == 127u || first >= 224u)
        return false;
    return true;
}

static inline bool swlan_arp_ipv4_append(uint32_t ip_be, uint32_t *out_be, unsigned *count, unsigned max_out)
{
    if (!out_be || !count || !swlan_arp_ipv4_usable(ip_be))
        return false;
    const unsigned cap = max_out < SWLAN_ARP_HOSTIP_MAX ? max_out : (unsigned)SWLAN_ARP_HOSTIP_MAX;
    if (*count >= cap)
        return false;
    for (unsigned i = 0; i < *count; ++i) {
        if (out_be[i] == ip_be)
            return false;
    }
    out_be[(*count)++] = ip_be;
    return true;
}

static inline unsigned swlan_arp_filter_ipv4(const uint32_t *in_be, size_t in_count, uint32_t *out_be, size_t max_out)
{
    if (!in_be || !out_be || !max_out)
        return 0u;
    const unsigned cap = max_out < SWLAN_ARP_HOSTIP_MAX ? (unsigned)max_out : (unsigned)SWLAN_ARP_HOSTIP_MAX;
    unsigned count = 0u;
    for (size_t i = 0; i < in_count && count < cap; ++i)
        swlan_arp_ipv4_append(in_be[i], out_be, &count, cap);
    return count;
}

static inline bool swlan_arp_ipv4_equal(const uint32_t *a, unsigned a_count, const uint32_t *b, unsigned b_count)
{
    if (a_count != b_count)
        return false;
    for (unsigned i = 0; i < a_count; ++i) {
        if (a[i] != b[i])
            return false;
    }
    return true;
}

static inline bool swlan_nd_ipv6_usable(const uint8_t ip[16])
{
    if (!ip || ip[0] == 0xFFu)
        return false;
    uint8_t prefix_or = 0u;
    for (size_t i = 0; i < 15u; ++i)
        prefix_or |= ip[i];
    if (prefix_or == 0u && ip[15] <= 1u)
        return false;
    return true;
}

static inline bool swlan_nd_ipv6_is_link_local(const uint8_t ip[16])
{
    return ip && ip[0] == 0xFEu && (ip[1] & 0xC0u) == 0x80u;
}

static inline bool swlan_nd_ipv6_bytes_equal(const uint8_t a[16], const uint8_t b[16])
{
    for (size_t i = 0; i < 16u; ++i) {
        if (a[i] != b[i])
            return false;
    }
    return true;
}

static inline bool swlan_nd_ipv6_append(const uint8_t ip[16], uint8_t (*out)[16], unsigned *count, unsigned max_out)
{
    if (!out || !count || !swlan_nd_ipv6_usable(ip))
        return false;
    const unsigned cap = max_out < SWLAN_ND_HOSTIP_MAX ? max_out : (unsigned)SWLAN_ND_HOSTIP_MAX;
    if (*count >= cap)
        return false;
    for (unsigned i = 0; i < *count; ++i) {
        if (swlan_nd_ipv6_bytes_equal(out[i], ip))
            return false;
    }
    for (size_t k = 0; k < 16u; ++k)
        out[*count][k] = ip[k];
    ++(*count);
    return true;
}

static inline unsigned swlan_nd_ipv6_prioritize(const uint8_t (*in)[16], const bool *deprecated, size_t in_count,
                                                uint8_t (*out)[16], size_t max_out)
{
    if (!in || !out || !max_out || !in_count)
        return 0u;
    const unsigned cap = max_out < SWLAN_ND_HOSTIP_MAX ? (unsigned)max_out : (unsigned)SWLAN_ND_HOSTIP_MAX;
    unsigned count = 0u;
    for (unsigned tier = 0u; tier < 3u && count < cap; ++tier) {
        for (size_t i = 0; i < in_count && count < cap; ++i) {
            const bool dep = deprecated ? deprecated[i] : false;
            const bool ll = swlan_nd_ipv6_is_link_local(in[i]);
            const unsigned entry_tier = dep ? 2u : (ll ? 0u : 1u);
            if (entry_tier != tier)
                continue;
            swlan_nd_ipv6_append(in[i], out, &count, cap);
        }
    }
    return count;
}

static inline bool swlan_nd_ipv6_equal(const uint8_t (*a)[16], unsigned a_count, const uint8_t (*b)[16],
                                       unsigned b_count)
{
    if (a_count != b_count)
        return false;
    if (a_count == 0u)
        return true;
    if (!a || !b)
        return false;
    for (unsigned i = 0; i < a_count; ++i) {
        if (!swlan_nd_ipv6_bytes_equal(a[i], b[i]))
            return false;
    }
    return true;
}

static inline size_t swlan_pkt_filter_add_size(size_t size_bytes)
{
    return (size_t)SWLAN_PKT_FILTER_HEADER_SIZE + 2u * size_bytes;
}

static inline size_t swlan_pkt_filter_add_encode(const struct swlan_pkt_filter_spec *spec, uint8_t *out, size_t out_cap)
{
    if (!spec || !out || !spec->id || spec->id >= SWLAN_PKT_FILTER_WOWL_MIN_ID)
        return 0u;
    if (!spec->size_bytes || !spec->mask || !spec->pattern)
        return 0u;
    const size_t n = spec->size_bytes;
    if (n > (SIZE_MAX - SWLAN_PKT_FILTER_HEADER_SIZE) / 2u)
        return 0u;
    const size_t encoded_size = swlan_pkt_filter_add_size(n);
    if (encoded_size > out_cap)
        return 0u;
    swlan_offload_put32(out + 0, spec->id);
    swlan_offload_put32(out + 4, spec->type);
    swlan_offload_put32(out + 8, spec->negate_match);
    swlan_offload_put32(out + 12, (uint32_t)spec->offset);
    swlan_offload_put32(out + 16, spec->size_bytes);
    for (size_t i = 0; i < n; ++i)
        out[SWLAN_PKT_FILTER_HEADER_SIZE + i] = spec->mask[i];
    for (size_t i = 0; i < n; ++i)
        out[SWLAN_PKT_FILTER_HEADER_SIZE + n + i] = spec->pattern[i];
    return encoded_size;
}

static inline size_t swlan_pkt_filter_enable_encode(uint8_t out[SWLAN_PKT_FILTER_ENABLE_SIZE], uint32_t id, bool enable)
{
    swlan_offload_put32(out + 0, id);
    swlan_offload_put32(out + 4, enable ? 1u : 0u);
    return SWLAN_PKT_FILTER_ENABLE_SIZE;
}

static inline uint32_t swlan_pkt_filter_awake_id(unsigned index)
{
    static const uint32_t kIds[SWLAN_PKT_FILTER_AWAKE_COUNT] = {
        SWLAN_PKT_FILTER_ID_LLDP,     SWLAN_PKT_FILTER_ID_IPX,         SWLAN_PKT_FILTER_ID_WOL,
        SWLAN_PKT_FILTER_ID_CTP,      SWLAN_PKT_FILTER_ID_NETBIOS_DGM, SWLAN_PKT_FILTER_ID_NETBIOS_NS,
        SWLAN_PKT_FILTER_ID_LLMNR_V4, SWLAN_PKT_FILTER_ID_LLMNR_V6,    SWLAN_PKT_FILTER_ID_WSD_V4,
        SWLAN_PKT_FILTER_ID_WSD_V6,   SWLAN_PKT_FILTER_ID_DROPBOX_LSP,
    };
    return index < SWLAN_PKT_FILTER_AWAKE_COUNT ? kIds[index] : 0u;
}

static inline size_t swlan_pkt_filter_encode_ipv4_udp(uint32_t id, const uint8_t dst_mac[6], uint16_t dst_port,
                                                      uint8_t *out, size_t out_cap, uint32_t *out_id)
{
    uint8_t mask[38];
    uint8_t pattern[38];
    for (size_t i = 0; i < sizeof(mask); ++i) {
        mask[i] = 0u;
        pattern[i] = 0u;
    }
    for (size_t i = 0; i < 6u; ++i) {
        mask[i] = 0xFFu;
        pattern[i] = dst_mac[i];
    }
    mask[12] = 0xFFu;
    mask[13] = 0xFFu;
    pattern[12] = 0x08u;
    pattern[13] = 0x00u;
    mask[14] = 0xFFu;
    pattern[14] = 0x45u;
    mask[23] = 0xFFu;
    pattern[23] = 17u;
    mask[36] = 0xFFu;
    mask[37] = 0xFFu;
    pattern[36] = (uint8_t)(dst_port >> 8);
    pattern[37] = (uint8_t)(dst_port & 0xFFu);

    const struct swlan_pkt_filter_spec spec = {
        id, SWLAN_PKT_FILTER_TYPE_PATTERN, 0u, 0, (uint32_t)sizeof(mask), mask, pattern,
    };
    if (out_id)
        *out_id = id;
    return swlan_pkt_filter_add_encode(&spec, out, out_cap);
}

static inline size_t swlan_pkt_filter_encode_ipv6_udp(uint32_t id, const uint8_t dst_mac[6], uint16_t dst_port,
                                                      uint8_t *out, size_t out_cap, uint32_t *out_id)
{
    uint8_t mask[58];
    uint8_t pattern[58];
    for (size_t i = 0; i < sizeof(mask); ++i) {
        mask[i] = 0u;
        pattern[i] = 0u;
    }
    for (size_t i = 0; i < 6u; ++i) {
        mask[i] = 0xFFu;
        pattern[i] = dst_mac[i];
    }
    mask[12] = 0xFFu;
    mask[13] = 0xFFu;
    pattern[12] = 0x86u;
    pattern[13] = 0xDDu;
    mask[20] = 0xFFu;
    pattern[20] = 17u;
    mask[56] = 0xFFu;
    mask[57] = 0xFFu;
    pattern[56] = (uint8_t)(dst_port >> 8);
    pattern[57] = (uint8_t)(dst_port & 0xFFu);

    const struct swlan_pkt_filter_spec spec = {
        id, SWLAN_PKT_FILTER_TYPE_PATTERN, 0u, 0, (uint32_t)sizeof(mask), mask, pattern,
    };
    if (out_id)
        *out_id = id;
    return swlan_pkt_filter_add_encode(&spec, out, out_cap);
}

static inline size_t swlan_pkt_filter_awake_encode(unsigned index, uint8_t *out, size_t out_cap, uint32_t *out_id)
{
    static const uint8_t kEthTypeMask[2] = {0xFFu, 0xFFu};
    static const uint8_t kEthTypes[4][2] = {
        {0x88u, 0xCCu},  // LLDP
        {0x81u, 0x37u},  // IPX/NetWare
        {0x08u, 0x42u},  // Raw Wake-on-LAN
        {0x90u, 0x00u},  // Ethernet CTP/Loopback
    };
    static const uint8_t kBcastMac[6] = {0xFFu, 0xFFu, 0xFFu, 0xFFu, 0xFFu, 0xFFu};
    static const uint8_t kLlmnrV4Mac[6] = {0x01u, 0x00u, 0x5Eu, 0x00u, 0x00u, 0xFCu};  // 224.0.0.252
    static const uint8_t kLlmnrV6Mac[6] = {0x33u, 0x33u, 0x00u, 0x01u, 0x00u, 0x03u};  // ff02::1:3
    static const uint8_t kWsdV4Mac[6] = {0x01u, 0x00u, 0x5Eu, 0x7Fu, 0xFFu, 0xFAu};    // 239.255.255.250
    static const uint8_t kWsdV6Mac[6] = {0x33u, 0x33u, 0x00u, 0x00u, 0x00u, 0x0Cu};    // ff02::c

    if (index < 4u) {
        const struct swlan_pkt_filter_spec spec = {
            swlan_pkt_filter_awake_id(index), SWLAN_PKT_FILTER_TYPE_PATTERN, 0u, 12, 2u, kEthTypeMask, kEthTypes[index],
        };
        if (out_id)
            *out_id = spec.id;
        return swlan_pkt_filter_add_encode(&spec, out, out_cap);
    }

    switch (swlan_pkt_filter_awake_id(index)) {
    case SWLAN_PKT_FILTER_ID_NETBIOS_DGM:
        return swlan_pkt_filter_encode_ipv4_udp(SWLAN_PKT_FILTER_ID_NETBIOS_DGM, kBcastMac, 138u, out, out_cap, out_id);
    case SWLAN_PKT_FILTER_ID_NETBIOS_NS:
        return swlan_pkt_filter_encode_ipv4_udp(SWLAN_PKT_FILTER_ID_NETBIOS_NS, kBcastMac, 137u, out, out_cap, out_id);
    case SWLAN_PKT_FILTER_ID_LLMNR_V4:
        return swlan_pkt_filter_encode_ipv4_udp(SWLAN_PKT_FILTER_ID_LLMNR_V4, kLlmnrV4Mac, 5355u, out, out_cap, out_id);
    case SWLAN_PKT_FILTER_ID_LLMNR_V6:
        return swlan_pkt_filter_encode_ipv6_udp(SWLAN_PKT_FILTER_ID_LLMNR_V6, kLlmnrV6Mac, 5355u, out, out_cap, out_id);
    case SWLAN_PKT_FILTER_ID_WSD_V4:
        return swlan_pkt_filter_encode_ipv4_udp(SWLAN_PKT_FILTER_ID_WSD_V4, kWsdV4Mac, 3702u, out, out_cap, out_id);
    case SWLAN_PKT_FILTER_ID_WSD_V6:
        return swlan_pkt_filter_encode_ipv6_udp(SWLAN_PKT_FILTER_ID_WSD_V6, kWsdV6Mac, 3702u, out, out_cap, out_id);
    case SWLAN_PKT_FILTER_ID_DROPBOX_LSP:
        return swlan_pkt_filter_encode_ipv4_udp(SWLAN_PKT_FILTER_ID_DROPBOX_LSP, kBcastMac, 17500u, out, out_cap,
                                                out_id);
    default:
        break;
    }

    if (out_id)
        *out_id = 0u;
    return 0u;
}

static inline uint32_t swlan_wowl_mask(uint32_t requested_flags, bool secured)
{
    uint32_t mask = requested_flags & SWLAN_WOWL_BASE_MASK;
    if (!mask)
        mask = SWLAN_WOWL_DEFAULT_MASK;
    if (secured)
        mask |= SWLAN_WOWL_GTK_FAILURE;
    return mask & SWLAN_WOWL_VALID_MASK;
}

static inline size_t swlan_wowl_pattern_clr_encode(uint8_t out[SWLAN_WOWL_PATTERN_CLR_WIRE])
{
    if (!out)
        return 0u;
    out[0] = (uint8_t)'c';
    out[1] = (uint8_t)'l';
    out[2] = (uint8_t)'r';
    out[3] = 0u;
    return SWLAN_WOWL_PATTERN_CLR_WIRE;
}

static inline size_t swlan_wowl_pattern_add_encode(uint32_t id, uint32_t offset, const uint8_t *pattern, uint32_t len,
                                                   uint8_t *out, size_t out_cap)
{
    if (!pattern || !out || len == 0u || len > SWLAN_WOWL_PATTERN_MAX_LEN)
        return 0u;
    const uint32_t masksize = (len + 7u) / 8u;
    const uint32_t patternoffset = SWLAN_WOWL_PATTERN_HDR_SIZE + masksize;
    const size_t body_len = (size_t)patternoffset + (size_t)len;
    const size_t wire_len = 4u + body_len;
    if (wire_len > out_cap)
        return 0u;
    out[0] = (uint8_t)'a';
    out[1] = (uint8_t)'d';
    out[2] = (uint8_t)'d';
    out[3] = 0u;
    swlan_offload_put32(out + 4u, masksize);
    swlan_offload_put32(out + 8u, offset);
    swlan_offload_put32(out + 12u, patternoffset);
    swlan_offload_put32(out + 16u, len);
    swlan_offload_put32(out + 20u, id);
    swlan_offload_put32(out + 24u, 0u);
    swlan_offload_put32(out + 28u, 0u);
    const uint32_t full_bytes = len / 8u;
    const uint32_t rem_bits = len & 7u;
    for (uint32_t i = 0u; i < full_bytes; ++i)
        out[4u + SWLAN_WOWL_PATTERN_HDR_SIZE + i] = 0xFFu;
    if (rem_bits)
        out[4u + SWLAN_WOWL_PATTERN_HDR_SIZE + full_bytes] = (uint8_t)((1u << rem_bits) - 1u);
    for (uint32_t i = 0u; i < len; ++i)
        out[4u + patternoffset + i] = pattern[i];
    return wire_len;
}

static inline size_t swlan_mkeep_alive_null_encode(uint8_t out[SWLAN_MKEEP_ALIVE_SIZE], uint8_t keep_alive_id,
                                                   uint32_t period_msec)
{
    swlan_offload_put16(out + 0, SWLAN_MKEEP_ALIVE_VERSION);
    swlan_offload_put16(out + 2, SWLAN_MKEEP_ALIVE_SIZE);
    swlan_offload_put32(out + 4, period_msec);
    swlan_offload_put16(out + 8, 0u);
    out[10] = keep_alive_id;
    return SWLAN_MKEEP_ALIVE_SIZE;
}

static inline size_t swlan_mkeep_alive_frame_encode(uint8_t *out, size_t out_cap, uint8_t keep_alive_id,
                                                    uint32_t period_msec, const uint8_t *eth, size_t eth_len)
{
    if (!out || keep_alive_id >= SWLAN_MKEEP_ALIVE_SLOT_COUNT)
        return 0u;
    if (period_msec == 0u) {
        if (out_cap < SWLAN_MKEEP_ALIVE_SIZE)
            return 0u;
        return swlan_mkeep_alive_null_encode(out, keep_alive_id, 0u);
    }
    if (period_msec < SWLAN_MKEEP_ALIVE_MIN_PERIOD_MS || !eth || eth_len < 14u || eth_len > SWLAN_MKEEP_ALIVE_MAX_FRAME)
        return 0u;
    const size_t encoded_size = SWLAN_MKEEP_ALIVE_SIZE + eth_len;
    if (out_cap < encoded_size)
        return 0u;
    swlan_offload_put16(out + 0, SWLAN_MKEEP_ALIVE_VERSION);
    swlan_offload_put16(out + 2, (uint16_t)encoded_size);
    swlan_offload_put32(out + 4, period_msec);
    swlan_offload_put16(out + 8, (uint16_t)eth_len);
    out[10] = keep_alive_id;
    for (size_t i = 0u; i < eth_len; ++i)
        out[SWLAN_MKEEP_ALIVE_SIZE + i] = eth[i];
    return encoded_size;
}

static inline size_t swlan_keepalive_frame_build_eth(uint8_t *out_eth, size_t out_cap, const uint8_t dst_mac[6],
                                                     const uint8_t src_mac[6], uint16_t ethertype,
                                                     const uint8_t *ip_pkt, size_t ip_len)
{
    if (!out_eth || !dst_mac || !src_mac || !ip_pkt || ip_len == 0u || ip_len > SWLAN_MKEEP_ALIVE_MAX_FRAME - 14u)
        return 0u;
    const size_t frame_len = 14u + ip_len;
    if (out_cap < frame_len)
        return 0u;
    for (size_t i = 0u; i < 6u; ++i)
        out_eth[i] = dst_mac[i];
    for (size_t i = 0u; i < 6u; ++i)
        out_eth[6u + i] = src_mac[i];
    out_eth[12] = (uint8_t)(ethertype >> 8);
    out_eth[13] = (uint8_t)(ethertype & 0xFFu);
    for (size_t i = 0u; i < ip_len; ++i)
        out_eth[14u + i] = ip_pkt[i];
    return frame_len;
}

// Both xnu-10063 and xnu-12377 tcp_fill_keepalive_offload_frames store t_keepidle and t_keepintvl
// in TCP_RETRANSHZ (1000 Hz / ms) ticks without dividing by TCP_RETRANSHZ.
static inline uint16_t swlan_tcpka_xnu_ticks_to_sec(uint16_t ticks_ms)
{
    if (ticks_ms == 0u)
        return 0u;
    return (uint16_t)(((uint32_t)ticks_ms + 999u) / 1000u);
}

static inline bool swlan_tcpka_parse_ipv4_probe(const uint8_t *ip, size_t ip_len, const uint8_t dst_mac[6],
                                                uint16_t xnu_interval_ms, uint16_t xnu_keep_retry_ms, uint8_t keep_cnt,
                                                struct swlan_tcp_keepalive *out)
{
    if (!ip || !dst_mac || !out || ip_len < 40u)
        return false;
    if (((unsigned)dst_mac[0] | dst_mac[1] | dst_mac[2] | dst_mac[3] | dst_mac[4] | dst_mac[5]) == 0u)
        return false;
    if ((ip[0] >> 4) != 4u)
        return false;
    const size_t ihl = (size_t)(ip[0] & 0x0Fu) * 4u;
    if (ihl < 20u || ip_len < ihl + 20u)
        return false;
    if (ip[9] != 6u)
        return false;

    const uint8_t *tcp = ip + ihl;
    const uint16_t src_port = swlan_offload_be16(tcp + 0u);
    const uint16_t dst_port = swlan_offload_be16(tcp + 2u);
    if (src_port == 0u || dst_port == 0u)
        return false;
    if (swlan_offload_be32(ip + 12u) == 0u || swlan_offload_be32(ip + 16u) == 0u)
        return false;

    const uint16_t interval_sec = swlan_tcpka_xnu_ticks_to_sec(xnu_interval_ms);
    if (interval_sec == 0u)
        return false;
    const uint16_t retry_step_sec = swlan_tcpka_xnu_ticks_to_sec(xnu_keep_retry_ms);
    uint16_t retry_total_sec = 0u;
    if (retry_step_sec > 0u) {
        const uint32_t retries = keep_cnt ? (uint32_t)keep_cnt : 1u;
        uint32_t retry_sec = (uint32_t)interval_sec + retries * (uint32_t)retry_step_sec;
        if (retry_sec > 0xFFFFu)
            retry_sec = 0xFFFFu;
        retry_total_sec = (uint16_t)retry_sec;
    }

    for (size_t i = 0u; i < 6u; ++i)
        out->dst_mac[i] = dst_mac[i];
    for (size_t i = 0u; i < 4u; ++i) {
        out->src_ip[i] = ip[12u + i];
        out->dst_ip[i] = ip[16u + i];
    }
    out->src_port = src_port;
    out->dst_port = dst_port;
    out->ipid = swlan_offload_be16(ip + 4u);
    out->tcp_win = swlan_offload_be16(tcp + 14u);
    out->tcp_flags = (uint16_t)(tcp[13] & 0x3Fu);
    if (out->tcp_flags == 0u)
        out->tcp_flags = SWLAN_TCPKA_TH_ACK;
    out->interval_sec = interval_sec;
    out->retry_interval_sec = retry_total_sec;
    out->ip_ttl = ip[8];
    out->pad = 0u;
    // XNU tcp_make_keepalive_frame(is_probe=TRUE) sets th_seq = htonl(snd_una - 1); BCM4356A3
    // tcpka_build_pkt transmits seq - 1 when payload_len == 0 and replies to peer probes with seq.
    out->seq = swlan_offload_be32(tcp + 4u) + 1u;
    out->ack = swlan_offload_be32(tcp + 8u);
    return true;
}

static inline size_t swlan_tcpka_conn_add_encode(const struct swlan_tcp_keepalive *ka, uint8_t *out, size_t out_cap)
{
    if (!ka || !out || out_cap < SWLAN_TCPKA_CONN_ADD_SIZE)
        return 0u;
    if (ka->src_port == 0u || ka->dst_port == 0u)
        return 0u;
    if (((unsigned)ka->dst_mac[0] | ka->dst_mac[1] | ka->dst_mac[2] | ka->dst_mac[3] | ka->dst_mac[4] |
         ka->dst_mac[5]) == 0u)
        return 0u;
    if (((unsigned)ka->src_ip[0] | ka->src_ip[1] | ka->src_ip[2] | ka->src_ip[3]) == 0u ||
        ((unsigned)ka->dst_ip[0] | ka->dst_ip[1] | ka->dst_ip[2] | ka->dst_ip[3]) == 0u)
        return 0u;

    // Firmware fires periodic probes when cnt == interval (interval + 1 s) and skips TX when 0.
    uint16_t wire_interval = 0u;
    if (ka->interval_sec > 0u)
        wire_interval = ka->interval_sec > 1u ? (uint16_t)(ka->interval_sec - 1u) : 1u;

    // Firmware increments retry_cnt from enable and resets it only on matching RX ACK, so a non-zero
    // retry_interval must exceed wire_interval to avoid timing out before the first probe is sent.
    uint16_t wire_retry = 0u;
    if (ka->retry_interval_sec > 0u) {
        uint32_t retry = ka->retry_interval_sec > 1u ? (uint32_t)ka->retry_interval_sec - 1u : 1u;
        if (wire_interval > 0u) {
            const uint32_t min_retry = (uint32_t)wire_interval + SWLAN_TCPKA_MIN_ACK_GRACE_SEC;
            if (retry < min_retry)
                retry = min_retry;
        }
        if (retry > 0xFFFFu)
            retry = 0xFFFFu;
        wire_retry = (uint16_t)retry;
    }

    for (size_t i = 0u; i < SWLAN_TCPKA_CONN_ADD_SIZE; ++i)
        out[i] = 0u;

    swlan_offload_put32(out + 0x00u, 0u);
    swlan_offload_put16(out + 0x04u, wire_interval);
    swlan_offload_put16(out + 0x06u, wire_retry);
    for (size_t i = 0u; i < 6u; ++i)
        out[0x08u + i] = ka->dst_mac[i];
    for (size_t i = 0u; i < 4u; ++i) {
        out[0x0Eu + i] = ka->src_ip[i];
        out[0x12u + i] = ka->dst_ip[i];
    }
    swlan_offload_put16(out + 0x16u, ka->ipid);
    swlan_offload_put16(out + 0x18u, ka->src_port);
    swlan_offload_put16(out + 0x1Au, ka->dst_port);
    out[0x1Cu] = ka->ip_ttl;
    swlan_offload_put32(out + 0x20u, ka->seq);
    swlan_offload_put32(out + 0x24u, ka->ack);
    // Keep payload_len == 0: avoids the stock firmware session-list head bug and sends RFC 1122 probes.
    swlan_offload_put32(out + 0x28u, 0u);
    const uint16_t flags = (uint16_t)(ka->tcp_flags & 0x003Fu);
    swlan_offload_put16(out + 0x2Cu, flags ? flags : SWLAN_TCPKA_TH_ACK);
    swlan_offload_put16(out + 0x2Eu, ka->tcp_win);
    swlan_offload_put32(out + 0x70u, (uint32_t)(int32_t)SWLAN_TCPKA_RST_IMMEDIATE);
    return SWLAN_TCPKA_CONN_ADD_SIZE;
}

static inline size_t swlan_tcpka_conn_enable_encode(uint32_t sess_id, bool enable, uint8_t *out, size_t out_cap)
{
    if (!out || out_cap < SWLAN_TCPKA_CONN_ENABLE_SIZE || sess_id == 0u || sess_id > SWLAN_TCPKA_MAX_SESSIONS)
        return 0u;
    for (size_t i = 0u; i < SWLAN_TCPKA_CONN_ENABLE_SIZE; ++i)
        out[i] = 0u;
    swlan_offload_put32(out + 0x00u, sess_id);
    swlan_offload_put32(out + 0x04u, enable ? 1u : 0u);
    return SWLAN_TCPKA_CONN_ENABLE_SIZE;
}

static inline bool swlan_tcpka_wake_cause_decode(const uint8_t *buf, size_t len, uint32_t *out_sess_id,
                                                 uint32_t *out_cause)
{
    if (!buf || len < SWLAN_TCPKA_WAKE_CAUSE_SIZE || !out_sess_id || !out_cause)
        return false;
    *out_sess_id = swlan_offload_get32(buf + 0u);
    *out_cause = swlan_offload_get32(buf + 4u);
    return true;
}

#ifdef __cplusplus
}
#endif

#endif
