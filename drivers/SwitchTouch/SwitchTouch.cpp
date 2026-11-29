// SPDX-License-Identifier: BSD-2-Clause-Patent
// Nintendo Switch OLED touch screen: STMicro FingerTip S (FTM4CD60/FTM4CD50, chip id 0x3670) on I2C3 0x49, reported
// to iPadOS as a ten-finger touch screen through SwitchHIDDevice (SwitchHID.h).
//
// Hardware (switchroot tegra210b01-nx-common.dtsi fts@49; hekate bdk/input/touch.c; switchroot Linux ftm4.c):
//   * Power: hekate's hw_deinit runs touch_power_off (reset/VIO low, MAX77620 LDO6 off, I2C3 clock off), so the
//     panel is brought up from scratch as touch_power_on does: PJ7 (stm,vio-gpio) low, LDO6 2.9 V on (PMIC 0x3C on
//     I2C5), I2C3 up, PJ7 high, 10 ms.
//   * Init (touch_init, Linux fts_init): chip id at hardware register 0x0004, system reset (register 0x0028 = 0x80,
//     then the controller-ready event 0x10), finger sense mode (C3 01), sense on (93), clear the event stack (A1),
//     and the interrupt enable Linux sets and hekate (which polls) does not: register 0x002C = 0x48.
//   * Interrupt: INT on GPIO PX1, level low while the event FIFO holds events (DT IRQ_TYPE_LEVEL_LOW, IRQF_ONESHOT).
//     The action reads the event count (register 0x0023: byte 1 >> 1) and then the events (86, 8 bytes each) once, as
//     Linux fts_interrupt_handler does: two I2C transactions per interrupt (r17-touch; a third that re-read the count
//     to see the FIFO empty is gone). Events that arrive meanwhile keep INT low, so the pin fires again as soon as the
//     action returns and TegraGPIO unmasks it (enableVector clears the latch first, a still-low line latches again).
//   * Timing (r17-touch): the interrupt's filter (primary interrupt context) stamps the time INT reached the CPU and
//     raises the CPU governor; every HID report of that interrupt carries that time (switch_hid_post_at, strictly
//     increasing), the scan's own time as near as the CPU can know it, not the time the I2C reads ended. iOS's touch
//     resampling and velocity work from these stamps. Every 10 s with touches, one os_log line (never the console):
//     interrupts, reports, events, the FTM4's report interval while a contact is down, and filter->action, the count
//     read, the event read, the HID post and filter->post, mean/p99/max, with the bus's I2C interrupts per report.
//   * Contacts (r17-touch, after r8a: keyboard taps read as flicks down, the app switcher hard to reach, 4-finger
//     swipes slow to start): a palm (strength 500 or more, as Linux ftm4 and hekate) is not a contact; a contact's
//     reported point is SwitchTouchFilter.h's (r29-touch: what MultitouchHID does for Apple's screens); the edge band is
//     40 px. A second os_log line beside the stats one measures the touch-down drift, taps' raw and reported travel,
//     where edge swipes start, how far apart a 4-finger touch's contacts arrive, contact strength, palms and re-touches
//     (a contact back within 40 ms where it left).
//   * Events: byte 0 low nibble = type (3 enter, 4 leave, 5 motion), high nibble = contact 0..9; X = b1 << 4 | b3 >> 4,
//     Y = b2 << 4 | b3 & 0xf, already in the landscape frame hekate's GUI uses (stm,max_coords 1280 x 720); scaled
//     from the panel's active area (stm,max-real-coords 1264 x 704, stm,edge-offset 15) as fts_coordinates_factor.
// That landscape frame is the one the display shows iOS (NativeScanout.h and the rotate-3 console both put landscape
// pixel (x, y) at portrait row 1279 - x, column y, upright in handheld use, as hekate's GUI). Portrait-native
// (SwitchPortrait.h): iOS's screen is the portrait panel, so contacts are reported at that row and column (position).
//
// A panel that does not come up or stops answering is one log line and touch off until the screen next lights, whose
// power-on brings it up from scratch; a lost interrupt panics (a 10 s watchdog checks that a latched INT reached the
// CPU, tegra_gpio_check_delivery). There is no polled mode.
#include <IOKit/IOFilterInterruptEventSource.h>
#include <IOKit/IOLib.h>
#include <IOKit/IOService.h>
#include <IOKit/IOTimerEventSource.h>
#include <IOKit/IOWorkLoop.h>
#include <kern/clock.h>
#include <os/log.h>
#include <pexpert/pexpert.h>
#include <string.h>
#include "../ArmGIC/SwitchInterrupts.h"
#include "../TegraGPIO/TegraGPIO.h"
#include "../TegraI2C/TegraI2C.h"
#include "../SwitchJoyCon/SwitchJoyConTouch.h"
#include "../SwitchPower/SwitchPower.h"
#include "SwitchHID.h"
#include "SwitchTouch.h"
#include "SwitchTouchFilter.h"
#if SWITCH_STATS_IO
#include "SwitchTouchTrace.h"
#endif

// SwitchBrightness (SwitchBacklight.cpp): false while the panel is dark (display power off). Weak, so
// the touch screen links and reports as before without it.
extern "C" __attribute__((weak)) bool switch_display_is_on(void)
{
    return true;
}

// SwitchBrightness (SwitchALS.cpp): LDO6 also feeds the ambient light sensor's I2C side, which waits for it. Weak, as
// above.
extern "C" __attribute__((weak)) void switch_als_supply(bool)
{}

extern "C" __attribute__((weak)) void switch_joycon_note_touch_ms(uint64_t)
{}

#if defined(SWITCH_STATS_FRAME) && SWITCH_STATS_FRAME
// For NativeLegacyDisplay's touch->swap / touch->scan (below, after the driver).
static void switch_touch_note_report(uint64_t stamp);
// XNU (kernel/switch/diag/frames.c): each report, for the display's touch interaction windows and their latency;
// `changes` has kFramesBegan if a contact went down in it, kFramesEnded if one lifted (diag/latency.h's bits).
extern "C" void switch_frames_touch(uint64_t stamp, bool down, unsigned changes);
constexpr unsigned kFramesBegan = 1, kFramesEnded = 2;
#endif

namespace {
constexpr unsigned kBus = 3, kPmicBus = 5;
constexpr uint8_t kTouch = 0x49, kPmic = 0x3c;
// MAX77620 LDO6_CFG: output voltage 5:0 in 50 mV steps from 800 mV, power mode 7:6 (3 = normal); hekate
// max7762x_regulator_set_voltage / _enable (LDO6 = touch, 2.9 V).
constexpr uint8_t kLdo6Cfg = 0x2f, kLdoVoltMask = 0x3f, kLdoModeNormal = 0xc0, kLdo6Volt = (2900 - 800) / 50;

enum : uint8_t {  // FTM4 commands (hekate touch.h FTS4_CMD_*, Linux ftm4.h)
    CmdReadOneEvent = 0x85,
    CmdReadAllEvents = 0x86,
    CmdSenseOn = 0x93,
    CmdClearEvents = 0xa1,
    CmdHwReg = 0xb6,
    CmdSenseMode = 0xc3,
};

enum : uint8_t {
    EvNoEvent = 0x00,
    EvEnter = 0x03,
    EvLeave = 0x04,
    EvMotion = 0x05,
    EvReady = 0x10
};

enum : uint16_t {
    RegChipId = 0x0004,
    RegEventCount = 0x0023,
    RegReset = 0x0028,
    RegInterrupt = 0x002c
};

constexpr uint8_t kFingerMode = 0x01, kResetValue = 0x80, kInterruptEnable = 0x48;
constexpr uint16_t kChipId = 0x3670;
constexpr unsigned kEventSize = 8, kFifoDepth = 32, kSlots = kSwitchTouchSlots;
constexpr unsigned kRealMaxX = 1264, kRealMaxY = 704, kEdgeOffset = 15;
// px: ~4.8 mm on the 155 x 87 mm panel (8.26 px/mm). A swipe in from the bezel is first seen several mm in (the FTM4
// needs the pad on the glass, and the finger travels a few mm per scan), so a 3 mm band missed most of them (r8a: 2 of
// 9 touches from the edge; the app switcher hard to reach). The geometry line measures where edge swipes start.
constexpr unsigned kEdgeBand = 40;
#if DEVELOPMENT || DEBUG
constexpr uint32_t kWatchdogMS = 10000;  // with as much leeway (switch_check_after_ms): no wakeup of its own
#endif
constexpr unsigned kEmptyLimit = 64;  // interrupts in a row that found the FIFO empty: INT is stuck low
// Stationary holds pace to 16000 us (50-60 Hz inside SpringBoard's 42 ms window); active moves report 1:1 at 200 Hz.
constexpr uint32_t kStationaryReportIntervalUs = 16000;

// The touch-down drift is only measured: the largest raw distance from the first point over the first kDriftMs.
// Palm: contact strength z (Linux ftm4 / hekate: bytes 4-5 << 6 over the gain in byte 6) at kPalmStrength or more is a
// palm, as both reject it (L4T then lifts every contact; here only that one, so a gesture's fingers stay down).
constexpr unsigned kPalmStrength = 500;
#if SWITCH_STATS_IO
constexpr uint64_t kDriftMs = 30;
constexpr uint64_t kTapMs = 300, kEdgeSwipeMs = 200, kRetouchMs = 40;
constexpr uint64_t kTraceMs = 3000;  // contacts traced (SwitchTouchTrace.h): taps, flicks, swipes, a paused swipe
constexpr int kEdgeNear = 120, kEdgeSwipe = 100, kRetouchPx = 64, kTapTravel = 64;

int distance(int dx, int dy)
{
    const int ax = dx < 0 ? -dx : dx;
    const int ay = dy < 0 ? -dy : dy;
    return ax > ay ? ax + ay / 2 : ay + ax / 2;  // within 12 % of the Euclidean length, no square root
}
#endif

// Linux ftm4 fts_event_handler_type_b / hekate _touch_process_contact_event: the contact's strength.
unsigned strength(const uint8_t *event)
{
    unsigned gain = event[6] & 0x3f;
    if (gain == 1 || gain == 0x3f)
        gain = 0x40;
    return ((static_cast<unsigned>(event[4]) | static_cast<unsigned>(event[5]) << 8) << 6) / (gain + 0x40);
}

uint64_t ticksToUs(uint64_t ticks)
{
    uint64_t ns = 0;
    absolutetime_to_nanoseconds(ticks, &ns);
    return ns / 1000;
}

#if SWITCH_STATS_IO
// The FTM4's report interval is measured between interrupts that both carried contact events with a contact down in
// between; a gap this long is a finger resting still (the FTM4 reports only changes), not a report period.
constexpr uint64_t kIntervalLimitUs = 50000;

// Microsecond spans for the stats line: count, sum, min, max and a log histogram for the p99 (exact below 16 us, then
// 8 steps per octave, so a quantile is within 12.5 %; the top bucket holds everything from 2^24 us).
struct Spread {
    static constexpr unsigned kBuckets = 16 + 8 * 20;
    uint32_t n = 0, hist[kBuckets] = {};
    uint64_t sum = 0, max = 0, min = UINT64_MAX;

    static unsigned bucket(uint64_t us)
    {
        if (us < 16)
            return static_cast<unsigned>(us);
        const unsigned msb = 63u - static_cast<unsigned>(__builtin_clzll(us));
        const unsigned b = 16 + (msb - 4) * 8 + static_cast<unsigned>((us >> (msb - 3)) & 7);
        return b < kBuckets ? b : kBuckets - 1;
    }

    static uint64_t lower(unsigned b)
    {
        if (b < 16)
            return b;
        return (8ULL + (b - 16) % 8) << ((b - 16) / 8 + 1);
    }

    void add(uint64_t us)
    {
        ++n;
        sum += us;
        if (us > max)
            max = us;
        if (us < min)
            min = us;
        ++hist[bucket(us)];
    }

    uint64_t mean() const
    {
        return n ? sum / n : 0;
    }

    void reset()
    {
        n = 0;
        sum = max = 0;
        min = UINT64_MAX;
        for (uint32_t &h : hist)
            h = 0;
    }

    // The smallest bucket bound at or above `permille` of the values (never above the maximum).
    uint64_t quantile(unsigned permille) const
    {
        if (!n)
            return 0;
        const uint64_t want = (static_cast<uint64_t>(n) * permille + 999) / 1000;
        uint64_t seen = 0;
        for (unsigned b = 0; b < kBuckets; ++b) {
            seen += hist[b];
            if (seen >= want) {
                const uint64_t top = b + 1 < kBuckets ? lower(b + 1) - 1 : max;
                return top < max ? top : max;
            }
        }
        return max;
    }
};
#endif

int command(const uint8_t *bytes, size_t length)
{
    return tegra_i2c_transfer(kBus, kTouch, bytes, length, nullptr, 0);
}

int readRegister(uint16_t reg, uint8_t *buffer, size_t length)
{
    const uint8_t tx[3] = {CmdHwReg, static_cast<uint8_t>(reg >> 8), static_cast<uint8_t>(reg)};
    return tegra_i2c_transfer(kBus, kTouch, tx, sizeof(tx), buffer, length);
}

int writeRegister(uint16_t reg, uint8_t value)
{
    const uint8_t tx[4] = {CmdHwReg, static_cast<uint8_t>(reg >> 8), static_cast<uint8_t>(reg), value};
    return command(tx, sizeof(tx));
}

int eventCount(unsigned *count)
{
    uint8_t b[2] = {};
    const int err = readRegister(RegEventCount, b, sizeof(b));
    *count = err ? 0 : b[1] >> 1;
    return err;
}

uint16_t scale(unsigned raw, unsigned realMax, unsigned size)
{
    if (raw < kEdgeOffset)
        raw = kEdgeOffset;
    if (raw > realMax)
        raw = realMax;
    return static_cast<uint16_t>((raw - kEdgeOffset) * (size - 1) / (realMax - kEdgeOffset));
}
}  // namespace

// NOLINTNEXTLINE(misc-use-internal-linkage): OSDefineMetaClassAndStructors needs the class's external linkage
class SwitchTouch : public IOService {
    // NOLINTNEXTLINE(misc-explicit-constructor): IOKit's structors macro declares the metaclass constructor
    OSDeclareDefaultStructors(SwitchTouch)

        struct Contact {
        bool down;
        uint16_t x, y;  // as reported
        bool palm;      // rejected until it leaves
        switch_touch_filter::Contact filter;
#if SWITCH_STATS_IO
        int16_t startX, startY;  // raw first point
        uint64_t downAt;
        // Geometry stats: the largest raw distance from the first point (in the first kDriftMs, and over the contact),
        // whether it was reported moving, its edge swipe (the nearest edge and the first point's distance from it).
        uint16_t drift, rawTravel, reportedTravel;
        bool driftSeen, moved, edgeCandidate, edgeSwipeSeen;
        uint8_t nearEdge;
        uint16_t edgeDistance;
        // Where and when it last left (re-touch stat).
        uint64_t leftAt;
        int16_t leftX, leftY;
        SwitchTouchTrace trace;
#endif
    };

#if SWITCH_STATS_IO
    // One stats window (file comment): counts, and the spans in microseconds.
    struct Stats {
        uint64_t start = 0;  // mach time the window began
        uint32_t irqs = 0, empty = 0, reports = 0, events = 0, maxEvents = 0;
        tegra_i2c_counters i2c = {};  // the bus's counters at the window's start
        Spread wake, countRead, eventRead, post, total, interval;
        // Geometry (pixels, ms): touch-down drift, taps' raw travel, edge swipes' first point, 4-finger arrival spread,
        // contact strength; taps reported moving, re-touches, palms.
        Spread settle, tapRaw, tapReported, edgeStart, arrival, strength;
        uint32_t tapsMoved = 0, retouches = 0, palms = 0;

        void reset()
        {
            start = 0;
            irqs = empty = reports = events = maxEvents = 0;
            tapsMoved = retouches = palms = 0;
            i2c = {};
            Spread *const spreads[] = {&wake,   &countRead, &eventRead,   &post,      &total,   &interval,
                                       &settle, &tapRaw,    &tapReported, &edgeStart, &arrival, &strength};
            for (Spread *spread : spreads)
                spread->reset();
        }
    };
#endif

    enum class BringUpState : uint8_t {
        Idle,
        PowerStart,
        LdoEnable,
        BusInit,
        ReleaseReset,
        PowerReadyWait,
        ChipId,
        ResetReadyWait,
        SenseFinish,
        Running,
    };

    IOWorkLoop *loop = nullptr;
    IOFilterInterruptEventSource *irq = nullptr;
    IOTimerEventSource *timer = nullptr;
    IOService *hid = nullptr;
    Contact contacts[kSlots] = {};
    uint32_t edge = 0;     // contacts that began within kEdgeBand of a panel edge
    uint32_t changed = 0;  // contacts that went down or up since the last report
    unsigned downCount = 0;
    bool dirty = false, moved = false, lastReportMoved = false;
    bool running = false, announced = false;
    bool powered = false, alsSupplied = false;
    bool screenOff = false;     // display power off (switch_touch_display_power): stays down until the screen lights
    bool timed = false;         // reports carry the interrupt's time (switch_hid_supports_timestamps)
    bool pathsChecked = false;  // I2C3's chained and DMA paths checked (once a boot, checkPaths)
    bool singleRead = false;    // CmdReadAllEvents zero-pads past FIFO end (proven once at bring-up)
    bool singleReadChecked = false;
    BringUpState bringUpState = BringUpState::Idle;
    uint8_t bringUpLdo = 0;
    uint8_t bringUpId[7] = {};
    unsigned bringUpAttempt = 0;
    unsigned bringUpWaitTicks = 0;
    int bringUpErr = 0;
#if DEVELOPMENT || DEBUG
    bool watchdogArmed = false;
#endif
    unsigned empty = 0;
    volatile uint64_t irqStamp = 0;  // the filter's: when INT last reached the CPU (mach time)
    uint64_t reportStamp = 0;        // the interrupt's time, for the reports flush() posts now
    uint64_t lastStamp = 0;          // the last report's time: each report's is later
    uint64_t lastPostedStamp = 0;
    uint64_t pendingMoveStamp = 0;
#if SWITCH_STATS_IO
    uint64_t lastContactIrq = 0;  // the last interrupt with contact events after which a contact stayed down
    uint64_t postTicks = 0;       // this interrupt's HID posts so far
    Stats stats;
#endif

    static bool filterInterrupt(OSObject *owner, IOFilterInterruptEventSource *sender);
    static void interruptOccurred(OSObject *owner, IOInterruptEventSource *sender, int count);
    static void timerFired(OSObject *owner, IOTimerEventSource *sender);
#if SWITCH_STATS_IO
    void logStats();
    bool anyDown() const;
#endif
    void scheduleBringUp();
    void stepBringUp(IOTimerEventSource *sender);
    void bringUpFailed();
    bool pollReady();
    static bool checkPath(bool dma, const uint8_t *id, size_t size, char *why, size_t whySize);
    void checkPaths(const uint8_t *id, size_t size);
    void powerDown();
    void handle(const uint8_t *event);
    static void position(const uint8_t *event, int &x, int &y);
    void begin(Contact &contact, int x, int y, unsigned z, uint64_t now);
    bool track(Contact &contact, int x, int y, unsigned z, uint64_t now);
#if SWITCH_STATS_IO
    void noteDrift(Contact &contact);
    void ended(Contact &contact, uint64_t now);
#endif
    static void report(Contact &contact, int x, int y);
    void flush(bool force = false, uint64_t overrideStamp = 0, bool live = true);
    void releaseAll();

public:
    bool start(IOService *provider) override;
    void free() override;
    void suspend();
    void resume();
    void displayPower(bool on);
};

OSDefineMetaClassAndStructors(SwitchTouch, IOService)

    bool SwitchTouch::start(IOService *provider)
{
    if (!IOService::start(provider))
        return false;
    IOService *nub = tegra_gpio_interrupt_nub(TEGRA_GPIO_TOUCH_INT, TEGRA_GPIO_LEVEL_LOW);
    if (!nub) {
        char state[256];
        tegra_gpio_describe(TEGRA_GPIO_TOUCH_INT, state, sizeof(state));
        panic("SwitchTouch: no interrupt nub for the touch INT line (PX1): %s", state);
    }
    loop = IOWorkLoop::workLoop();
    irq = IOFilterInterruptEventSource::filterInterruptEventSource(this, &SwitchTouch::interruptOccurred,
                                                                   &SwitchTouch::filterInterrupt, nub, 0);
    timer = IOTimerEventSource::timerEventSource(this, &SwitchTouch::timerFired);
    if (!loop || !irq || !timer || loop->addEventSource(irq) != kIOReturnSuccess ||
        loop->addEventSource(timer) != kIOReturnSuccess) {
        panic("SwitchTouch: work loop setup failed");
    }
    hid = switch_hid_create(kSwitchHIDTouch, loop);
    timed = switch_hid_supports_timestamps(hid);
    if (!timed) {
        IOLog("SwitchTouch: HID reports cannot carry the interrupt's time here (SwitchHID); stamped at the post "
              "instead\n");
    }
    scheduleBringUp();  // power the panel up asynchronously on the work loop, off the caller's thread
    return true;
}

void SwitchTouch::free()
{
    if (loop) {
        if (irq)
            loop->removeEventSource(irq);
        if (timer)
            loop->removeEventSource(timer);
    }
    OSSafeReleaseNULL(irq);
    OSSafeReleaseNULL(timer);
    OSSafeReleaseNULL(loop);
    IOService::free();
}

void SwitchTouch::scheduleBringUp()
{
    bringUpState = BringUpState::PowerStart;
    bringUpAttempt = 0;
    bringUpWaitTicks = 0;
    bringUpErr = 0;
    memset(bringUpId, 0, sizeof(bringUpId));
#if DEVELOPMENT || DEBUG
    watchdogArmed = false;
#endif
    timer->setTimeoutMS(1);
}

void SwitchTouch::bringUpFailed()
{
    bringUpState = BringUpState::Idle;
    IOLog("SwitchTouch: off: FTM4 on I2C3 0x49 did not come up: I2C error %d, chip id %02x%02x (expected 3670), "
          "no controller-ready event after reset or no sensing otherwise\n",
          bringUpErr, bringUpId[1], bringUpId[2]);
}

// Polls once for the post-reset EvReady event and proves once per boot whether CmdReadAllEvents zero-pads past FIFO end
// (allowing single-transfer reads for 1-2 finger scans without a preceding RegEventCount transfer).
bool SwitchTouch::pollReady()
{
    unsigned count = 0;
    if (eventCount(&count) || !count)
        return false;
    if (!singleReadChecked && count == 1) {
        singleReadChecked = true;
        uint8_t burst[2 * kEventSize] = {};
        const uint8_t allCmd = CmdReadAllEvents;
        if (!tegra_i2c_transfer(kBus, kTouch, &allCmd, 1, burst, sizeof(burst))) {
            if (burst[0] == EvReady) {
                unsigned after = 0;
                if (burst[kEventSize] == EvNoEvent && !eventCount(&after) && after == 0) {
                    singleRead = true;
                } else {
                    IOLog("SwitchTouch: single-transfer event reads off for this boot (tail %#x, rem %u)\n",
                          burst[kEventSize], after);
                }
                return true;
            }
            return false;
        }
        IOLog("SwitchTouch: single-transfer event reads off for this boot (burst read failed)\n");
    }
    const uint8_t cmd = CmdReadOneEvent;
    uint8_t event[kEventSize] = {};
    return !tegra_i2c_transfer(kBus, kTouch, &cmd, 1, event, sizeof(event)) && event[0] == EvReady;
}

// Non-blocking bring-up state machine (hekate touch_power_on + touch_init, three attempts). LDO6 stays on after a
// failure because the ALS shares it.
void SwitchTouch::stepBringUp(IOTimerEventSource *sender)
{
    switch (bringUpState) {
    case BringUpState::PowerStart: {
        if (tegra_gpio_output(TEGRA_GPIO_TOUCH_RESET, 0))
            panic("SwitchTouch: cannot drive the touch reset line (PJ7)");
        IODelay(20);
        uint8_t ldo = 0;
        int err = tegra_i2c_init(kPmicBus);
        if (!err)
            err = tegra_i2c_read(kPmicBus, kPmic, kLdo6Cfg, &ldo, 1);
        if (!err) {
            ldo = static_cast<uint8_t>((ldo & ~static_cast<unsigned>(kLdoVoltMask)) | kLdo6Volt);
            err = tegra_i2c_write(kPmicBus, kPmic, kLdo6Cfg, &ldo, 1);
        }
        if (err) {
            IOLog("SwitchTouch: off: MAX77620 LDO6 (touch 2.9 V, I2C5 0x3c reg 0x2f) could not be enabled: I2C error "
                  "%d\n",
                  err);
            bringUpState = BringUpState::Idle;
            return;
        }
        bringUpLdo = ldo;
        bringUpState = BringUpState::LdoEnable;
        sender->setTimeoutMS(1);
        return;
    }
    case BringUpState::LdoEnable: {
        bringUpLdo |= kLdoModeNormal;
        const int err = tegra_i2c_write(kPmicBus, kPmic, kLdo6Cfg, &bringUpLdo, 1);
        if (err) {
            IOLog("SwitchTouch: off: MAX77620 LDO6 (touch 2.9 V, I2C5 0x3c reg 0x2f) could not be enabled: I2C error "
                  "%d\n",
                  err);
            bringUpState = BringUpState::Idle;
            return;
        }
        powered = true;
        bringUpState = BringUpState::BusInit;
        sender->setTimeoutMS(1);
        return;
    }
    case BringUpState::BusInit: {
        const int err = tegra_i2c_init(kBus);
        if (err)
            panic("SwitchTouch: I2C3 init failed: %d", err);
        bringUpState = BringUpState::ReleaseReset;
        sender->setTimeoutMS(1);
        return;
    }
    case BringUpState::ReleaseReset:
        tegra_gpio_output(TEGRA_GPIO_TOUCH_RESET, 1);
        bringUpWaitTicks = 0;
        bringUpState = BringUpState::PowerReadyWait;
        sender->setTimeoutMS(10);
        return;
    case BringUpState::PowerReadyWait: {
        if (bringUpWaitTicks == 0) {
            alsSupplied = true;
            switch_als_supply(true);  // LDO6 on for 12 ms or more: L4T's bh1730 waits 10 ms after its supplies
        }
        unsigned count = 0;
        if (!eventCount(&count) && count) {
            const uint8_t cmd = CmdReadOneEvent;
            uint8_t event[kEventSize] = {};
            if (!tegra_i2c_transfer(kBus, kTouch, &cmd, 1, event, sizeof(event)) && event[0] == EvReady) {
                bringUpState = BringUpState::ChipId;
                stepBringUp(sender);
                return;
            }
        }
        if (++bringUpWaitTicks <= 20) {
            sender->setTimeoutMS(1);
            return;
        }
        bringUpState = BringUpState::ChipId;
        stepBringUp(sender);
        return;
    }
    case BringUpState::ChipId:
        while (bringUpAttempt < 3) {
            bringUpErr = readRegister(RegChipId, bringUpId, sizeof(bringUpId));
            if (!bringUpErr && (static_cast<unsigned>(bringUpId[1]) << 8U | bringUpId[2]) == kChipId) {
                checkPaths(bringUpId, sizeof(bringUpId));
                bringUpErr = writeRegister(RegReset, kResetValue);
                if (!bringUpErr) {
                    bringUpWaitTicks = 0;
                    bringUpState = BringUpState::ResetReadyWait;
                    sender->setTimeoutMS(10);
                    return;
                }
            }
            ++bringUpAttempt;
        }
        bringUpFailed();
        return;
    case BringUpState::ResetReadyWait:
        if (pollReady()) {
            const uint8_t mode[2] = {CmdSenseMode, kFingerMode};
            bringUpErr = command(mode, sizeof(mode));
            if (!bringUpErr) {
                bringUpState = BringUpState::SenseFinish;
                sender->setTimeoutMS(10);
                return;
            }
            ++bringUpAttempt;
            bringUpState = BringUpState::ChipId;
            sender->setTimeoutMS(1);
            return;
        }
        if (++bringUpWaitTicks <= 20) {
            sender->setTimeoutMS(1);
            return;
        }
        ++bringUpAttempt;
        bringUpState = BringUpState::ChipId;
        sender->setTimeoutMS(1);
        return;
    case BringUpState::SenseFinish: {
        const uint8_t on = CmdSenseOn;
        const uint8_t clear = CmdClearEvents;
        bringUpErr = command(&on, 1);
        if (!bringUpErr)
            bringUpErr = command(&clear, 1);
        if (!bringUpErr)
            bringUpErr = writeRegister(RegInterrupt, kInterruptEnable);
        if (bringUpErr) {
            ++bringUpAttempt;
            bringUpState = BringUpState::ChipId;
            sender->setTimeoutMS(1);
            return;
        }
        if (!announced)
            IOLog("SwitchTouch: started (FTM4 firmware %02x%02x, config %02x/%02x)\n", bringUpId[3], bringUpId[4],
                  bringUpId[5], bringUpId[6]);
        announced = true;
        running = true;
        bringUpState = BringUpState::Running;
        irq->enable();
        return;
    }
    case BringUpState::Idle:
    case BringUpState::Running:
        return;
    }
}

// I2C3's never-booted paths (TegraI2C.h), once a boot, before any event read can use them: the chip ID block just read
// one packet per message, read again chained (one submission, one interrupt), then again with its read by DMA, must
// come back the same each time (bytes 1-6: the ID, firmware and config; byte 0 is the FTM4's dummy byte, which Linux
// ftm4 and hekate skip too). A failed check turns its path (and, for the chain, DMA with it) off for the boot with one
// line, and the bus keeps the path proven before r17-touch; nothing here panics.
bool SwitchTouch::checkPath(bool dma, const uint8_t *id, size_t size, char *why, size_t whySize)
{
    const uint8_t tx[3] = {CmdHwReg, static_cast<uint8_t>(RegChipId >> 8), static_cast<uint8_t>(RegChipId)};
    uint8_t again[8] = {};
    if (size > sizeof(again)) {
        snprintf(why, whySize, "chip ID block too long");
        return false;
    }
    const int err = dma ? tegra_i2c_transfer_dma(kBus, kTouch, tx, sizeof(tx), again, size, why, whySize)
                        : tegra_i2c_transfer_chained(kBus, kTouch, tx, sizeof(tx), again, size, why, whySize);
    if (err)
        return false;
    if (memcmp(again + 1, id + 1, size - 1) != 0) {
        snprintf(
            why, whySize,
            "chip ID block read back %02x%02x %02x%02x %02x%02x, one packet per message %02x%02x %02x%02x %02x%02x",
            again[1], again[2], again[3], again[4], again[5], again[6], id[1], id[2], id[3], id[4], id[5], id[6]);
        return false;
    }
    return true;
}

void SwitchTouch::checkPaths(const uint8_t *id, size_t size)
{
    if (pathsChecked)
        return;
    pathsChecked = true;
    char why[224] = "";
    const uint64_t began = mach_absolute_time();
    if (!checkPath(false, id, size, why, sizeof(why))) {
        IOLog("SwitchTouch: I2C3 chained reads off for this boot: %s; one packet per message, no DMA\n", why);
        return;
    }
    tegra_i2c_set_chained(kBus, true);
    const uint64_t chained = mach_absolute_time();
    if (!checkPath(true, id, size, why, sizeof(why))) {
        IOLog("SwitchTouch: I2C3 DMA off for this boot: %s; event reads by PIO\n", why);
        return;
    }
    tegra_i2c_set_dma(kBus, true);
    os_log(
        OS_LOG_DEFAULT, "SwitchTouch: I2C3 chained reads and DMA on: the chip ID block reads the same (%llu, %llu us)",
        (unsigned long long)ticksToUs(chained - began), (unsigned long long)ticksToUs(mach_absolute_time() - chained));
}

void SwitchTouch::timerFired(OSObject *owner, IOTimerEventSource *sender)
{
    auto *self = OSDynamicCast(SwitchTouch, owner);
    if (!self)
        return;
    if (self->bringUpState != BringUpState::Running) {
        self->stepBringUp(sender);
        return;
    }
#if DEVELOPMENT || DEBUG
    self->watchdogArmed = false;
#if SWITCH_STATS_IO
    self->logStats();
#endif
    tegra_gpio_check_delivery(TEGRA_GPIO_TOUCH_INT, "SwitchTouch");
    if (self->downCount > 0) {
        self->watchdogArmed = true;
        switch_check_after_ms(sender, kWatchdogMS);
    }
#else
    (void)sender;
#endif
}

// Primary interrupt context, PX1's vector (TegraGPIO::serviceBank): when INT reached the CPU, and the CPU governor to its
// top point now, so the work loop and the frame that answers this touch already run at full clock (SwitchPower.h: any
// context, a few stores). True: IOFilterInterruptEventSource masks the level pin and wakes the work loop, as the plain
// source did.
bool SwitchTouch::filterInterrupt(OSObject *owner, IOFilterInterruptEventSource *)
{
    auto *self = static_cast<SwitchTouch *>(owner);
    self->irqStamp = mach_absolute_time();
    if (switch_display_is_on())
        switch_perf_hint(SWITCH_PERF_HINT_TOUCH);
    return true;
}

// Work loop, PX1 masked until return: the event count, then that many events (Linux fts_interrupt_handler), so the
// controller releases INT unless more came meanwhile (then the pin fires again once this returns). While the panel is
// dark the events are read and dropped (a finger on a dark screen must not reach SpringBoard), and contacts that were
// down when it went dark are lifted once.
void SwitchTouch::interruptOccurred(OSObject *owner, IOInterruptEventSource *, int)
{
    auto *self = OSDynamicCast(SwitchTouch, owner);
    if (!self)
        return;
    const uint64_t irqAt = self->irqStamp;
    const uint64_t began = mach_absolute_time();
#if SWITCH_STATS_IO
    Stats &st = self->stats;
    if (!st.start) {  // a window begins with its first interrupt, before that interrupt's transfers
        st.start = began;
        tegra_i2c_get_counters(kBus, &st.i2c);
    }
#endif
    const bool shown = switch_display_is_on();
    unsigned count = 0;
    int err = 0;
    uint8_t events[kFifoDepth * kEventSize];
    const bool useSingle = self->singleRead && self->downCount <= 2;
#if SWITCH_STATS_IO
    bool readCount = false;
    uint64_t counted = began;
#endif
    if (useSingle) {
        const unsigned burst = self->downCount <= 1 ? 2u : 3u;
        const uint8_t cmd = CmdReadAllEvents;
        err = tegra_i2c_transfer(kBus, kTouch, &cmd, 1, events, static_cast<size_t>(burst) * kEventSize);
        if (!err) {
            for (unsigned i = 0; i < burst && events[i * kEventSize] != EvNoEvent; ++i)
                ++count;
            if (count == burst) {
                unsigned more = 0;
#if SWITCH_STATS_IO
                const uint64_t countStart = mach_absolute_time();
#endif
                err = eventCount(&more);
#if SWITCH_STATS_IO
                readCount = true;
                counted = began + (mach_absolute_time() - countStart);
#endif
                if (!err && more) {
                    if (more > kFifoDepth - burst)
                        more = kFifoDepth - burst;
                    err = tegra_i2c_transfer(kBus, kTouch, &cmd, 1, events + static_cast<size_t>(burst) * kEventSize,
                                             static_cast<size_t>(more) * kEventSize);
                    if (!err)
                        count += more;
                }
            }
        }
    } else {
        err = eventCount(&count);
#if SWITCH_STATS_IO
        readCount = true;
        counted = mach_absolute_time();
#endif
        if (!err && count) {
            if (count > kFifoDepth)
                count = kFifoDepth;  // the rest keep INT low: the next interrupt takes them
            const uint8_t cmd = CmdReadAllEvents;
            err = tegra_i2c_transfer(kBus, kTouch, &cmd, 1, events, static_cast<size_t>(count) * kEventSize);
        }
    }
    if (err) {
        IOLog("SwitchTouch: off: reading the FTM4 event FIFO failed: I2C error %d\n", err);
        self->powerDown();
        return;
    }
#if SWITCH_STATS_IO
    const uint64_t read = mach_absolute_time();
    self->postTicks = 0;
    const uint32_t reportsBefore = st.reports;
    bool contactEvents = false;
#endif
    self->reportStamp = irqAt && irqAt <= began ? irqAt : began;
    for (size_t i = 0; i < count; ++i) {
#if SWITCH_STATS_IO
        const uint8_t type = events[i * kEventSize] & 0x0f;
        contactEvents |= type == EvEnter || type == EvMotion || type == EvLeave;
#endif
        if (shown || events[i * kEventSize] == EvReady)
            self->handle(events + i * kEventSize);
    }
    if (shown) {
        self->flush();
    } else {
        self->releaseAll();
    }
    self->reportStamp = 0;  // reports outside an interrupt (power-down's lift) are stamped when posted
#if SWITCH_STATS_IO
    const uint64_t done = mach_absolute_time();
#endif
    if (count) {
        self->empty = 0;
    } else if (++self->empty > kEmptyLimit) {
        char state[256];
        tegra_gpio_describe(TEGRA_GPIO_TOUCH_INT, state, sizeof(state));
        IOLog("SwitchTouch: off: INT (PX1) fired %u times in a row with an empty event FIFO: %s\n", self->empty, state);
        self->empty = 0;
        self->powerDown();
        return;
    }

#if SWITCH_STATS_IO
    ++st.irqs;
    if (!count)
        ++st.empty;
    st.events += count;
    if (count > st.maxEvents)
        st.maxEvents = count;
    if (irqAt && irqAt <= began) {
        st.wake.add(ticksToUs(began - irqAt));
        if (st.reports != reportsBefore)
            st.total.add(ticksToUs(done - irqAt));
        // The FTM4's report period: from the last interrupt with contact events after which a contact stayed down.
        if (contactEvents && self->lastContactIrq && irqAt > self->lastContactIrq) {
            const uint64_t us = ticksToUs(irqAt - self->lastContactIrq);
            if (us < kIntervalLimitUs)
                st.interval.add(us);
        }
        if (contactEvents)
            self->lastContactIrq = self->anyDown() ? irqAt : 0;
    }
    if (readCount)
        st.countRead.add(ticksToUs(counted - began));
    if (count)
        st.eventRead.add(ticksToUs(read - (readCount ? counted : began)));
    if (st.reports != reportsBefore)
        st.post.add(ticksToUs(self->postTicks));
#endif
#if DEVELOPMENT || DEBUG
    if (self->running) {
#if SWITCH_STATS_IO
        const bool needWatchdog = self->downCount > 0 || st.irqs > 0;
#else
        const bool needWatchdog = self->downCount > 0;
#endif
        if (needWatchdog && !self->watchdogArmed) {
            self->watchdogArmed = true;
            switch_check_after_ms(self->timer, kWatchdogMS);
        } else if (!needWatchdog && self->watchdogArmed) {
            self->watchdogArmed = false;
            self->timer->cancelTimeout();
        }
    }
#endif
}

#if SWITCH_STATS_IO
bool SwitchTouch::anyDown() const
{
    for (const Contact &contact : contacts) {
        if (contact.down)
            return true;
    }
    return false;
}

// Work loop, from the watchdog (every 10 s): one os_log line for the window if it had an interrupt (file comment), then
// a new window. Formatted here and logged as one string (the kernel's os_log drops a message whose scalar arguments do
// not fit its 256-byte buffer; NativeLegacyDisplay noteStatsWindow).
void SwitchTouch::logStats()
{
    Stats &st = stats;
    if (!st.irqs)
        return;
    const uint64_t now = mach_absolute_time();
    const uint64_t ms = ticksToUs(now - st.start) / 1000;
    tegra_i2c_counters i2c = {};
    tegra_i2c_get_counters(kBus, &i2c);
    const uint32_t i2cIrqs = i2c.interrupts - st.i2c.interrupts;
    const uint32_t dma = i2c.dmaReads - st.i2c.dmaReads;
    char line[768];
    size_t at = 0;
    auto add = [&](const char *format, auto... values) {
        if (at < sizeof(line))
            at += static_cast<size_t>(snprintf(line + at, sizeof(line) - at, format, values...));
    };
    auto const span = [&](const char *name, const Spread &value) {
        add("%s %llu/%llu/%llu", name, static_cast<unsigned long long>(value.mean()),
            static_cast<unsigned long long>(value.quantile(990)), static_cast<unsigned long long>(value.max));
    };
    add("%llu ms: %u interrupts (%u empty), %u reports, %u events (max %u); ", static_cast<unsigned long long>(ms),
        st.irqs, st.empty, st.reports, st.events, st.maxEvents);
    if (st.interval.n) {
        const uint64_t mean = st.interval.mean();
        span("report interval", st.interval);
        add(" us mean/p99/max (min %llu, %llu.%llu Hz, %u)", static_cast<unsigned long long>(st.interval.min),
            static_cast<unsigned long long>(mean ? 1000000 / mean : 0),
            static_cast<unsigned long long>(mean ? 10000000 / mean % 10 : 0), st.interval.n);
    } else {
        add("%s", "report interval none");
    }
    span("; irq->action", st.wake);
    span(", count read", st.countRead);
    span(", event read", st.eventRead);
    span(", HID post", st.post);
    span(", irq->post", st.total);
    add(" us mean/p99/max; I2C%u %u interrupts (%u.%u per interrupt)%s, %u DMA reads%s; stamps %s", kBus, i2cIrqs,
        i2cIrqs / st.irqs, i2cIrqs * 10 / st.irqs % 10, i2c.chainOff ? " unchained" : "", dma,
        i2c.dmaOff ? " (DMA off)" : "", timed ? "irq" : "post");
    os_log(OS_LOG_DEFAULT, "SwitchTouch stats: %s", line);  // log only, never the boot console
    // The contact filter's view (file comment): what it took out of touches, and the numbers its constants answer to.
    at = 0;
    span("touch-down drift", st.settle);
    add(" px mean/p99/max (%u; first %llu ms, measured only)", st.settle.n, static_cast<unsigned long long>(kDriftMs));
    span("; taps raw travel", st.tapRaw);
    add(" px (%u, reported moving %u", st.tapRaw.n, st.tapsMoved);
    span(", reported travel", st.tapReported);
    add(" px; hysteresis %d.%d px)", switch_touch_filter::kHysteresis / switch_touch_filter::kQ,
        switch_touch_filter::kHysteresis % switch_touch_filter::kQ * 10 / switch_touch_filter::kQ);
    span("; edge swipes start", st.edgeStart);
    add(" px from the edge (%u; band %u)", st.edgeStart.n, kEdgeBand);
    span("; 4-finger arrival", st.arrival);
    add(" ms (%u)", st.arrival.n);
    span("; strength", st.strength);
    add(" (palms %u); re-touches %u", st.palms, st.retouches);
    os_log(OS_LOG_DEFAULT, "SwitchTouch geometry: %s", line);  // log only, never the boot console
    st.reset();
}
#endif

void SwitchTouch::position(const uint8_t *event, int &x, int &y)
{
    const uint16_t lx = scale(static_cast<unsigned>(event[1]) << 4U | static_cast<unsigned>(event[3]) >> 4U, kRealMaxX,
                              kSwitchTouchWidth);
    const uint16_t ly = scale(static_cast<unsigned>(event[2]) << 4U | (event[3] & 0xfU), kRealMaxY, kSwitchTouchHeight);
    // Portrait-native (SwitchHID.h): the panel's frame, as the display maps landscape pixel (x, y) to row 1279 - x, column y.
    x = SWITCH_PORTRAIT_NATIVE ? ly : lx;
    y = SWITCH_PORTRAIT_NATIVE ? static_cast<int>(kSwitchTouchWidth - 1 - lx) : ly;
}

void SwitchTouch::report(Contact &contact, int x, int y)
{
    if (x < 0) {
        x = 0;
    } else if (x >= static_cast<int>(kSwitchTouchReportWidth)) {
        x = static_cast<int>(kSwitchTouchReportWidth) - 1;
    }
    if (y < 0) {
        y = 0;
    } else if (y >= static_cast<int>(kSwitchTouchReportHeight)) {
        y = static_cast<int>(kSwitchTouchReportHeight) - 1;
    }
    contact.x = static_cast<uint16_t>(x);
    contact.y = static_cast<uint16_t>(y);
}

// Touch-down at raw (x, y): reported there; its edge flag and edge-swipe candidacy; a re-touch.
void SwitchTouch::begin(Contact &contact, int x, int y, unsigned z, uint64_t now)
{
#if SWITCH_STATS_IO
    if (contact.leftAt && now > contact.leftAt && ticksToUs(now - contact.leftAt) < kRetouchMs * 1000 &&
        distance(x - contact.leftX, y - contact.leftY) < kRetouchPx)
        ++stats.retouches;
#endif
    report(contact, x, y);
    contact.filter.begin(x, y, z, ticksToUs(now));
#if SWITCH_STATS_IO
    contact.startX = static_cast<int16_t>(x);
    contact.startY = static_cast<int16_t>(y);
    contact.downAt = now;
    contact.drift = contact.rawTravel = contact.reportedTravel = 0;
    contact.trace.start(z);
    contact.driftSeen = contact.moved = contact.edgeSwipeSeen = false;
    // The nearest edge (0 left, 1 right, 2 top, 3 bottom of the report frame) and how far the first point is from it.
    const int d[4] = {x, static_cast<int>(kSwitchTouchReportWidth) - 1 - x, y,
                      static_cast<int>(kSwitchTouchReportHeight) - 1 - y};
    unsigned nearest = 0;
    for (unsigned i = 1; i < 4; ++i)
        nearest = d[i] < d[nearest] ? i : nearest;
    contact.nearEdge = static_cast<uint8_t>(nearest);
    contact.edgeDistance = static_cast<uint16_t>(d[nearest]);
    contact.edgeCandidate = d[nearest] < kEdgeNear;
#endif
}

#if SWITCH_STATS_IO
// The touch-down drift, once a contact (after kDriftMs, or at its lift if sooner).
void SwitchTouch::noteDrift(Contact &contact)
{
    if (contact.driftSeen)
        return;
    contact.driftSeen = true;
    stats.settle.add(contact.drift);
}
#endif

// A motion to raw (x, y) at strength z: the contact's reported position (SwitchTouchFilter.h) and its stats.
bool SwitchTouch::track(Contact &contact, int x, int y, unsigned z, uint64_t now)
{
#if SWITCH_STATS_IO
    const int fromStart = distance(x - contact.startX, y - contact.startY);
    if (fromStart > contact.rawTravel)
        contact.rawTravel = static_cast<uint16_t>(fromStart);
    const uint64_t ms = now > contact.downAt ? ticksToUs(now - contact.downAt) / 1000 : 0;
    if (ms < kDriftMs) {
        if (fromStart > contact.drift)
            contact.drift = static_cast<uint16_t>(fromStart);
    } else {
        noteDrift(contact);
    }
    if (contact.edgeCandidate && !contact.edgeSwipeSeen && ms < kEdgeSwipeMs) {
        const int away[4] = {x - contact.startX, contact.startX - x, y - contact.startY, contact.startY - y};
        if (away[contact.nearEdge] >= kEdgeSwipe) {
            contact.edgeSwipeSeen = true;
            stats.edgeStart.add(contact.edgeDistance);
        }
    }
    contact.trace.add(static_cast<unsigned>(ms), x - contact.startX, y - contact.startY, z);
#endif
    if (!contact.filter.sample(x, y, z, ticksToUs(now)))
        return false;
    const uint16_t wasX = contact.x;
    const uint16_t wasY = contact.y;
    report(contact, contact.filter.x.pixel(), contact.filter.y.pixel());
    if (contact.x == wasX && contact.y == wasY)
        return false;
#if SWITCH_STATS_IO
    contact.moved = true;
    const int reported = distance(contact.x - contact.startX, contact.y - contact.startY);
    if (reported > contact.reportedTravel)
        contact.reportedTravel = static_cast<uint16_t>(reported);
#endif
    return true;
}

#if SWITCH_STATS_IO
// A contact lifted (or rejected): its drift, tap and re-touch stats.
void SwitchTouch::ended(Contact &contact, uint64_t now)
{
    noteDrift(contact);
    const uint64_t ms = contact.downAt && now >= contact.downAt ? ticksToUs(now - contact.downAt) / 1000 : UINT64_MAX;
    if (ms < kTapMs && contact.rawTravel < kTapTravel) {
        stats.tapRaw.add(contact.rawTravel);
        stats.tapReported.add(contact.reportedTravel);
        if (contact.moved)
            ++stats.tapsMoved;
    }
    if (ms < kTraceMs) {
        contact.trace.log(static_cast<unsigned>(&contact - contacts), contact.startX, contact.startY,
                          static_cast<unsigned>(ms), contact.x - contact.startX, contact.y - contact.startY);
    }
    contact.leftAt = now;
    contact.leftX = static_cast<int16_t>(contact.x);
    contact.leftY = static_cast<int16_t>(contact.y);
}
#endif

// One FIFO event. A contact that goes down and up within one batch gets each transition in its own report.
void SwitchTouch::handle(const uint8_t *event)
{
    if (event[0] == EvReady) {  // the controller reset itself (ESD): its sensing and interrupt are off again
        releaseAll();
        running = false;
        irq->disable();
#if DEVELOPMENT || DEBUG
        watchdogArmed = false;
#endif
        const uint8_t mode[2] = {CmdSenseMode, kFingerMode};
        bringUpAttempt = 0;
        if (!command(mode, sizeof(mode))) {
            bringUpState = BringUpState::SenseFinish;
            timer->setTimeoutMS(10);
        } else {
            bringUpState = BringUpState::ChipId;
            timer->setTimeoutMS(1);
        }
        return;
    }
    const uint8_t type = event[0] & 0x0f;
    const uint8_t id = event[0] >> 4;
    if (id >= kSlots || (type != EvEnter && type != EvMotion && type != EvLeave))
        return;
    Contact &contact = contacts[id];
    const uint32_t bit = 1u << id;
    const uint64_t now = reportStamp ? reportStamp : mach_absolute_time();
    if (type == EvLeave) {  // its coordinates are noise (hekate skips them too)
        contact.palm = false;
        if (!contact.down)
            return;
        if ((changed & bit) != 0 || moved)
            flush(true, (changed & bit) != 0 ? 0 : pendingMoveStamp);
        contact.down = false;
        --downCount;
        changed |= bit;
#if SWITCH_STATS_IO
        ended(contact, now);
#endif
        dirty = true;
        return;
    }
    const unsigned z = strength(event);
    if (z >= kPalmStrength) {  // a palm: lifted once if it was a contact, ignored until it leaves
#if SWITCH_STATS_IO
        if (!contact.palm)
            ++stats.palms;
#endif
        contact.palm = true;
        if (!contact.down)
            return;
        if ((changed & bit) != 0 || moved)
            flush(true, (changed & bit) != 0 ? 0 : pendingMoveStamp);
        contact.down = false;
        --downCount;
        changed |= bit;
#if SWITCH_STATS_IO
        ended(contact, now);
#endif
        dirty = true;
        return;
    }
    if (contact.palm)
        return;
    int x = 0;
    int y = 0;
    position(event, x, y);
    if (!contact.down) {
        if (type == EvMotion)
            return;  // as Linux: motion of a contact that has left is stale
        if (changed & bit)
            flush(true);
        begin(contact, x, y, z, now);
#if SWITCH_STATS_IO
        stats.strength.add(z);
#endif
        contact.down = true;
        ++downCount;
        changed |= bit;
        const bool atEdge = contact.x < kEdgeBand || contact.x >= kSwitchTouchReportWidth - kEdgeBand ||
                            contact.y < kEdgeBand || contact.y >= kSwitchTouchReportHeight - kEdgeBand;
        edge = atEdge ? edge | bit : edge & ~bit;
#if SWITCH_STATS_IO
        // The fourth contact down: how long after the earliest of the four it came.
        unsigned down = 0;
        uint64_t earliest = now;
        for (const Contact &c : contacts) {
            if (!c.down)
                continue;
            ++down;
            if (c.downAt < earliest)
                earliest = c.downAt;
        }
        if (down == 4)
            stats.arrival.add(ticksToUs(now - earliest) / 1000);
#endif
        dirty = true;
        return;
    }
    if (track(contact, x, y, z, now)) {
        moved = true;
        pendingMoveStamp = now;
    }
    dirty = true;
}

void SwitchTouch::flush(bool force, uint64_t overrideStamp, bool live)
{
    if (!dirty)
        return;
#if SWITCH_STATS_IO
    const uint64_t began = mach_absolute_time();
    uint64_t stamp = overrideStamp ? overrideStamp : (reportStamp ? reportStamp : began);
#else
    uint64_t stamp = overrideStamp ? overrideStamp : (reportStamp ? reportStamp : mach_absolute_time());
#endif
    const bool immediate = force || changed != 0 || moved || lastReportMoved || lastPostedStamp == 0;
    if (!immediate && stamp > lastPostedStamp && ticksToUs(stamp - lastPostedStamp) < kStationaryReportIntervalUs)
        return;
    if (stamp <= lastStamp)
        stamp = lastStamp + 1;
    lastStamp = stamp;
    SwitchTouchReport report = {};
    report.id = 1;
    uint8_t activeCount = 0;
    for (unsigned i = 0; i < kSlots; ++i) {
        const bool down = contacts[i].down;
        const bool active = down || ((changed & (1u << i)) != 0);
        report.slot[i].flags = static_cast<uint8_t>((active ? kSwitchTouchValid : 0U) |
                                                    (down ? (kSwitchTouchTip | kSwitchTouchInRange) : 0U));
        report.slot[i].contact = static_cast<uint8_t>(i);
        report.slot[i].x = contacts[i].x;
        report.slot[i].y = contacts[i].y;
        if (active)
            ++activeCount;
    }
    const uint64_t stampUs = ticksToUs(stamp);
    report.contactCount = activeCount;
    report.scanTime = static_cast<uint16_t>(stampUs / 100);
    switch_hid_set_edge_contacts(hid, edge);
    if (timed) {
        switch_hid_post_at(hid, &report, sizeof(report), stamp);
    } else {
        switch_hid_post(hid, &report, sizeof(report));
    }
    if (live && activeCount)
        switch_joycon_note_touch_ms(stampUs / 1000);
#if SWITCH_STATS_IO
    postTicks += mach_absolute_time() - began;
    ++stats.reports;
#endif
#if defined(SWITCH_STATS_FRAME) && SWITCH_STATS_FRAME
    if (reportStamp && switch_display_is_on()) {
        switch_touch_note_report(stamp);  // an interrupt's, on a lit screen
        bool down = false;
        unsigned changes = 0;
        for (unsigned i = 0; i < kSlots; ++i) {
            down |= contacts[i].down;
            if (changed & 1u << i)
                changes |= contacts[i].down ? kFramesBegan : kFramesEnded;
        }
        switch_frames_touch(stamp, down, changes);
    }
#endif
    lastPostedStamp = stamp;
    lastReportMoved = moved;
    changed = 0;
    moved = false;
    pendingMoveStamp = 0;
    dirty = false;
}

void SwitchTouch::releaseAll()
{
    for (unsigned i = 0; i < kSlots; ++i) {
        contacts[i].palm = false;
        if (contacts[i].down) {
            contacts[i].down = false;
            changed |= 1u << i;
            dirty = true;
        }
    }
    downCount = 0;
    moved = false;
    pendingMoveStamp = 0;
    flush(true, 0, false);
    lastPostedStamp = 0;
    lastReportMoved = false;
}

// Work loop: the panel powered off as hekate's touch_power_off (reset low, LDO6 off) with every contact lifted, the
// watchdog stopped. It comes back up from scratch by the same timer path as at start (touch_power_on, touch_init).
void SwitchTouch::powerDown()
{
    timer->cancelTimeout();
    bringUpState = BringUpState::Idle;
#if DEVELOPMENT || DEBUG
    watchdogArmed = false;
#endif
    if (!running && !powered)
        return;
    if (running) {
        irq->disable();
        releaseAll();
        running = false;
    }
#if SWITCH_STATS_IO
    lastContactIrq = 0;
#endif
    if (alsSupplied) {
        alsSupplied = false;
        switch_als_supply(false);  // first: the sensor powers down while it still has LDO6
    }
    tegra_gpio_output(TEGRA_GPIO_TOUCH_RESET, 0);
    uint8_t ldo = 0;
    if (!tegra_i2c_read(kPmicBus, kPmic, kLdo6Cfg, &ldo, 1)) {
        ldo = static_cast<uint8_t>(ldo & ~static_cast<unsigned>(kLdoModeNormal));
        (void)tegra_i2c_write(kPmicBus, kPmic, kLdo6Cfg, &ldo, 1);
    }
    powered = false;
}

// System sleep (SwitchSuspend's sleep and wake actions, thread context, I2C up). After SC7 the panel stays down while
// the screen is dark (a wake that did not light it, e.g. the RTC alarm); the next display power-on brings it up.
void SwitchTouch::suspend()
{
    loop->runAction(
        [](OSObject *owner, void *, void *, void *, void *) -> IOReturn {
            static_cast<SwitchTouch *>(owner)->powerDown();
            return kIOReturnSuccess;
        },
        this);
}

void SwitchTouch::resume()
{
    loop->runAction(
        [](OSObject *owner, void *, void *, void *, void *) -> IOReturn {
            auto *self = static_cast<SwitchTouch *>(owner);
            if (!self->screenOff)
                self->scheduleBringUp();
            return kIOReturnSuccess;
        },
        this);
}

// Display power (SwitchBacklight's work loop, thread context): down with the screen, as Linux ftm4 fts_suspend powers it
// off; back up when the screen lights, on this work loop (about 60 ms, while the panel takes about 0.5 s to wake).
void SwitchTouch::displayPower(bool on)
{
    loop->runAction(
        [](OSObject *owner, void *arg, void *, void *, void *) -> IOReturn {
            auto *self = static_cast<SwitchTouch *>(owner);
            self->screenOff = arg == nullptr;
            if (self->screenOff) {
                self->powerDown();
            } else if (!self->running && self->bringUpState == BringUpState::Idle) {
                self->scheduleBringUp();
            }
            return kIOReturnSuccess;
        },
        this, on ? this : nullptr);
}

namespace {
SwitchTouch *touch;
#if defined(SWITCH_STATS_FRAME) && SWITCH_STATS_FRAME
// The display's touch->scan stat (NativeLegacyDisplay notePresent, r17-touch): the interrupt time of the oldest report
// posted that no swap has followed since. Set by the touch work loop only while 0, taken by the display's gate.
volatile uint64_t gUnansweredReport;
#endif
}  // namespace

// A report older than the display's idle gap (kGapUs, 250 ms) when the next swap comes was a touch the screen had no
// reason to answer (nothing on it moves): taken and dropped, so it does not stand for a frame's input age.
extern "C" uint64_t switch_touch_take_report(uint64_t before)
{
#if defined(SWITCH_STATS_FRAME) && SWITCH_STATS_FRAME
    uint64_t stamp = __atomic_load_n(&gUnansweredReport, __ATOMIC_ACQUIRE);
    if (!stamp || stamp >= before)
        return 0;
    if (!__atomic_compare_exchange_n(&gUnansweredReport, &stamp, 0, false, __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE))
        return 0;
    uint64_t stale = 0;
    nanoseconds_to_absolutetime(250000000ULL, &stale);
    return before - stamp < stale ? stamp : 0;
#else
    (void)before;
    return 0;
#endif
}

#if defined(SWITCH_STATS_FRAME) && SWITCH_STATS_FRAME
static void switch_touch_note_report(uint64_t stamp)
{
    uint64_t none = 0;
    __atomic_compare_exchange_n(&gUnansweredReport, &none, stamp, false, __ATOMIC_ACQ_REL, __ATOMIC_RELAXED);
}
#endif

extern "C" void switch_touch_suspend(void)
{
    if (touch)
        touch->suspend();
}

extern "C" void switch_touch_resume(void)
{
    if (touch)
        touch->resume();
}

extern "C" void switch_touch_display_power(bool on)
{
    if (touch)
        touch->displayPower(on);
}

extern "C" int switch_touch_start(void)
{
    if (touch)
        return 0;
    IOService *resources = IOService::getResourceService();
    SwitchTouch *candidate = OSTypeAlloc(SwitchTouch);
    if (!resources || !candidate || !candidate->init() || !candidate->attach(resources) ||
        !candidate->start(resources)) {
        panic("SwitchTouch: attach or start failed");
    }
    touch = candidate;  // the attachment keeps it
    candidate->release();
    return 0;
}
