// SPDX-License-Identifier: BSD-2-Clause-Patent
// Every driver's sleep and wake hook, in order (SwitchSleepDevices.h, SwitchSuspend.h).
#include <IOKit/IOLib.h>
#include <IOKit/IOLocks.h>
#include <IOKit/IOPlatformExpert.h>
#include "../SwitchBattery/SwitchBattery.h"
#include "../SwitchBluetooth/SwitchBluetooth.h"
#include "../SwitchBrightness/SwitchBrightness.h"
#include "../SwitchBrightness/TegraPanel.h"
#include "../SwitchDisplayPort/SwitchDisplayPort.h"
#include "../SwitchJoyCon/SwitchJoyCon.h"
#include "../SwitchMotion/SwitchMotion.h"
#include "../SwitchNVRAM/SwitchNVRAM.h"
#include "../SwitchPower/SwitchPower.h"
#include "../SwitchUSB/SwitchPD.h"
#include "../SwitchUSB/SwitchUSB.h"
#include "../SwitchWLAN/SwitchWLANStation.h"
#include "../TegraAPBDMA/TegraAPBDMA.h"
#include "../TegraGM20B/TegraGM20BSleep.h"
#include "../TegraHost1x/TegraHost1x.h"
#include "../TegraSE/TegraSE.h"
#include "../../diagnostics/switch/SwitchPowerTrail.h"
#include "../../kernel/switch/include/switch/idle.h"
#include "SwitchSc7Wake.h"
#include "SwitchSleepDevices.h"
#include "SwitchSleepSteps.h"
#include "SwitchWake.h"

// The hooks (strong: the kernel link takes no undefined weak references; every one below is in a linked driver).
extern "C" {
void switch_block_suspend(void);
void switch_block_resume(void);
void switch_block_paging_off(void);
void switch_block_shutdown(void);
void switch_touch_suspend(void);
void switch_touch_resume(void);
// Owned by the display agent (NativeMobileDisplay/TegraDisplayPower.h).
void tegra_display_suspend(void);
void tegra_display_resume(void);
bool tegra_display_resume_mode(bool darkWake);
bool native_legacy_display_set_scanout(bool on);
void switch_audio_suspend(void);  // SwitchAudio
void switch_audio_resume(void);
void switch_buttons_suspend(void);
void switch_buttons_resume(void);
}

#if DEVELOPMENT || DEBUG
extern "C" void switch_sleep_mark(unsigned step)
{
    switch_power_trail_mark(step);
    switch_power_trail_mark_flush();
}
#endif

void switch_sleep_timed(uint8_t step, void (*hook)())
{
    switch_sleep_mark(step);
    const uint64_t start = mach_absolute_time();
    hook();
    const uint64_t us = switch_ns_since(start) / 1000;
    switch_power_journal("SwitchSuspend: %s: %llu.%03llu ms", switch_sleep_step_name(step), us / 1000, us % 1000);
}

namespace {
// Set by a wake that left the panel dark, taken by the panel's first lighting on SwitchBacklight's work loop. That loop
// changes no display power from its suspend (the first sleep step, which waits out one in progress) to its resume (the
// last wake step), so a sleep entry never overlaps it. A halt can: DisplayPort and SwitchPD then drop the late resume
// on their own work loops, where their shutdowns run.
bool gExternalDeferred;

// The dock's wake VDMs first: they withdraw its DisplayPort lanes until the dock answers, so DisplayPort's resume
// brings DPAUX1 and CEC up once, on the lanes the dock gives back.
void resumeExternal()
{
    switch_pd_dock_wake();
    switch_displayport_resume();
}
}  // namespace

extern "C" void switch_suspend_display_on(void)
{
    if (switch_external_resume_on_lighting(&gExternalDeferred))
        resumeExternal();
}

SwitchSleepWakeFlags switch_sleep_devices()
{
    switch_backlight_suspend();
    // before the display and touch: it shares LDO6 with the touch panel, and its clock is the display's frame end
    switch_sleep_timed(SWITCH_STEP_SLEEP_ALS, switch_als_suspend);
    switch_displayport_suspend();
    switch_sleep_timed(SWITCH_STEP_SLEEP_DISPLAY, tegra_display_suspend);
    switch_sleep_timed(SWITCH_STEP_SLEEP_GPU, tegra_gm20b_suspend);
    switch_sleep_timed(SWITCH_STEP_SLEEP_TOUCH, switch_touch_suspend);
    switch_sleep_timed(SWITCH_STEP_SLEEP_MOTION, switch_motion_suspend);  // IMU off, SPI4 clock off
    switch_sleep_timed(SWITCH_STEP_SLEEP_JOYCON, switch_joycon_suspend);
    switch_sleep_timed(SWITCH_STEP_SLEEP_USB, switch_usb_suspend);
    switch_sleep_mark(SWITCH_STEP_SLEEP_BLUETOOTH);
    const uint64_t at = mach_absolute_time();
    const bool btWake = switch_bluetooth_suspend();
    switch_power_journal("SwitchSuspend: sleep bluetooth: %llu us", switch_ns_since(at) / 1000);
    tegra_apbdma_suspend();
    switch_sleep_mark(SWITCH_STEP_SLEEP_WIFI);
    const uint64_t wifiAt = mach_absolute_time();
    const bool wifiWake = switch_wlan_suspend();
    const uint64_t wifiUs = switch_ns_since(wifiAt) / 1000;
    switch_power_journal("SwitchSuspend: sleep wifi: %llu.%03llu ms%s", wifiUs / 1000, wifiUs % 1000,
                         wifiWake ? " (WoWLAN armed)" : "");
    switch_sleep_timed(SWITCH_STEP_SLEEP_HOST1X,
                       tegra_nvdec_suspend);  // NVDEC, NVENC, VIC, NVJPG quiesced, then host1x
    switch_sleep_timed(SWITCH_STEP_SLEEP_AUDIO, switch_audio_suspend);
    switch_sleep_timed(SWITCH_STEP_SLEEP_THERMAL, switch_thermal_suspend);
    switch_sensors_suspend();
    switch_sleep_timed(SWITCH_STEP_SLEEP_SE, tegra_se_suspend);  // idle for BL31's context save at SYSTEM_SUSPEND
    switch_sleep_timed(SWITCH_STEP_SLEEP_NVRAM, [] {
        (void)switch_nvram_flush();
    });  // synchronous flush to Data while SD is still up
    switch_buttons_suspend();
    switch_sleep_timed(SWITCH_STEP_SLEEP_RTC, switch_rtc_suspend);
    switch_sleep_timed(SWITCH_STEP_SLEEP_BATTERY, switch_battery_suspend);  // the gauge's alert: charge-zone edges only
    return {btWake, wifiWake};
}

void switch_sleep_storage()
{
    // The journal to Data while the SD is up: what follows is in RAM only until the wake (and lost to a forced
    // power-off).
    switch_sleep_timed(SWITCH_STEP_SLEEP_JOURNAL, [] {
        switch_power_journal_suspend();
    });
    switch_sleep_timed(SWITCH_STEP_SLEEP_SD, switch_block_suspend);
}

void switch_wake_devices(bool darkWake)
{
    switch_sleep_timed(SWITCH_STEP_WAKE_SE, tegra_se_resume);
    switch_sleep_timed(SWITCH_STEP_WAKE_SD, switch_block_resume);
    switch_power_journal_resume();
    switch_sleep_timed(SWITCH_STEP_WAKE_BATTERY, switch_battery_resume);  // the normal gauge windows, a re-read
    switch_buttons_resume();
    switch_sleep_timed(SWITCH_STEP_WAKE_SENSORS, switch_sensors_resume);
    switch_sleep_timed(SWITCH_STEP_WAKE_THERMAL, switch_thermal_resume);
    switch_sleep_timed(SWITCH_STEP_WAKE_HOST1X, tegra_nvdec_resume);  // before the display, which sits behind host1x
    switch_sleep_timed(SWITCH_STEP_WAKE_GPU,
                       tegra_gm20b_resume);  // before the display: its frames go through the GPU present
    switch_sleep_timed(SWITCH_STEP_WAKE_AUDIO, switch_audio_resume);
    switch_sleep_timed(SWITCH_STEP_WAKE_WIFI, switch_wlan_resume);  // the bring-up runs on SwitchWLAN's worker
    tegra_apbdma_resume();
    switch_sleep_timed(SWITCH_STEP_WAKE_BLUETOOTH, switch_bluetooth_resume);
    switch_sleep_timed(SWITCH_STEP_WAKE_USB, switch_usb_resume);
    switch_sleep_timed(SWITCH_STEP_WAKE_JOYCON, switch_joycon_resume);
    switch_sleep_timed(SWITCH_STEP_WAKE_MOTION, switch_motion_resume);
    switch_sleep_timed(SWITCH_STEP_WAKE_TOUCH, switch_touch_resume);
    if (switch_external_resume_before_display(darkWake))
        resumeExternal();
    switch_sleep_mark(SWITCH_STEP_WAKE_DISPLAY);
    bool displayUp = false;
    {
        const uint64_t at = mach_absolute_time();
        displayUp = tegra_display_resume_mode(darkWake);
        const uint64_t us = switch_ns_since(at) / 1000;
        switch_power_journal("SwitchSuspend: %s: %llu.%03llu ms%s", switch_sleep_step_name(SWITCH_STEP_WAKE_DISPLAY),
                             us / 1000, us % 1000, darkWake ? " (dark)" : "");
    }
    if (switch_external_resume_after_display(&gExternalDeferred, darkWake, displayUp))
        resumeExternal();
    switch_sleep_timed(SWITCH_STEP_WAKE_ALS,
                       switch_als_resume);  // last: after LDO6 (touch) and the frame ends (display) are back
    switch_backlight_resume();
}

namespace {
IOLock *volatile gPagingOffLock;
volatile bool gPagingOffDone;
volatile bool gShutdownDevicesDone;
volatile bool gShutdownPanelDark;

IOLock *pagingOffLock()
{
    IOLock *lock = __atomic_load_n(&gPagingOffLock, __ATOMIC_ACQUIRE);
    if (lock)
        return lock;
    IOLock *fresh = IOLockAlloc();
    IOLock *none = nullptr;
    if (!fresh)
        return nullptr;
    if (__atomic_compare_exchange_n(&gPagingOffLock, &none, fresh, false, __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE))
        return fresh;
    IOLockFree(fresh);
    return none;
}
}  // namespace

extern "C" void switch_shutdown_paging_off(void)
{
    if (__atomic_load_n(&gPagingOffDone, __ATOMIC_ACQUIRE))
        return;
    if (IOLock *lock = pagingOffLock()) {
        IOLockLock(lock);
        if (!__atomic_load_n(&gPagingOffDone, __ATOMIC_ACQUIRE)) {
            switch_block_paging_off();
            switch_power_journal_shutdown();
            __atomic_store_n(&gPagingOffDone, true, __ATOMIC_RELEASE);
        }
        IOLockUnlock(lock);
        return;
    }
    if (__atomic_exchange_n(&gPagingOffDone, true, __ATOMIC_ACQ_REL))
        return;
    switch_block_paging_off();
    switch_power_journal_shutdown();
}

extern "C" bool switch_shutdown_devices(bool restart)
{
    (void)restart;
    if (__atomic_exchange_n(&gShutdownDevicesDone, true, __ATOMIC_ACQ_REL))
        return __atomic_load_n(&gShutdownPanelDark, __ATOMIC_ACQUIRE);
    switch_idle_set_c7_paused(true);
    switch_shutdown_paging_off();
    switch_displayport_shutdown();
    switch_als_suspend();
    const bool alreadyDark = switch_backlight_shutdown();
    bool dark = alreadyDark;
    if (!alreadyDark) {
        dark = tegra_panel_shutdown_off() == 0;
        (void)native_legacy_display_set_scanout(false);
    }
    __atomic_store_n(&gShutdownPanelDark, dark, __ATOMIC_RELEASE);
    switch_touch_suspend();
    switch_motion_suspend();
    switch_joycon_shutdown();
    switch_usb_shutdown();
    tegra_nvdec_suspend();
    switch_thermal_shutdown();
    switch_block_shutdown();
    return dark;
}
