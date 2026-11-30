// SPDX-License-Identifier: BSD-2-Clause-Patent
// kern.switch_suspend_status (debug kernels): SC7's readiness, the last sleep and wake, and the Tegra RTC.
#include "SwitchSuspendService.h"
#if DEVELOPMENT || DEBUG
#include <IOKit/IOLib.h>
#include <string.h>
#include <sys/sysctl.h>
#include "../../kits/SwitchSysctl/SwitchSysctl.h"

extern "C" {
struct switch_wlan_wowl_status {
    bool up;
    bool associated;
    bool has_d3_mailbox;
    bool eligible;
    bool armed;
    bool awdl_active;
    uint32_t resumes;
    uint32_t fallbacks;
    uint32_t last_pci_wake;
    uint32_t last_ucode_wake;
};

__attribute__((weak)) bool switch_wlan_wowl_snapshot(struct switch_wlan_wowl_status *out)
{
    if (out)
        memset(out, 0, sizeof(*out));
    return false;
}
}

using namespace switchsuspend;

namespace {
struct sysctl_oid gSuspendStatusOid;

void sanitizeToken(const char *src, char *dst, size_t size)
{
    if (!size)
        return;
    if (!src || !*src) {
        strlcpy(dst, "none", size);
        return;
    }
    size_t i = 0;
    for (; src[i] && i + 1 < size; ++i)
        dst[i] = src[i] == ' ' ? '_' : src[i];
    dst[i] = 0;
}

int suspendStatusSysctl(struct sysctl_oid *, void *, int, struct sysctl_req *req)
{
    char line[448] = "sc7=0 blocker=starting";
    if (const SwitchSuspend *s = service())
        s->formatStatus(line, sizeof(line));
    return SYSCTL_OUT(req, line, strlen(line) + 1);
}
}  // namespace

void switchsuspend::registerStatus()
{
    if (gSuspendStatusOid.oid_name)
        return;
    switch_sysctl_oid(&gSuspendStatusOid, &sysctl__kern_children, "switch_suspend_status",
                      static_cast<int>(CTLTYPE_STRING | CTLFLAG_RD | CTLFLAG_LOCKED), suspendStatusSysctl, "A",
                      "SC7 readiness, last sleep/wake telemetry, and Tegra AO RTC status");
    sysctl_register_oid(&gSuspendStatusOid);
}

void switchsuspend::unregisterStatus()
{
    if (!gSuspendStatusOid.oid_name)
        return;
    sysctl_unregister_oid(&gSuspendStatusOid);
    gSuspendStatusOid.oid_name = nullptr;
}

void SwitchSuspend::formatStatus(char *line, size_t size) const
{
    unsigned sleepCount = 0;
    const char *reason = "none";
    const char *wakeType = "none";
    bool dark = false;
    uint64_t asleepMs = 0;
    int32_t avgMa = 0;
    bool gaugeOk = false;
    uint64_t pmcArmed = 0;
    for (unsigned tries = 0; tries < 4; ++tries) {
        const uint32_t g1 = __atomic_load_n(&statusGen, __ATOMIC_ACQUIRE);
        if (g1 & 1u)
            continue;
        sleepCount = __atomic_load_n(&sleeps, __ATOMIC_RELAXED);
        reason = __atomic_load_n(&lastReason, __ATOMIC_RELAXED);
        wakeType = __atomic_load_n(&lastWakeType, __ATOMIC_RELAXED);
        dark = __atomic_load_n(&lastDark, __ATOMIC_RELAXED);
        asleepMs = __atomic_load_n(&lastAsleepMs, __ATOMIC_RELAXED);
        avgMa = __atomic_load_n(&lastAvgMa, __ATOMIC_RELAXED);
        gaugeOk = __atomic_load_n(&lastGaugeOk, __ATOMIC_RELAXED);
        pmcArmed = __atomic_load_n(&lastPmcArmed, __ATOMIC_RELAXED);
        __atomic_thread_fence(__ATOMIC_ACQUIRE);
        if (g1 == __atomic_load_n(&statusGen, __ATOMIC_ACQUIRE))
            break;
    }
    char wakeTypeTok[32];
    sanitizeToken(wakeType, wakeTypeTok, sizeof(wakeTypeTok));
    switch_wlan_wowl_status wowl = {};
    (void)switch_wlan_wowl_snapshot(&wowl);
    snprintf(line, size,
             "sc7=%d blocker=%s sleeps=%u reason=%s wake_type=%s dark=%d asleep_ms=%llu avg_ma=%d gauge_ok=%d "
             "pmc_armed=%#llx soc_rtc=%d wowl_up=%d wowl_assoc=%d wowl_mb=%d wowl_eligible=%d wowl_armed=%d "
             "wowl_resumes=%u wowl_fallbacks=%u wowl_pci=%#x wowl_ucode=%#x awdl=%d",
             hold == 0 ? 1 : 0, blockerTag, sleepCount, reason ? reason : "none", wakeTypeTok, dark ? 1 : 0,
             static_cast<unsigned long long>(asleepMs), avgMa, gaugeOk ? 1 : 0,
             static_cast<unsigned long long>(pmcArmed), rtcUsable ? 1 : 0, wowl.up ? 1 : 0, wowl.associated ? 1 : 0,
             wowl.has_d3_mailbox ? 1 : 0, wowl.eligible ? 1 : 0, wowl.armed ? 1 : 0, wowl.resumes, wowl.fallbacks,
             wowl.last_pci_wake, wowl.last_ucode_wake, wowl.awdl_active ? 1 : 0);
}
#endif
