// SPDX-License-Identifier: BSD-2-Clause-Patent
#ifndef SWITCH_CONNECTIVITY_TG_H
#define SWITCH_CONNECTIVITY_TG_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/*
 * Single-cluster clutch DF tuning (!CONFIG_SCHED_EDGE).
 *
 * Without separate E-cores, iOS's default DF WCEL (75 ms) and 6 ms starvation window
 * collapse DF under 100% FG/IN saturation: a 6 ms wall-clock window closes before the
 * other cores finish their 10 ms FG quantums, leaving DF with ~1.6-3% of total CPU.
 * Keeping DF strictly below FG (0 ms) and IN (37.5 ms) while matching FG's 10 ms
 * quantum guarantees all cores enter the window without delaying interactive UI.
 */
#define SWITCH_SCHED_CLUTCH_DF_WCEL_US    40000u
#define SWITCH_SCHED_CLUTCH_DF_QUANTUM_US 10000u

static inline bool switch_connectivity_streq(const char *a, const char *b)
{
    if (a == NULL || b == NULL) {
        return false;
    }
    while (*a != '\0' && *a == *b) {
        a++;
        b++;
    }
    return *a == '\0' && *b == '\0';
}

/*
 * Latency-sensitive wireless/network infrastructure daemons that launchd places in
 * COALITION_ROLE_SYSTEM (tg_system). Isolating each into its own thread group keeps its
 * clutch interactivity score and timeshare decay independent of noisy system daemons.
 */
static inline const char *switch_connectivity_tg_exec_name(const char *path)
{
    if (path == NULL) {
        return NULL;
    }
    const char *base = path;
    for (const char *p = path; *p != '\0'; p++) {
        if (*p == '/') {
            base = p + 1;
        }
    }
    static const char *const kNames[] = {
        "wifid", "bluetoothd", "sharingd", "wifip2pd", "mDNSResponder", "configd",
    };
    for (size_t i = 0; i < sizeof(kNames) / sizeof(kNames[0]); i++) {
        if (switch_connectivity_streq(base, kNames[i])) {
            return kNames[i];
        }
    }
    return NULL;
}

#ifdef __cplusplus
}
#endif

#endif /* SWITCH_CONNECTIVITY_TG_H */
