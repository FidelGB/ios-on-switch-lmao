// SPDX-License-Identifier: BSD-2-Clause-Patent
#ifndef SWITCH_UI_CRITICAL_TG_H
#define SWITCH_UI_CRITICAL_TG_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

static inline bool switch_ui_critical_streq(const char *a, const char *b)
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

static inline bool switch_ui_critical_tg_name(const char *name)
{
    return switch_ui_critical_streq(name, "backboardd") || switch_ui_critical_streq(name, "com.apple.backboardd") ||
           switch_ui_critical_streq(name, "SpringBoard") || switch_ui_critical_streq(name, "com.apple.SpringBoard");
}

static inline bool switch_ui_critical_exec_path(const char *path)
{
    if (path == NULL) {
        return false;
    }
    const char *base = path;
    for (const char *p = path; *p != '\0'; p++) {
        if (*p == '/') {
            base = p + 1;
        }
    }
    return switch_ui_critical_streq(base, "backboardd") || switch_ui_critical_streq(base, "SpringBoard");
}

static inline bool switch_ui_critical_wi_type(uint32_t create_flags, uint32_t type_mask, uint32_t ca_render_server,
                                              uint32_t frame_compositor)
{
    const uint32_t wi_type = create_flags & type_mask;
    return wi_type == ca_render_server || wi_type == frame_compositor;
}

/*
 * Promote a thread group to UI-critical without violating thread_group_valid_flags():
 * CRITICAL is mutually exclusive with APPLICATION/EFFICIENT/BEST_EFFORT, while
 * STRICT_TIMERS is shared and alone suffices for timer_call.c to disable coalescing slop.
 */
static inline uint32_t switch_ui_critical_promote_flags(uint32_t current_flags, uint32_t exclusive_mask,
                                                        uint32_t default_flag, uint32_t critical_flag,
                                                        uint32_t strict_timers_flag)
{
    uint32_t add = strict_timers_flag;
    if ((current_flags & exclusive_mask) == default_flag) {
        add |= critical_flag;
    }
    return add;
}

/*
 * Without CLPC/sched_edge cluster steering on single-pset T210, sched_clutch
 * otherwise ignores THREAD_GROUP_FLAGS_CRITICAL and lets UI-critical coalitions
 * drop to interactivity score 0 behind freshly woken boot daemons.
 */
static inline uint8_t switch_ui_critical_interactivity_floor(uint32_t tg_flags, uint32_t critical_flag, int bucket,
                                                             int fg_bucket, int in_bucket, int df_bucket,
                                                             uint8_t interactive_pri, uint8_t score)
{
    if ((tg_flags & critical_flag) == 0u || bucket > df_bucket) {
        return score;
    }
    uint8_t floor = score;
    if (bucket == fg_bucket || bucket == in_bucket) {
        const uint32_t max_score = (uint32_t)interactive_pri * 2u;
        floor = max_score > UINT8_MAX ? UINT8_MAX : (uint8_t)max_score;
    } else if (bucket == df_bucket) {
        floor = interactive_pri;
    }
    return score < floor ? floor : score;
}

/*
 * Bound the bucket_load term in clutch starvation ageout so dozens of runnable
 * boot buckets on a 4-core CPU cannot stretch each ageout step past ~200 ms.
 */
static inline int switch_sched_clutch_ageout_load(int bucket_load, int cpu_count)
{
    if (bucket_load <= 0) {
        return 0;
    }
    const int max_load = cpu_count > 0 ? cpu_count * 2 : 2;
    return bucket_load > max_load ? max_load : bucket_load;
}

static inline uint64_t switch_sched_clutch_interactivity_delta(uint64_t pending_delta, uint64_t thread_quantum,
                                                               int bucket_load, int cpu_count)
{
    const int effective_load = switch_sched_clutch_ageout_load(bucket_load, cpu_count);
    return pending_delta + ((uint64_t)effective_load * thread_quantum);
}

#ifdef __cplusplus
}
#endif

#endif /* SWITCH_UI_CRITICAL_TG_H */
