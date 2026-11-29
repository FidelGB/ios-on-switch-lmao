// SPDX-License-Identifier: BSD-2-Clause-Patent
#include <gtest/gtest.h>

#include <cstdint>
#include <string>

#include "bazel/testing/source_text.h"
#include "switch/ui_critical_tg.h"

namespace {

using switch_ios::test::Block;
using switch_ios::test::CodeText;
using switch_ios::test::SourceText;

constexpr uint32_t kTgDefault = 0x0u;
constexpr uint32_t kTgEfficient = 0x1u;
constexpr uint32_t kTgApplication = 0x2u;
constexpr uint32_t kTgCritical = 0x4u;
constexpr uint32_t kTgBestEffort = 0x8u;
constexpr uint32_t kTgStrictTimers = 0x400u;
constexpr uint32_t kTgExclusiveMask = kTgEfficient | kTgApplication | kTgCritical | kTgBestEffort;

constexpr uint32_t kWiTypeMask = 0xF0000000u;
constexpr uint32_t kWiDefault = 0x00000000u;
constexpr uint32_t kWiCaRenderServer = 0x10000000u;
constexpr uint32_t kWiAudioClient = 0x20000000u;
constexpr uint32_t kWiFrameCompositor = 0x90000000u;

TEST(SwitchUiCriticalTg, MatchesExpectedThreadGroupNames)
{
    EXPECT_TRUE(switch_ui_critical_tg_name("backboardd"));
    EXPECT_TRUE(switch_ui_critical_tg_name("com.apple.backboardd"));
    EXPECT_TRUE(switch_ui_critical_tg_name("SpringBoard"));
    EXPECT_TRUE(switch_ui_critical_tg_name("com.apple.SpringBoard"));

    EXPECT_FALSE(switch_ui_critical_tg_name(nullptr));
    EXPECT_FALSE(switch_ui_critical_tg_name(""));
    EXPECT_FALSE(switch_ui_critical_tg_name("backboardd-helper"));
    EXPECT_FALSE(switch_ui_critical_tg_name("SpringBoardServices"));
    EXPECT_FALSE(switch_ui_critical_tg_name("mediaserverd"));
    EXPECT_FALSE(switch_ui_critical_tg_name("com.apple.WebKit.WebContent"));
}

TEST(SwitchUiCriticalTg, MatchesExpectedExecBasenames)
{
    EXPECT_TRUE(switch_ui_critical_exec_path("/usr/libexec/backboardd"));
    EXPECT_TRUE(switch_ui_critical_exec_path("/System/Library/CoreServices/SpringBoard.app/SpringBoard"));
    EXPECT_TRUE(switch_ui_critical_exec_path("backboardd"));
    EXPECT_TRUE(switch_ui_critical_exec_path("SpringBoard"));

    EXPECT_FALSE(switch_ui_critical_exec_path(nullptr));
    EXPECT_FALSE(switch_ui_critical_exec_path(""));
    EXPECT_FALSE(switch_ui_critical_exec_path("/usr/libexec/backboardd/"));
    EXPECT_FALSE(switch_ui_critical_exec_path("/usr/libexec/backboardd_helper"));
    EXPECT_FALSE(switch_ui_critical_exec_path("/sbin/launchd"));
    EXPECT_FALSE(switch_ui_critical_exec_path("/Applications/MobileSafari.app/MobileSafari"));
}

TEST(SwitchUiCriticalTg, MatchesRenderAndCompositorWorkIntervalTypes)
{
    EXPECT_TRUE(
        switch_ui_critical_wi_type(kWiCaRenderServer | 0x3u, kWiTypeMask, kWiCaRenderServer, kWiFrameCompositor));
    EXPECT_TRUE(
        switch_ui_critical_wi_type(kWiFrameCompositor | 0x7u, kWiTypeMask, kWiCaRenderServer, kWiFrameCompositor));
    EXPECT_FALSE(switch_ui_critical_wi_type(kWiDefault | 0x1u, kWiTypeMask, kWiCaRenderServer, kWiFrameCompositor));
    EXPECT_FALSE(switch_ui_critical_wi_type(kWiAudioClient | 0x1u, kWiTypeMask, kWiCaRenderServer, kWiFrameCompositor));
}

TEST(SwitchUiCriticalTg, PromotionPreservesExclusiveFlagInvariants)
{
    EXPECT_EQ(switch_ui_critical_promote_flags(kTgDefault, kTgExclusiveMask, kTgDefault, kTgCritical, kTgStrictTimers),
              kTgCritical | kTgStrictTimers);
    EXPECT_EQ(switch_ui_critical_promote_flags(kTgCritical, kTgExclusiveMask, kTgDefault, kTgCritical, kTgStrictTimers),
              kTgStrictTimers);
    for (const uint32_t existing : {kTgEfficient, kTgApplication, kTgBestEffort}) {
        const uint32_t added =
            switch_ui_critical_promote_flags(existing, kTgExclusiveMask, kTgDefault, kTgCritical, kTgStrictTimers);
        EXPECT_EQ(added, kTgStrictTimers);
        const uint32_t merged = existing | added;
        EXPECT_EQ(__builtin_popcount(merged & kTgExclusiveMask), 1);
        EXPECT_NE(merged & kTgStrictTimers, 0u);
    }
}

TEST(SwitchUiCriticalTg, CriticalInteractivityFloorProtectsUiBucketsOnly)
{
    constexpr int kFg = 1;
    constexpr int kIn = 2;
    constexpr int kDf = 3;
    constexpr int kUt = 4;
    constexpr int kBg = 5;
    constexpr uint8_t kPri = 8;

    for (const uint32_t flags : {kTgDefault, kTgEfficient, kTgApplication, kTgBestEffort, kTgStrictTimers}) {
        for (const int bucket : {kFg, kIn, kDf, kUt, kBg}) {
            EXPECT_EQ(switch_ui_critical_interactivity_floor(flags, kTgCritical, bucket, kFg, kIn, kDf, kPri, 0), 0u);
            EXPECT_EQ(switch_ui_critical_interactivity_floor(flags, kTgCritical, bucket, kFg, kIn, kDf, kPri, 5), 5u);
        }
    }

    const uint32_t critical = kTgCritical | kTgStrictTimers;
    EXPECT_EQ(switch_ui_critical_interactivity_floor(critical, kTgCritical, kFg, kFg, kIn, kDf, kPri, 0), 16u);
    EXPECT_EQ(switch_ui_critical_interactivity_floor(critical, kTgCritical, kIn, kFg, kIn, kDf, kPri, 4), 16u);
    EXPECT_EQ(switch_ui_critical_interactivity_floor(critical, kTgCritical, kDf, kFg, kIn, kDf, kPri, 0), 8u);
    EXPECT_EQ(switch_ui_critical_interactivity_floor(critical, kTgCritical, kDf, kFg, kIn, kDf, kPri, 12), 12u);
    EXPECT_EQ(switch_ui_critical_interactivity_floor(critical, kTgCritical, kUt, kFg, kIn, kDf, kPri, 0), 0u);
    EXPECT_EQ(switch_ui_critical_interactivity_floor(critical, kTgCritical, kBg, kFg, kIn, kDf, kPri, 0), 0u);
    EXPECT_EQ(switch_ui_critical_interactivity_floor(critical, kTgCritical, kFg, kFg, kIn, kDf, 200, 0), 255u);
}

TEST(SwitchUiCriticalTg, ClutchAgeoutLoadCapsInteractivityDeltaUnderBootStorm)
{
    EXPECT_EQ(switch_sched_clutch_ageout_load(-3, 4), 0);
    EXPECT_EQ(switch_sched_clutch_ageout_load(0, 4), 0);
    EXPECT_EQ(switch_sched_clutch_ageout_load(1, 4), 1);
    EXPECT_EQ(switch_sched_clutch_ageout_load(8, 4), 8);
    EXPECT_EQ(switch_sched_clutch_ageout_load(95, 4), 8);
    EXPECT_EQ(switch_sched_clutch_ageout_load(95, 0), 2);

    // DF: 75 ms pending delta + 6 ms quantum; 95 boot buckets would stretch to 645 ms uncapped.
    EXPECT_EQ(switch_sched_clutch_interactivity_delta(75000, 6000, 1, 4), 81000u);
    EXPECT_EQ(switch_sched_clutch_interactivity_delta(75000, 6000, 8, 4), 123000u);
    EXPECT_EQ(switch_sched_clutch_interactivity_delta(75000, 6000, 95, 4), 123000u);
    EXPECT_LE(switch_sched_clutch_interactivity_delta(75000, 6000, 95, 4), 200000u);
}

TEST(SwitchUiCriticalTg, BothXnuTreesWireThreadGroupWorkIntervalAndExecHooks)
{
    for (const char *tree : {"../xnu-10063.141.1", "../xnu-12377.121.6"}) {
        SCOPED_TRACE(tree);
        const std::string tg = SourceText(std::string(tree) + "/osfmk/kern/thread_group.c");
        const CodeText mark(Block(tg, "thread_group_mark_ui_critical("));
        EXPECT_TRUE(mark.has("switch_ui_critical_promote_flags("));
        EXPECT_TRUE(mark.has("THREAD_GROUP_FLAGS_CRITICAL"));
        EXPECT_TRUE(mark.has("THREAD_GROUP_FLAGS_STRICT_TIMERS"));
        EXPECT_TRUE(mark.has("machine_thread_group_flags_update(tg, tg->tg_flags)"));

        const CodeText setName(Block(tg, "thread_group_set_name("));
        EXPECT_TRUE(setName.has("switch_ui_critical_tg_name(name)"));
        EXPECT_TRUE(setName.has("thread_group_mark_ui_critical(tg)"));

        const std::string wi = SourceText(std::string(tree) + "/osfmk/kern/work_interval.c");
        const CodeText wiCreate(Block(wi, "kern_work_interval_create("));
        EXPECT_TRUE(wiCreate.has("switch_ui_critical_wi_type("));
        EXPECT_TRUE(wiCreate.has("THREAD_GROUP_FLAGS_CRITICAL | THREAD_GROUP_FLAGS_STRICT_TIMERS"));
        EXPECT_TRUE(wiCreate.has("thread_group_get_home_group(thread)"));

        const std::string exec = SourceText(std::string(tree) + "/bsd/kern/kern_exec.c");
        EXPECT_TRUE(CodeText(exec).has("switch_ui_critical_exec_path("));
        EXPECT_TRUE(CodeText(exec).has("switch_task_mark_ui_critical("));

        const std::string clutch = SourceText(std::string(tree) + "/osfmk/kern/sched_clutch.c");
        EXPECT_TRUE(CodeText(clutch).has("#include <switch/ui_critical_tg.h>"));
        EXPECT_NE(clutch.find("switch_sched_clutch_interactivity_delta("), std::string::npos);
        EXPECT_NE(clutch.find("switch_ui_critical_interactivity_floor("), std::string::npos);
        const size_t first_ageout = clutch.find("switch_sched_clutch_interactivity_delta(");
        EXPECT_NE(clutch.find("switch_sched_clutch_interactivity_delta(", first_ageout + 1), std::string::npos);
    }

    const std::string gov = SourceText("../../drivers/SwitchPower/SwitchPerfGovernor.cpp");
    EXPECT_TRUE(CodeText(gov).has("SCHED_PERFCONTROL_CALLBACKS_VERSION_6"));
    EXPECT_TRUE(CodeText(gov).has(".thread_group_flags_update = threadGroupFlagsUpdate"));
}

}  // namespace
