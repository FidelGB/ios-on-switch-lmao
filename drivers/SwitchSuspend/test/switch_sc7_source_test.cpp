// SPDX-License-Identifier: BSD-2-Clause-Patent
#include <gtest/gtest.h>

#include <cctype>
#include <string>

#include "bazel/testing/source_text.h"

namespace {

using switch_ios::test::Between;
using switch_ios::test::Block;
using switch_ios::test::CodeText;
using switch_ios::test::Configured;
using switch_ios::test::SourceText;

std::string stripComments(const std::string &src)
{
    std::string out = src;

    enum {
        kCode,
        kLine,
        kBlock,
        kStr,
        kChr
    } st = kCode;

    for (size_t i = 0; i < out.size(); ++i) {
        const char c = out[i];
        const char next = i + 1 < out.size() ? out[i + 1] : '\0';
        switch (st) {
        case kCode:
            if (c == '/' && next == '/') {
                out[i] = out[i + 1] = ' ';
                ++i;
                st = kLine;
            } else if (c == '/' && next == '*') {
                out[i] = out[i + 1] = ' ';
                ++i;
                st = kBlock;
            } else if (c == '"') {
                st = kStr;
            } else if (c == '\'') {
                st = kChr;
            }
            break;
        case kLine:
            if (c == '\n')
                st = kCode;
            else
                out[i] = ' ';
            break;
        case kBlock:
            if (c == '*' && next == '/') {
                out[i] = out[i + 1] = ' ';
                ++i;
                st = kCode;
            } else if (c != '\n') {
                out[i] = ' ';
            }
            break;
        case kStr:
        case kChr:
            if (c == '\\')
                ++i;
            else if (c == (st == kStr ? '"' : '\'') || c == '\n')
                st = kCode;
            break;
        }
    }
    return out;
}

std::string stripLiteralsAndComments(const std::string &src)
{
    std::string out = src;

    enum {
        kCode,
        kLine,
        kBlock,
        kStr,
        kChr
    } st = kCode;

    for (size_t i = 0; i < out.size(); ++i) {
        const char c = out[i];
        const char next = i + 1 < out.size() ? out[i + 1] : '\0';
        switch (st) {
        case kCode:
            if (c == '/' && next == '/') {
                out[i] = out[i + 1] = ' ';
                ++i;
                st = kLine;
            } else if (c == '/' && next == '*') {
                out[i] = out[i + 1] = ' ';
                ++i;
                st = kBlock;
            } else if (c == '"') {
                st = kStr;
            } else if (c == '\'') {
                st = kChr;
            }
            break;
        case kLine:
            if (c == '\n')
                st = kCode;
            else
                out[i] = ' ';
            break;
        case kBlock:
            if (c == '*' && next == '/') {
                out[i] = out[i + 1] = ' ';
                ++i;
                st = kCode;
            } else if (c != '\n') {
                out[i] = ' ';
            }
            break;
        case kStr:
        case kChr:
            if (c == '\\') {
                out[i] = ' ';
                if (i + 1 < out.size() && out[i + 1] != '\n')
                    out[++i] = ' ';
            } else if (c == (st == kStr ? '"' : '\'') || c == '\n') {
                st = kCode;
            } else {
                out[i] = ' ';
            }
            break;
        }
    }
    return out;
}

std::string rawBlock(const std::string &src, std::string_view head)
{
    const std::string clean = stripLiteralsAndComments(src);
    const size_t pos = clean.find(head);
    if (pos == std::string::npos)
        return {};
    size_t open = clean.find('{', pos + head.size());
    if (open == std::string::npos)
        return {};
    size_t depth = 0;
    for (size_t i = open; i < clean.size(); ++i) {
        if (clean[i] == '{')
            ++depth;
        else if (clean[i] == '}' && --depth == 0)
            return clean.substr(open + 1, i - open - 1);
    }
    return {};
}

size_t countKeyword(const std::string &text, std::string_view kw)
{
    size_t count = 0;
    for (size_t pos = text.find(kw); pos != std::string::npos; pos = text.find(kw, pos + kw.size())) {
        const bool leftOk =
            pos == 0 || (!std::isalnum(static_cast<unsigned char>(text[pos - 1])) && text[pos - 1] != '_');
        const size_t end = pos + kw.size();
        const bool rightOk =
            end >= text.size() || (!std::isalnum(static_cast<unsigned char>(text[end])) && text[end] != '_');
        if (leftOk && rightOk)
            ++count;
    }
    return count;
}

TEST(SwitchSc7Source, ArmCpuSupportsIos27HaltFastResumeAndSafeSc7Exit)
{
    const std::string src = SourceText("../../ArmCpu/ArmCpu.cpp");
    const std::string halt = Between(src, "void ArmCpu::haltCPU()", "void ArmCpu::resumeCPU()");
    EXPECT_NE(halt.find("#if !XNU_12377_121_6"), std::string::npos);
    EXPECT_NE(halt.find("processor_exit(machProcessor)"), std::string::npos);

    const CodeText start(Block(src, "kern_return_t ArmCpu::startCPU("));
    EXPECT_TRUE(start.has("(!resume && !cleanKernelSegments())"));

    const CodeText psci(Block(src, "static void psciSleep("));
    EXPECT_TRUE(
        psci.before("switch_panic_save_watchdog(0);", "switch_power_trail_mark_now(SWITCH_STEP_SYSTEM_SUSPEND);"));

    const CodeText exitFn(Block(src, "static void sc7Exit()"));
    EXPECT_TRUE(exitFn.has("switch_sleep_trail(SWITCH_STEP_RESUME);"));
    EXPECT_FALSE(exitFn.has("switch_power_trail_mark_now("));
    EXPECT_TRUE(exitFn.has("switch_power_trail_watch("));
}

TEST(SwitchSc7Source, WatchdogRestoresTimerUsecCfgBeforeArming)
{
    const std::string src = SourceText("../../../diagnostics/switch/SwitchPanicSave.c");
    const CodeText panicSave(src);
    const CodeText arm(Block(src, "static void arm_watchdog("));
    EXPECT_TRUE(panicSave.has("TIMERUS_USEC_CFG"));
    EXPECT_TRUE(arm.before("tmr[TIMERUS_USEC_CFG / 4] = usec_cfg;", "tmr[TMR5_PTV / 4]"));
}

TEST(SwitchSc7Source, PmicProgramsSlpenAndClearWakeEn0ForSc7)
{
    const std::string pmic = SourceText("../../SwitchPower/SwitchPMIC.cpp");
    const CodeText suspend(Block(pmic, "extern \"C\" void switch_pmic_suspend(void)"));
    EXPECT_TRUE(suspend.has("kSleepEnable"));
    EXPECT_TRUE(suspend.has("kWakeEn0"));
    const CodeText resume(Block(pmic, "extern \"C\" void switch_pmic_resume(void)"));
    EXPECT_TRUE(resume.has("gSavedOnOffCnfg1"));
    EXPECT_TRUE(resume.has("gSavedOnOffCnfg2"));
}

TEST(SwitchSc7Source, SuspendSequencesPmcCntrl2C7PauseBpmpAndPmic)
{
    const std::string suspendSrc = SourceText("../SwitchSuspend.cpp");
    const CodeText sleep(Block(suspendSrc, "void SwitchSuspend::sleepDevices()"));
    EXPECT_TRUE(sleep.has("switch_idle_set_c7_paused(true);"));
    EXPECT_TRUE(sleep.before("switch_sleep_devices();", "tegra_bpmp_sc7_suspend(line, sizeof(line));"));
    const std::string thermal = SourceText("../../SwitchPower/SwitchThermal.cpp");
    EXPECT_TRUE(Block(thermal, "extern \"C\" void switch_thermal_suspend(void)").startsWith("switch_emc_suspend();"));

    const CodeText sleepCode(Block(stripComments(suspendSrc), "void SwitchSuspend::sleepDevices()"));
    EXPECT_EQ(sleepCode.count("tegra_bpmp_sc7_suspend("), 1u);
    EXPECT_EQ(sleepCode.count("tegra_bpmp_sc7_resume("), 0u);
    EXPECT_EQ(sleepCode.count("IOSleep("), 0u);
    const std::string bpmpSource = SourceText("../../TegraBPMP/TegraBPMP.c");
    const CodeText bpmp(Block(stripComments(bpmpSource), "int tegra_bpmp_sc7_suspend("));
    EXPECT_EQ(bpmp.count("tegra_bpmp_semaphore()"), 1u);
    const std::string bpmpBody = rawBlock(bpmpSource, "int tegra_bpmp_sc7_suspend(");
    ASSERT_FALSE(bpmpBody.empty());
    for (const char *loop : {"while", "for", "do", "goto"})
        EXPECT_EQ(countKeyword(bpmpBody, loop), 0u) << loop;

    EXPECT_TRUE(sleep.before("switch_pd_wake_baseline()", "switch_pd_alert_wake_armable()"));
    for (const char *input : {".usb_pd = switch_pd_alert_wake_armable(),", ".usb_device = switch_usb_remote_wake(),"}) {
        EXPECT_TRUE(sleep.before(input, "switch_wake_pmc_armed(&arming)")) << input;
    }
    EXPECT_TRUE(sleep.before("switch_wake_pmc_armed(&arming)", "PMC_WAKE_MASK"));
    EXPECT_EQ(sleepCode.count("TEGRA_GPIO_PD_ALERT"), 0u);
    EXPECT_TRUE(sleep.before("PMC_CNTRL2", "PMC_WAKE_LVL"));
    EXPECT_TRUE(sleep.before("PMC_WAKE_LVL", "CNTRL_LATCH_WAKEUPS"));
    EXPECT_TRUE(sleep.before("CNTRL_LATCH_WAKEUPS", "PMC_WAKE_MASK"));
    EXPECT_TRUE(sleep.before("PMC_WAKE_MASK", "CNTRL2_WAKE_DET_EN | CNTRL2_ALLOW_PULSE_WAKE"));
    EXPECT_TRUE(sleep.before("switch_sleep_storage();", "switch_pmic_suspend();"));
    EXPECT_TRUE(sleep.before("switch_pmic_suspend();", "tegra_i2c_suspend();"));

    const CodeText activate(Block(suspendSrc, "void SwitchSuspend::activate()"));
    EXPECT_TRUE(activate.has("CNTRL2_WAKE_DET_EN"));

    const CodeText wake(Block(suspendSrc, "void SwitchSuspend::wakeDevices()"));
    EXPECT_TRUE(wake.before("tegra_i2c_resume();", "switch_pmic_resume();"));
    EXPECT_TRUE(wake.before("tegra_i2c_resume()", "switch_pd_wake_reason()"));
    EXPECT_TRUE(wake.has("if (switch_wake_str_eq(reason, \"usb-c\")) reason = switch_pd_wake_reason();"));
    EXPECT_EQ(wake.count("switch_pd_wake_reason()"), 1u);
    for (const char *read :
         {"switch_pd_wake_reason()", "switch_battery_wake_critical()", "switch_wake_is_dark(reason,"}) {
        EXPECT_TRUE(wake.before(read, "switch_wake_devices(darkWake)")) << read;
    }
    EXPECT_TRUE(wake.has("switch_wake_type(reason, rtcWake, lowBattery)"));
    EXPECT_TRUE(wake.before("switch_wake_devices(darkWake)", "switch_buttons_bt_click(SWITCH_BT_HOME)"));
    EXPECT_EQ(wake.count("switch_buttons_bt_click(SWITCH_BT_HOME)"), 1u);
    for (const bool lpw : {false, true}) {
        const CodeText arm(Block(Configured(suspendSrc, "XNU_12377_121_6", lpw), "void SwitchSuspend::wakeDevices()"));
        EXPECT_EQ(arm.count("isLPWMode()"), lpw ? 1u : 0u);
        EXPECT_TRUE(arm.before("switch_wake_full_in_lpw(reason)", "switch_wake_devices(darkWake)"));
    }
    EXPECT_TRUE(wake.before("switch_pmic_resume();", "switch_sleep_mark(SWITCH_STEP_RESUME);"));
    EXPECT_TRUE(wake.has("switch_idle_set_c7_paused(false);"));
}

TEST(SwitchSc7Source, GicI2cApbdmaAndSeQuiesceAndRestoreCleanly)
{
    const CodeText gicSuspend(Block(SourceText("../../ArmGIC/ArmGIC.cpp"), "void ArmGIC::suspend()"));
    EXPECT_TRUE(gicSuspend.has("GICD_ICENABLER"));
    EXPECT_TRUE(gicSuspend.has("GICD_ICPENDR"));
    EXPECT_TRUE(gicSuspend.has("GICD_CTLR"));

    const CodeText i2cResume(
        Block(SourceText("../../TegraI2C/TegraI2C.cpp"), "extern \"C\" void tegra_i2c_resume(void)"));
    EXPECT_FALSE(i2cResume.has("adopted"));
    EXPECT_TRUE(i2cResume.has("clockEnable(info);"));
    EXPECT_TRUE(i2cResume.has("configure(bus, b);"));

    const std::string devices = SourceText("../SwitchSleepDevices.cpp");
    const CodeText sleepDev(Block(devices, "SwitchSleepWakeFlags switch_sleep_devices()"));
    EXPECT_TRUE(sleepDev.before("switch_backlight_suspend();", "tegra_display_suspend"));
    EXPECT_TRUE(sleepDev.before("switch_displayport_suspend();", "tegra_display_suspend"));
    EXPECT_TRUE(sleepDev.before("switch_bluetooth_suspend()", "tegra_apbdma_suspend();"));
    const CodeText wakeDev(Block(devices, "void switch_wake_devices(bool darkWake)"));
    EXPECT_TRUE(wakeDev.before("switch_block_resume", "switch_power_journal_resume();"));
    EXPECT_TRUE(wakeDev.before("switch_sensors_resume", "switch_thermal_resume"));
    EXPECT_TRUE(wakeDev.has("switch_buttons_resume();"));
    EXPECT_TRUE(wakeDev.before("tegra_apbdma_resume();", "switch_bluetooth_resume"));
    EXPECT_TRUE(wakeDev.before("tegra_display_resume_mode(darkWake);", "switch_backlight_resume();"));
    EXPECT_TRUE(sleepDev.has("switch_sensors_suspend();"));
    EXPECT_TRUE(sleepDev.has("switch_buttons_suspend();"));
    const CodeText storage(Block(devices, "void switch_sleep_storage()"));
    EXPECT_TRUE(storage.before("switch_power_journal_suspend();", "switch_block_suspend"));

    const std::string suspendSrc = SourceText("../SwitchSuspend.cpp");
    const CodeText suspendWake(Block(suspendSrc, "void SwitchSuspend::wakeDevices()"));
    EXPECT_TRUE(suspendWake.before("__atomic_store_n(&statusGen, nextGen, __ATOMIC_RELEASE);", "++sleeps;"));
    EXPECT_TRUE(Block(suspendSrc, "void SwitchSuspend::stop(").has("IOService::stop(provider);"));
    EXPECT_TRUE(Block(suspendSrc, "void SwitchSuspend::free()").has("IOService::free();"));

    const CodeText seResume(Block(SourceText("../../TegraSE/TegraSE.cpp"), "extern \"C\" void tegra_se_resume(void)"));
    EXPECT_TRUE(seResume.has("switch_car_clock_enable(kClockSe);"));
    EXPECT_TRUE(seResume.has("bzero(e.slots, sizeof e.slots);"));
}

TEST(SwitchSc7Source, ExternalDisplayResumeCallSites)
{
    const std::string devices = stripComments(SourceText("../SwitchSleepDevices.cpp"));
    const CodeText wakeDev(Block(devices, "void switch_wake_devices(bool darkWake)"));
    EXPECT_EQ(wakeDev.count("switch_displayport_resume"), 0u);
    EXPECT_EQ(wakeDev.count("switch_pd_dock_wake"), 0u);
    EXPECT_TRUE(wakeDev.before("if (switch_external_resume_before_display(darkWake)) resumeExternal();",
                               "displayUp = tegra_display_resume_mode(darkWake);"));
    EXPECT_TRUE(wakeDev.before("displayUp = tegra_display_resume_mode(darkWake);",
                               "if (switch_external_resume_after_display(&gExternalDeferred, darkWake, displayUp)) "
                               "resumeExternal();"));
    EXPECT_TRUE(wakeDev.before("switch_external_resume_after_display(", "switch_backlight_resume();"));
    const CodeText external(Block(devices, "void resumeExternal()"));
    EXPECT_TRUE(external.startsWith("switch_pd_dock_wake(); switch_displayport_resume();"));
    EXPECT_TRUE(Block(devices, "extern \"C\" void switch_suspend_display_on(void)")
                    .startsWith("if (switch_external_resume_on_lighting(&gExternalDeferred)) resumeExternal();"));

    const CodeText resumeMode(Block(stripComments(SourceText("../../NativeMobileDisplay/NativeLegacyDisplay.cpp")),
                                    "extern \"C\" bool tegra_display_resume_mode(bool darkWake)"));
    EXPECT_TRUE(resumeMode.has("if (defer) return false;"));
    EXPECT_TRUE(resumeMode.endsWith("return true;"));

    const std::string backlight = stripComments(SourceText("../../SwitchBrightness/SwitchBacklight.cpp"));
    EXPECT_TRUE(Block(backlight, "void SwitchBacklight::powerOn()")
                    .before("const int err = tegra_panel_power_on(level);", "switch_suspend_display_on();"));
    EXPECT_TRUE(Block(backlight, "void SwitchBacklight::suspend()").has("loop->runAction("));
}

TEST(SwitchSc7Source, LockedAudioAndRefcounted5vContracts)
{
    const CodeText apeDown(
        Block(SourceText("../../SwitchAudio/SwitchAudioClocks.cpp"), "bool SwitchAudio::apePartitionOff()"));
    EXPECT_TRUE(apeDown.has("switch_pmc_partition_off(kPartitionAudId)"));
    const CodeText audioSleep(
        Block(SourceText("../../SwitchAudio/SwitchAudio.cpp"), "void SwitchAudio::systemSleep(bool entering)"));
    EXPECT_TRUE(audioSleep.has("apeGate.drainAndSuspend();"));
    EXPECT_TRUE(audioSleep.has("apeGate.resume();"));

    const std::string backlight = SourceText("../../SwitchBrightness/SwitchBacklight.cpp");
    EXPECT_TRUE(Block(backlight, "void SwitchBacklight::powerOff()").has("switch_wlan_display_power(false);"));
    EXPECT_TRUE(Block(backlight, "void SwitchBacklight::powerOff()").has("switch_joycon_display_power(false);"));
    EXPECT_TRUE(Block(backlight, "void SwitchBacklight::powerOff()").has("switch_emc_display_power(false);"));

    const CodeText jcDisplay(
        Block(SourceText("../../SwitchJoyCon/SwitchJoyConRail.cpp"), "void SwitchJoyConRail::displayPower(bool on)"));
    EXPECT_TRUE(jcDisplay.has("!side->cfg->left"));
    EXPECT_TRUE(Block(SourceText("../../SwitchJoyCon/SwitchJoyConRail.cpp"), "void SwitchJoyConRail::setCharging(")
                    .has("switch_5v_rail_vote("));
    EXPECT_TRUE(Block(SourceText("../../SwitchPower/SwitchThermal.cpp"), "void SwitchThermal::setDrive(")
                    .has("switch_5v_rail_vote(SWITCH_5V_FAN"));
}

}  // namespace
