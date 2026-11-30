// SPDX-License-Identifier: BSD-2-Clause-Patent
#include <gtest/gtest.h>

#include <cctype>
#include <string>

#include "bazel/testing/source_text.h"

namespace {

using switch_ios::test::Block;
using switch_ios::test::CodeText;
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

std::string rawBlock(const std::string &src, std::string_view head)
{
    const std::string clean = stripComments(src);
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

TEST(SwitchShutdownSource, SuspendHooksPagingOffAndHaltRestart)
{
    const std::string suspend = SourceText("../SwitchSuspend.cpp");
    const CodeText start = Block(suspend, "bool SwitchSuspend::start(");
    EXPECT_TRUE(start.has("registerPrioritySleepWakeInterest"));
    EXPECT_TRUE(start.has("setProperty(\"IOPlatformHaltRestartAction\""));
    EXPECT_TRUE(start.before("registerPrioritySleepWakeInterest", "if (blocker)"));
    EXPECT_TRUE(start.before("setProperty(\"IOPlatformHaltRestartAction\"", "if (blocker)"));

    const CodeText msg = Block(suspend, "IOReturn SwitchSuspend::powerMessage(");
    EXPECT_TRUE(msg.has("kIOMessageSystemPagingOff"));
    EXPECT_TRUE(msg.has("pagingOffCall"));
    EXPECT_TRUE(msg.has("thread_call_enter("));
    EXPECT_FALSE(msg.has("switch_shutdown_paging_off()"));

    const CodeText runOff = Block(suspend, "void SwitchSuspend::runPagingOff(");
    EXPECT_TRUE(runOff.has("switch_shutdown_paging_off()"));

    const CodeText pf = Block(suspend, "IOReturn SwitchSuspend::callPlatformFunction(");
    EXPECT_TRUE(pf.has("IOPlatformHaltRestartAction"));
    EXPECT_TRUE(pf.has("kPEHaltCPU"));
    EXPECT_TRUE(pf.has("kPERestartCPU"));
    EXPECT_TRUE(pf.has("switch_shutdown_devices("));
}

TEST(SwitchShutdownSource, JournalAndNvramStopWritingAtPagingOff)
{
    const std::string devices = SourceText("../SwitchSleepDevices.cpp");
    const CodeText pagingOff = Block(devices, "extern \"C\" void switch_shutdown_paging_off(");
    EXPECT_TRUE(pagingOff.has("switch_block_paging_off()"));
    EXPECT_TRUE(pagingOff.has("switch_power_journal_shutdown()"));

    const CodeText sleep = Block(devices, "SwitchSleepWakeFlags switch_sleep_devices()");
    EXPECT_TRUE(sleep.has("switch_nvram_flush()"));
    EXPECT_FALSE(sleep.has("PESyncNVRAM()"));

    const std::string wake = SourceText("../SwitchWake.cpp");
    const CodeText onceCall = Block(wake, "thread_call_t onceCall(");
    EXPECT_TRUE(onceCall.has("THREAD_CALL_OPTIONS_ONCE"));
    const CodeText jsuspend = Block(wake, "extern \"C\" void switch_power_journal_suspend(");
    EXPECT_TRUE(jsuspend.has("gJournalPaused"));
    EXPECT_TRUE(jsuspend.has("gFlushCall"));
    EXPECT_TRUE(jsuspend.has("gShotCall"));
    EXPECT_TRUE(jsuspend.has("thread_call_cancel_wait(call)"));
    EXPECT_TRUE(jsuspend.has("thread_call_cancel_wait(shot)"));
    const CodeText jstop = Block(wake, "extern \"C\" void switch_power_journal_shutdown(");
    EXPECT_TRUE(jstop.has("gFlushCall"));
    EXPECT_TRUE(jstop.has("gShotCall"));
    EXPECT_TRUE(jstop.has("thread_call_cancel_wait(call)"));
    EXPECT_TRUE(jstop.has("thread_call_cancel_wait(shot)"));
    EXPECT_TRUE(jstop.has("writeJournal(true, true)"));
    const CodeText wj = Block(wake, "void writeJournal(");
    EXPECT_TRUE(wj.has("gJournalStopped"));
    EXPECT_TRUE(wj.has("gJournalPaused"));

    const std::string nvram = SourceText("../../SwitchNVRAM/SwitchNVRAM.cpp");
    const CodeText writeSlot = Block(nvram, "int SwitchNVRAM::writeSlot(");
    EXPECT_TRUE(writeSlot.has("F_FULLFSYNC"));
    const CodeText flush = Block(nvram, "int SwitchNVRAM::flush(");
    EXPECT_TRUE(flush.has("flushing = true"));
}

TEST(SwitchShutdownSource, PmicAndPanelShutdownContracts)
{
    const std::string pmic = SourceText("../../SwitchPower/SwitchPMIC.cpp");
    const CodeText softReset = Block(pmic, "int pmicSoftReset(");
    EXPECT_TRUE(softReset.has("kSleepEnable"));
    EXPECT_TRUE(softReset.has("IRQTOPM"));
    EXPECT_TRUE(softReset.has("ONOFFIRQM"));
    EXPECT_TRUE(softReset.has("kWakeAlarm1 | kWakeAlarm2"));

    const CodeText halt = Block(pmic, "int haltRestart(");
    EXPECT_TRUE(halt.has("switch_idle_set_c7_paused(true)"));
    EXPECT_TRUE(halt.has("switch_shutdown_paging_off()"));
    EXPECT_TRUE(halt.has("switch_shutdown_devices(restart)"));

    const std::string panel = SourceText("../../SwitchBrightness/TegraPanel.cpp");
    const CodeText panelOff = Block(panel, "extern \"C\" int tegra_panel_shutdown_off(");
    EXPECT_FALSE(panelOff.has("lostFrameEnd"));
    EXPECT_FALSE(panelOff.has("panic("));

    const std::string i2c = SourceText("../../TegraI2C/TegraI2C.cpp");
    const CodeText finalXfer = Block(i2c, "extern \"C\" int tegra_i2c_final_transfer(");
    EXPECT_TRUE(finalXfer.has("IOLockTryLock(b.lock)"));
    EXPECT_TRUE(finalXfer.has("__atomic_store_n(&b.state, kStateIdle"));
    const CodeText finalCode = Block(stripComments(i2c), "extern \"C\" int tegra_i2c_final_transfer(");
    EXPECT_TRUE(finalCode.has("if (canSleep) { IOLockLock(b.lock); } else { (void)IOLockTryLock(b.lock); }"));
    EXPECT_EQ(finalCode.count("IOSleep("), 0u);
    EXPECT_EQ(finalCode.count("IODelay("), 0u);
    const std::string finalRaw = rawBlock(i2c, "extern \"C\" int tegra_i2c_final_transfer(");
    for (const char *loop : {"for", "while", "do", "goto"})
        EXPECT_EQ(countKeyword(finalRaw, loop), 0u) << loop;
}

}  // namespace
