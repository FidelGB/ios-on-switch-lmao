// Guards on SwitchBluetooth.cpp for what switch_bluetooth_rx_test and switch_bluetooth_rx_dma_test assume but cannot
// see (their UART models run no driver code): PIO mode's RX trigger ("more than 16") with hardware flow control on, and
// DMA mode programmed as modelled, through SwitchBluetoothRxDma.h's framing and transfer lengths. (The APB DMA word
// transfer itself is checked by //drivers/TegraAPBDMA/test.)
#include <gmock/gmock.h>
#include <gtest/gtest.h>

#include <sstream>
#include <string>

#include "bazel/testing/source_text.h"

namespace {

using switch_ios::test::SourceText;
using testing::HasSubstr;
using testing::Not;

TEST(SwitchBluetoothSource, PioProgramsTheTrigger)
{
    const std::string source = SourceText("../SwitchBluetooth.cpp");
    EXPECT_THAT(source, Not(HasSubstr("FCR_RX_TRIG_8")));
    std::istringstream lines(source);
    unsigned writes = 0;
    for (std::string line; std::getline(lines, line);)
        if (line.find("FCR_RX_TRIG_16 | FCR_TX_TRIG_16") != std::string::npos)
            ++writes;
    EXPECT_EQ(writes, 3u) << "setupUart, resetRxFifoLocked and leaving RX DMA mode";
    EXPECT_THAT(source, HasSubstr("FCR_RX_TRIG_16 = 3u << 6"));
    EXPECT_THAT(source, HasSubstr("MCR_CTS_EN | MCR_RTS_EN | MCR_RTS"));  // flow control holds the chip at a full FIFO
}

TEST(SwitchBluetoothSource, DmaModeUsesTheHeaderAsModelled)
{
    const std::string source = SourceText("../SwitchBluetooth.cpp");
    EXPECT_THAT(source, HasSubstr("#include \"SwitchBluetoothRxDma.h\""));
    EXPECT_THAT(source, HasSubstr("switch_bt_h4_frame_byte(&rxFrame, byte)"));
    EXPECT_THAT(source, HasSubstr("rxDmaLength = switch_bt_rx_dma_length(&rxFrame);"));
    EXPECT_THAT(source, HasSubstr("FCR_ENABLE | FCR_DMA | FCR_RX_TRIG_1 | FCR_TX_TRIG_16"));
    EXPECT_THAT(source, HasSubstr("FCR_RX_TRIG_1 = 0u << 6"));
    EXPECT_THAT(source, HasSubstr("IER_RX_DMA = IER_RLSI | IER_RTOIE | IER_EORD"));
    EXPECT_THAT(source, HasSubstr("tegra_apbdma_start_rx_words(rxDma"));
}

// The rails learn the address bluetoothd reads before launchd starts it, so pairing a seated Joy-Con never replaces a
// HID device gamecontrollerd has already prepared.
TEST(SwitchBluetoothSource, RailsLearnTheAddressBeforeLaunchd)
{
    const std::string source = SourceText("../SwitchBluetooth.cpp");
    const size_t hook = source.find("extern \"C\" void switch_bluetooth_data_mounted(void)");
    ASSERT_NE(hook, std::string::npos);
    const std::string body = source.substr(hook, source.find("\n}\n", hook) - hook);
    const size_t staged = body.find("publishAddressBytes(staged);"), announce = body.find("announceAddressToRails();");
    ASSERT_NE(staged, std::string::npos);
    ASSERT_NE(announce, std::string::npos);
    EXPECT_LT(staged, announce);
    EXPECT_EQ(body.find("return;"), body.rfind("return;")) << "only the switch-no-bt return";
}

// iOS 27's BlueTool stand-in runs under the original's seatbelt profile with the original's entitlements: iOS 17's set
// (Apple's 21H461 BlueTool without its sandbox profile) and seatbelt-profiles ["BlueTool"]. Without a profile 24B119's
// sandbox applies the original's learned one (Protobox) instead, so the 17 file must not leak into the 27 build.
TEST(SwitchBluetoothSource, BlueTool27RunsUnderTheOriginalsProfile)
{
    const std::string ios17 = SourceText("../BlueTool/BlueTool.entitlements");
    const std::string ios27 = SourceText("../BlueTool/BlueTool27.entitlements");
    std::istringstream keys(ios17);
    for (std::string line; std::getline(keys, line);)
        if (line.find("<key>") != std::string::npos)
            EXPECT_THAT(ios27, HasSubstr(line));
    EXPECT_THAT(ios27, HasSubstr("<key>seatbelt-profiles</key>\n\t<array>\n\t\t<string>BlueTool</string>"));
    EXPECT_THAT(ios17, Not(HasSubstr("seatbelt-profiles")));
    EXPECT_THAT(ios17, Not(HasSubstr("com.apple.private.sandbox.profile")));
}

TEST(SwitchBluetoothSource, ClientAndCoexPathsNeverBlockOnController)
{
    const std::string source = SourceText("../SwitchBluetooth.cpp");
    for (const char *fn : {
             "errno_t SwitchBluetooth::ctlConnect(",
             "errno_t SwitchBluetooth::ctlSend(",
             "errno_t SwitchBluetooth::clientSend(",
             "errno_t SwitchBluetooth::clientCommand(",
             "bool SwitchBluetooth::answerHere(",
             "void SwitchBluetooth::coexSync(",
             "void SwitchBluetooth::ctlRcvd(",
         }) {
        SCOPED_TRACE(fn);
        const auto block = switch_ios::test::Block(source, fn);
        EXPECT_FALSE(block.has("waitCommandsDone("));
        EXPECT_FALSE(block.has("injectSync("));
        EXPECT_FALSE(block.has("transmit("));
        EXPECT_FALSE(block.has("IOLockSleep"));
        EXPECT_FALSE(block.has("thread_block("));
        EXPECT_FALSE(block.has("IOSleep("));
        EXPECT_FALSE(block.has("bringUp("));
    }
    const auto coex = switch_ios::test::Block(source, "void SwitchBluetooth::coexSync(");
    EXPECT_FALSE(coex.has("sendGate"));
}

TEST(SwitchBluetoothSource, EventDrivenWorkLoopNoSleepsOrLocks)
{
    const std::string source = SourceText("../SwitchBluetooth.cpp");
    EXPECT_THAT(source, Not(HasSubstr("IOSleep(")));
    EXPECT_THAT(source, Not(HasSubstr("IOLockAlloc(")));
    EXPECT_THAT(source, Not(HasSubstr("IOLockLock(")));
    EXPECT_THAT(source, Not(HasSubstr("IOLockSleep")));
    EXPECT_THAT(source, Not(HasSubstr("thread_block(")));
    EXPECT_THAT(source, Not(HasSubstr("thread_call_allocate")));
}

TEST(SwitchBluetoothSource, RailLinkKeysPatchRepliesAndClearOnOtaNotification)
{
    const std::string source = SourceText("../SwitchBluetooth.cpp");
    const auto cmd = switch_ios::test::Block(source, "errno_t SwitchBluetooth::clientCommand(");
    EXPECT_TRUE(cmd.has("OP_LINK_KEY_REPLY"));
    EXPECT_TRUE(cmd.has("patchRailLinkKey(params, length)"));
    const auto ev = switch_ios::test::Block(source, "void SwitchBluetooth::linkEvent(");
    EXPECT_TRUE(ev.has("SWITCH_BT_EV_LINK_KEY_NOTIFICATION"));
    EXPECT_TRUE(ev.has("clearRailLinkKey(p)"));
}

}  // namespace
