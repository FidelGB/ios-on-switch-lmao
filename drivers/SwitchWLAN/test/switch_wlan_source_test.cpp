// Architectural source guards on drivers/SwitchWLAN: lock in the event-driven IOKit design (no IOLock, no sleeps, no
// thread_call, no permanent worker thread, no busy-spin DMA polling) and multi-client IO80211UserClient wiring.
#include <gmock/gmock.h>
#include <gtest/gtest.h>

#include <string>

#include "bazel/testing/source_text.h"

namespace {

using switch_ios::test::SourceText;
using testing::HasSubstr;
using testing::Not;

constexpr const char *kWlanSources[] = {
    "../SwitchWLAN.cpp",
    "../SwitchWLANStationFsm.cpp",
    "../SwitchWLANOffloads.cpp",
    "../SwitchWLANAwdlBridge.cpp",
    "../TegraPCIe.cpp",
    "../SwitchWLANChip.cpp",
    "../SwitchWLANMsgbuf.cpp",
    "../SwitchWLANWorkSignal.cpp",
    "../SwitchWLANUserClient.cpp",
    "../SwitchWLANNet.cpp",
    "../SwitchWLANFamily.cpp",
    "../SwitchWLANApple80211.cpp",
    "../SwitchWLANAwdl.cpp",
    "../SwitchWLANAddrMonitor.c",
    "../SwitchWLANA3Radio.cpp",
    "../SwitchWLANA3Data.cpp",
    "../SwitchWLANA3Lifecycle.cpp",
    "../SwitchWLANA3Schedule.cpp",
    "../SwitchWLANA3Clock.cpp",
};

TEST(SwitchWlanSource, EventDrivenNoLocksSleepsOrThreadCalls)
{
    for (const char *path : kWlanSources) {
        SCOPED_TRACE(path);
        const std::string source = SourceText(path);
        EXPECT_THAT(source, Not(HasSubstr("IOLockAlloc(")));
        EXPECT_THAT(source, Not(HasSubstr("IOLockLock(")));
        EXPECT_THAT(source, Not(HasSubstr("IOLockSleep")));
        EXPECT_THAT(source, Not(HasSubstr("IOSleep(")));
        EXPECT_THAT(source, Not(HasSubstr("thread_block(")));
        EXPECT_THAT(source, Not(HasSubstr("thread_call_allocate")));
        EXPECT_THAT(source, Not(HasSubstr("kernel_thread_start")));
    }
}

TEST(SwitchWlanSource, MsgbufUsesInterruptsAndTimerNotBusySpin)
{
    const std::string msgbuf = SourceText("../SwitchWLANMsgbuf.cpp");
    EXPECT_THAT(msgbuf, Not(HasSubstr("IODelay(")));
}

TEST(SwitchWlanSource, En0AndAwdlExposeMultiClientUserClientWithSandboxGrant)
{
    const std::string family = SourceText("../SwitchWLANFamily.cpp");
    EXPECT_THAT(family, HasSubstr("NativeSandboxGrantProcess"));
    EXPECT_THAT(family, HasSubstr("newUserClient"));
    EXPECT_THAT(family, HasSubstr("swlan::net::en0_new_user_client"));

    const std::string awdl = SourceText("../SwitchWLANAwdl.cpp");
    EXPECT_THAT(awdl, HasSubstr("SwitchIO80211UserClient::openClient"));
    EXPECT_THAT(awdl, HasSubstr("SWITCH_A80211_AWDL_CLIENT_PROCESS"));
}

}  // namespace
