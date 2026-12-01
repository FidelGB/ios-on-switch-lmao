// Architectural source guards on drivers/SwitchWLAN: lock in the event-driven IOKit design, SC7 quiescing,
// release-build hygiene, and multi-client IO80211UserClient wiring.
#include <gmock/gmock.h>
#include <gtest/gtest.h>

#include <cstring>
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

std::string functionBody(const std::string &source, const std::string &signature)
{
    const size_t start = source.find(signature);
    if (start == std::string::npos)
        return {};
    const size_t open = source.find('{', start);
    if (open == std::string::npos)
        return {};
    unsigned depth = 0;
    for (size_t i = open; i < source.size(); ++i) {
        if (source[i] == '{')
            ++depth;
        else if (source[i] == '}' && --depth == 0)
            return source.substr(open, i - open + 1);
    }
    return {};
}

TEST(SwitchWlanSource, EventDrivenNoLocksSleepsOrThreadCalls)
{
    for (const char *path : kWlanSources) {
        SCOPED_TRACE(path);
        const std::string source = SourceText(path);
        // Leaf cross-context handoff locks are only permitted in the BSD/UserClient/AWDL boundary files.
        const bool allowsLeafHandoffLock =
            std::strcmp(path, "../SwitchWLANUserClient.cpp") == 0 || std::strcmp(path, "../SwitchWLANNet.cpp") == 0 ||
            std::strcmp(path, "../SwitchWLANApple80211.cpp") == 0 || std::strcmp(path, "../SwitchWLANAwdl.cpp") == 0;
        if (!allowsLeafHandoffLock) {
            EXPECT_THAT(source, Not(HasSubstr("IOLockAlloc(")));
            EXPECT_THAT(source, Not(HasSubstr("IOLockLock(")));
        }
        EXPECT_THAT(source, Not(HasSubstr("IOLockSleep")));
        EXPECT_THAT(source, Not(HasSubstr("IOSleep(")));
        EXPECT_THAT(source, Not(HasSubstr("thread_block(")));
        EXPECT_THAT(source, Not(HasSubstr("kernel_thread_start")));
        if (std::strcmp(path, "../SwitchWLAN.cpp") == 0) {
            // SwitchWLAN.cpp uses one THREAD_CALL_OPTIONS_ONCE bootPublishCall_ to keep kext loading off loop_.
            EXPECT_THAT(source, HasSubstr("THREAD_CALL_OPTIONS_ONCE"));
            EXPECT_THAT(source, HasSubstr("thread_call_cancel_wait(bootPublishCall_)"));
            EXPECT_THAT(source, HasSubstr("thread_call_free(bootPublishCall_)"));
        } else if (std::strcmp(path, "../SwitchWLANAwdl.cpp") == 0) {
            EXPECT_THAT(source, HasSubstr("THREAD_CALL_OPTIONS_ONCE"));
        } else {
            EXPECT_THAT(source, Not(HasSubstr("thread_call_allocate")));
        }
    }
}

TEST(SwitchWlanSource, MsgbufUsesInterruptsAndTimerNotBusySpin)
{
    const std::string msgbuf = SourceText("../SwitchWLANMsgbuf.cpp");
    EXPECT_THAT(msgbuf, Not(HasSubstr("IODelay(")));
    EXPECT_THAT(msgbuf, HasSubstr("if (length && data)"));
    EXPECT_THAT(msgbuf, HasSubstr("chip_->liveFlags() == 0xFFFFFFFFu"));
    EXPECT_THAT(msgbuf, HasSubstr("#if SWITCH_WLAN_MSGBUF_STATS"));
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

TEST(SwitchWlanSource, BootPublishOffloadedLifecycleCleanAndPublishReleasesRef)
{
    const std::string core = SourceText("../SwitchWLAN.cpp");
    const std::string finishBoot = functionBody(core, "void SwitchWLAN::finishBootSuccess()");
    ASSERT_FALSE(finishBoot.empty());
    EXPECT_THAT(finishBoot, Not(HasSubstr("switch_wlan_net_start(")));
    EXPECT_THAT(finishBoot, Not(HasSubstr("switch_wlan_awdl_capable(")));
    EXPECT_THAT(finishBoot, HasSubstr("thread_call_enter(bootPublishCall_)"));

    EXPECT_THAT(core, HasSubstr("void SwitchWLAN::stop(IOService *provider)"));
    EXPECT_THAT(core, HasSubstr("void SwitchWLAN::free()"));
    EXPECT_THAT(core, HasSubstr("mb_.detach();"));
    EXPECT_THAT(core, HasSubstr("chip_.cancelBoot();"));

    const std::string publish = functionBody(core, "extern \"C\" int switch_wlan_publish(void)");
    ASSERT_FALSE(publish.empty());
    EXPECT_THAT(publish, HasSubstr("candidate->release();\n    return 0;"));
}

TEST(SwitchWlanSource, Sc7SuspendQuiescesInterruptsTimersKeepalivesAndBar0Window)
{
    const std::string core = SourceText("../SwitchWLAN.cpp");
    const std::string offloads = SourceText("../SwitchWLANOffloads.cpp");

    const std::string svc = functionBody(core, "void SwitchWLAN::serviceInterrupt(bool fromMsi)");
    ASSERT_FALSE(svc.empty());
    const size_t d3Ack = svc.find("onWowD3Acked();");
    const size_t rearm = svc.find("mb_.rearmInterrupts();");
    ASSERT_NE(d3Ack, std::string::npos);
    ASSERT_NE(rearm, std::string::npos);
    EXPECT_NE(svc.find("if (sleepPhase_ == SleepPhase::kParked)\n                return;", d3Ack), std::string::npos);

    const std::string sleepFsm = functionBody(offloads, "void SwitchWLAN::startSleepFsm(");
    ASSERT_FALSE(sleepFsm.empty());
    EXPECT_THAT(sleepFsm, Not(HasSubstr("collect_keepalives(")));
    EXPECT_THAT(sleepFsm, HasSubstr("a3ExpiryTimer_->cancelTimeout();"));
    EXPECT_THAT(sleepFsm, HasSubstr("awdlTimer_->cancelTimeout();"));

    const std::string sysSleep = functionBody(offloads, "bool SwitchWLAN::systemSleep()");
    ASSERT_FALSE(sysSleep.empty());
    EXPECT_THAT(sysSleep, HasSubstr("swlan::net::collect_keepalives("));
    EXPECT_THAT(sysSleep, HasSubstr("if (!sleepDone_)"));
    EXPECT_THAT(sysSleep, HasSubstr("parkFinish(false);"));

    const std::string park = functionBody(offloads, "void SwitchWLAN::parkFinish(bool wow)");
    ASSERT_FALSE(park.empty());
    EXPECT_THAT(park, HasSubstr("ioctlTimer_->cancelTimeout();"));

    const std::string resume = functionBody(offloads, "void SwitchWLAN::stepResumeFromWowPcie()");
    ASSERT_FALSE(resume.empty());
    const size_t invPos = resume.find("chip_.invalidateWindow();");
    const size_t enPos = resume.find("mb_.enableInterrupts();");
    ASSERT_NE(invPos, std::string::npos);
    ASSERT_NE(enPos, std::string::npos);
    EXPECT_LT(invPos, enPos);
}

TEST(SwitchWlanSource, PadctlLockReleasedAcrossDelaysAndAddrMonitorBounded)
{
    const std::string pcie = SourceText("../TegraPCIe.cpp");
    const std::string uphy = functionBody(pcie, "bool TegraPcie::uphy(");
    ASSERT_FALSE(uphy.empty());
    const size_t loopPos = uphy.find("for (const uint32_t bit : kAuxMuxLp0)");
    ASSERT_NE(loopPos, std::string::npos);
    const size_t delayPos = uphy.find("IODelay(200);", loopPos);
    const size_t lockPos = uphy.find("SwitchPadctlLocked", loopPos);
    const size_t closeBrace = uphy.find('}', lockPos);
    ASSERT_NE(lockPos, std::string::npos);
    ASSERT_NE(delayPos, std::string::npos);
    ASSERT_NE(closeBrace, std::string::npos);
    EXPECT_LT(closeBrace, delayPos);

    const std::string addrMon = SourceText("../SwitchWLANAddrMonitor.c");
    EXPECT_THAT(addrMon, HasSubstr("ADDR_MAX_MSGS_PER_SYNC"));
    EXPECT_THAT(addrMon, Not(HasSubstr("printf(")));
    EXPECT_THAT(addrMon, HasSubstr("IOLog("));

    const std::string chip = SourceText("../SwitchWLANChip.cpp");
    const std::string macFn = functionBody(chip, "extern \"C\" int switch_wlan_mac(");
    ASSERT_FALSE(macFn.empty());
    EXPECT_THAT(macFn, HasSubstr("__ATOMIC_ACQUIRE"));
    EXPECT_THAT(macFn, HasSubstr("__ATOMIC_RELEASE"));
}

TEST(SwitchWlanSource, ReleaseStripsDiagnosticIoctlsAndIdleStatsWakeups)
{
    const std::string offloads = SourceText("../SwitchWLANOffloads.cpp");
    const std::string core = SourceText("../SwitchWLAN.cpp");

    const std::string onStats = functionBody(offloads, "void SwitchWLAN::onStatsTimer(");
    ASSERT_FALSE(onStats.empty());
    EXPECT_THAT(onStats, Not(HasSubstr("statsTimer_->setTimeoutMS(")));
    EXPECT_THAT(core, HasSubstr("kIdleWatchdogMs"));
    EXPECT_THAT(core, HasSubstr("#if DEVELOPMENT || DEBUG\n        self->coexBringUpAsync();"));

    const std::string logLink = functionBody(offloads, "void SwitchWLAN::logLinkAsync()");
    ASSERT_FALSE(logLink.empty());
    EXPECT_THAT(logLink, HasSubstr("#if DEVELOPMENT || DEBUG"));
    EXPECT_THAT(logLink, HasSubstr("WLC_GET_RATE"));
}

TEST(SwitchWlanSource, En0TxStartAndPassthroughStayOffNetGate)
{
    const std::string net = SourceText("../SwitchWLANNet.cpp");
    const std::string txReady = functionBody(net, "void on_tx_ready()");
    ASSERT_FALSE(txReady.empty());
    EXPECT_THAT(txReady, HasSubstr("ifnet_start(ifp);"));
    EXPECT_THAT(txReady, Not(HasSubstr("signal_en0_tx_start(")));

    const std::string output = functionBody(net, "IOReturn swlan::net::output(");
    ASSERT_FALSE(output.empty());
    EXPECT_THAT(output, HasSubstr("ifnet_start(ifp);"));
    EXPECT_THAT(output, Not(HasSubstr("signal_en0_tx_start(")));

    const std::string uc = SourceText("../SwitchWLANUserClient.cpp");
    const std::string getFn = functionBody(uc, "int en0PassthroughGet(");
    const std::string setFn = functionBody(uc, "int en0PassthroughSet(");
    const std::string scanFn = functionBody(uc, "void schedule_cached_scan(");
    ASSERT_FALSE(getFn.empty());
    ASSERT_FALSE(setFn.empty());
    ASSERT_FALSE(scanFn.empty());
    EXPECT_THAT(getFn, Not(HasSubstr("runAction(")));
    EXPECT_THAT(getFn, Not(HasSubstr("net_gate()")));
    EXPECT_THAT(setFn, Not(HasSubstr("runAction(")));
    EXPECT_THAT(setFn, Not(HasSubstr("net_gate()")));
    EXPECT_THAT(scanFn, Not(HasSubstr("setTimeoutMS(")));
    EXPECT_THAT(scanFn, HasSubstr("kNetBitCachedScan"));
}

}  // namespace
