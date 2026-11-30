// XNU takes ml_processor_info_t's powergate_latency as cpu_idle_latency (both trees' machine_routines.c), and
// ml_delay_should_spin() spins short IODelay() calls shorter than cpu_idle_latency instead of timer-sleeping.
#include <gmock/gmock.h>
#include <gtest/gtest.h>

#include <regex>
#include <string>

#include "bazel/testing/source_text.h"

using switch_ios::test::Body;
using switch_ios::test::SourceText;
using testing::HasSubstr;
using testing::Not;

TEST(ArmCpuSource, RegistersEachCoreWithShortSpinLatency)
{
    const std::string source = SourceText("../ArmCpu.cpp");
    EXPECT_THAT(source, HasSubstr("ml_processor_register(&info"));
    const std::regex latency(R"(info\.powergate_latency = 25000;)");
    EXPECT_EQ(std::distance(std::sregex_iterator(source.begin(), source.end(), latency), std::sregex_iterator()), 2);
}

TEST(ArmCpuSource, UsesMmioHelpersEventWaitsAndAtomics)
{
    const std::string cpu = SourceText("../ArmCpu.cpp");
    const std::string idle = SourceText("../ArmCpuIdle.cpp");

    EXPECT_THAT(cpu, Not(HasSubstr("*reinterpret_cast<volatile uint8_t *>")));
    EXPECT_THAT(idle, Not(HasSubstr("*reinterpret_cast<volatile uint8_t *>")));
    EXPECT_THAT(Body(cpu, "void ArmCpu::registerPmuInterrupt()"), HasSubstr("switch_mmio_read8("));

    const std::string claim = Body(idle, "bool claimTimers(");
    EXPECT_THAT(claim, HasSubstr("switch_mmio_read8("));
    const size_t readPos = claim.find("switch_mmio_read8(");
    const size_t enablePos = claim.find("nub->enableInterrupt(0)");
    ASSERT_NE(readPos, std::string::npos);
    ASSERT_NE(enablePos, std::string::npos);
    EXPECT_LT(readPos, enablePos);
    EXPECT_THAT(claim, HasSubstr("disableInterrupt(0)"));
    EXPECT_THAT(claim, HasSubstr("unregisterInterrupt(0)"));

    EXPECT_THAT(Body(cpu, "void ArmCpu::drainPending()"), HasSubstr("cpu->release();"));
    EXPECT_THAT(Body(cpu, "bool ArmCpu::start("), HasSubstr("__atomic_load_n(&gBootRegistered, __ATOMIC_ACQUIRE)"));
    EXPECT_THAT(Body(cpu, "void ArmCpu::otherInterrupt("),
                HasSubstr("__atomic_add_fetch(&armcpu_spi_unhandled, 1u, __ATOMIC_RELAXED)"));

    const std::string observe = Body(cpu, "void ArmCpu::observeThread(");
    const std::string observeAll = Body(cpu, "void ArmCpu::observeAllThread(");
    EXPECT_THAT(observe, Not(HasSubstr("IOSleep")));
    EXPECT_THAT(observeAll, Not(HasSubstr("IOSleep")));
    EXPECT_THAT(observe, HasSubstr("clock_interval_to_deadline("));
    EXPECT_THAT(observeAll, HasSubstr("clock_interval_to_deadline("));
    EXPECT_THAT(observe, HasSubstr("assert_wait_deadline("));
    EXPECT_THAT(observeAll, HasSubstr("assert_wait_deadline("));
    EXPECT_THAT(observe, HasSubstr("thread_wakeup("));
    EXPECT_THAT(Body(cpu, "void ArmCpu::startThread("), HasSubstr("thread_wakeup("));
    EXPECT_THAT(Body(cpu, "static void gicV2IpiObserved("), HasSubstr("thread_wakeup("));
}
