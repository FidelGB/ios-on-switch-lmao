// SPDX-License-Identifier: BSD-2-Clause-Patent
#include <gmock/gmock.h>
#include <gtest/gtest.h>

#include <filesystem>
#include <fstream>
#include <regex>
#include <set>
#include <sstream>
#include <string>
#include <vector>

#include "bazel/testing/source_text.h"

namespace {

using switch_ios::test::Body;
using switch_ios::test::SourceText;
using testing::HasSubstr;
using testing::Not;

bool isTestOrExcluded(const std::filesystem::path &path)
{
    static const std::set<std::string> kExcludedDrivers = {
        "TegraGM20B", "TegraGM20BMetal", "NativeMetal", "SwitchWLAN", "SwitchBluetooth",
    };
    bool underDrivers = false;
    for (const auto &part : path) {
        const std::string s = part.string();
        if (s == "test" || s == "tests")
            return true;
        if (underDrivers) {
            if (kExcludedDrivers.count(s) != 0)
                return true;
            underDrivers = false;
        }
        if (s == "drivers")
            underDrivers = true;
    }
    return false;
}

std::string stripComments(const std::string &src)
{
    std::string out;
    out.reserve(src.size());
    for (size_t i = 0; i < src.size();) {
        if (i + 1 < src.size() && src[i] == '/' && src[i + 1] == '/') {
            i += 2;
            while (i < src.size() && src[i] != '\n')
                ++i;
            continue;
        }
        if (i + 1 < src.size() && src[i] == '/' && src[i + 1] == '*') {
            i += 2;
            while (i + 1 < src.size() && !(src[i] == '*' && src[i + 1] == '/')) {
                if (src[i] == '\n')
                    out.push_back('\n');
                ++i;
            }
            if (i + 1 < src.size())
                i += 2;
            continue;
        }
        if (src[i] == '"' || src[i] == '\'') {
            const char quote = src[i];
            out.push_back(src[i++]);
            while (i < src.size()) {
                if (src[i] == '\\' && i + 1 < src.size()) {
                    out.push_back(src[i++]);
                    out.push_back(src[i++]);
                    continue;
                }
                const char c = src[i];
                out.push_back(src[i++]);
                if (c == quote)
                    break;
            }
            continue;
        }
        out.push_back(src[i++]);
    }
    return out;
}

std::vector<std::filesystem::path> auditedSources()
{
    std::vector<std::filesystem::path> found;
    for (const char *root : {"drivers", "kits", "diagnostics"}) {
        if (!std::filesystem::exists(root))
            continue;
        for (const auto &entry : std::filesystem::recursive_directory_iterator(
                 root, std::filesystem::directory_options::follow_directory_symlink)) {
            if (!entry.is_regular_file() || isTestOrExcluded(entry.path()))
                continue;
            const std::string ext = entry.path().extension().string();
            if (ext == ".c" || ext == ".cpp" || ext == ".h" || ext == ".mm")
                found.push_back(entry.path());
        }
    }
    return found;
}

std::string readFile(const std::filesystem::path &path)
{
    std::ifstream in(path);
    std::stringstream buffer;
    buffer << in.rdbuf();
    return buffer.str();
}

}  // namespace

TEST(SwitchDriverInvariants, AuditedStatsMacrosRequireDevelopmentOrDebug)
{
    const std::vector<std::filesystem::path> files = auditedSources();
    ASSERT_GT(files.size(), 100u);
    const std::regex ungated(R"(^\s*#\s*if\s+defined\(SWITCH_STATS_(IO|POWER|FRAME|DISPLAY)\))");
    for (const auto &path : files) {
        std::istringstream in(stripComments(readFile(path)));
        std::string line;
        unsigned lineno = 0;
        while (std::getline(in, line)) {
            ++lineno;
            EXPECT_FALSE(std::regex_search(line, ungated)) << path << ":" << lineno << ": " << line;
        }
    }
}

TEST(SwitchDriverInvariants, ThreadCallAllocateWithOptionsUsesOnce)
{
    const std::vector<std::filesystem::path> files = auditedSources();
    ASSERT_GT(files.size(), 100u);
    const std::string needle = "thread_call_allocate_with_options(";
    for (const auto &path : files) {
        const std::string code = stripComments(readFile(path));
        size_t pos = 0;
        while ((pos = code.find(needle, pos)) != std::string::npos) {
            size_t depth = 1;
            size_t i = pos + needle.size();
            while (i < code.size() && depth > 0) {
                if (code[i] == '(')
                    ++depth;
                else if (code[i] == ')')
                    --depth;
                ++i;
            }
            const std::string call = code.substr(pos, i - pos);
            EXPECT_THAT(call, HasSubstr("THREAD_CALL_OPTIONS_ONCE")) << path << ": " << call;
            pos = i;
        }
    }
}

TEST(SwitchDriverInvariants, SdhciNeverClearsAllStatusWith16BitWrite)
{
    const std::string sd = stripComments(SourceText("../../drivers/NativeSwitchBlock/NativeSwitchBlock.cpp"));
    EXPECT_THAT(sd, Not(HasSubstr("w16(STATUS, 0xffff)")));
    EXPECT_THAT(sd, Not(HasSubstr("w16(STATUS, 0xFFFF)")));
}

TEST(SwitchDriverInvariants, LegacyUncompiledDriverPrototypesStayRemoved)
{
    for (const char *removed : {
             "boot/storage/NativeSwitchBlock.cpp",
             "boot/storage/SwitchCryptex.cpp",
             "boot/storage/sdmmc_dma.c",
             "boot/storage/sdmmc_read.c",
             "boot/storage/fat32.c",
             "drivers/NativeMobileDisplay/NativeMobileDisplay.cpp",
         }) {
        EXPECT_FALSE(std::filesystem::exists(removed)) << removed;
    }
}

TEST(SwitchDriverInvariants, AsyncBusAndSc7CrossDriverContractsHold)
{
    EXPECT_THAT(SourceText("../../drivers/TegraI2C/TegraI2C.h"), HasSubstr("tegra_i2c_submit_async("));
    EXPECT_THAT(SourceText("../../drivers/TegraSPI/TegraSPI.h"), HasSubstr("tegra_spi_submit_async("));
    EXPECT_THAT(SourceText("../../kits/SwitchEngineGate/SwitchEngineGate.h"), HasSubstr("drainAndSuspend("));
    EXPECT_THAT(SourceText("../../drivers/SwitchPower/SwitchPower.h"), HasSubstr("switch_sensors_suspend("));
    EXPECT_THAT(SourceText("../../drivers/SwitchButtons/SwitchButtons.h"), HasSubstr("switch_buttons_suspend("));
    EXPECT_THAT(SourceText("../../drivers/SwitchButtons/SwitchButtons.h"), HasSubstr("switch_buttons_resume("));

    const std::string sleepDevices = stripComments(SourceText("../../drivers/SwitchSuspend/SwitchSleepDevices.cpp"));
    const std::string sleepFn = Body(sleepDevices, "SwitchSleepWakeFlags switch_sleep_devices()");
    const std::string wakeFn = Body(sleepDevices, "void switch_wake_devices(bool darkWake)");
    EXPECT_THAT(sleepFn, HasSubstr("switch_sensors_suspend"));
    EXPECT_THAT(sleepFn, HasSubstr("switch_buttons_suspend"));
    EXPECT_THAT(wakeFn, HasSubstr("switch_buttons_resume"));
    const size_t sensorsWake = wakeFn.find("switch_sensors_resume");
    const size_t thermalWake = wakeFn.find("switch_thermal_resume");
    ASSERT_NE(sensorsWake, std::string::npos);
    ASSERT_NE(thermalWake, std::string::npos);
    EXPECT_LT(sensorsWake, thermalWake);
}
