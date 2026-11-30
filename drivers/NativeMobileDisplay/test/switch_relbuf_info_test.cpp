// SPDX-License-Identifier: BSD-2-Clause-Patent
#include <gtest/gtest.h>

#include <cstdint>
#include <string>
#include <vector>

#include "../SwitchRelbufInfo.h"
#include "bazel/testing/source_text.h"

using switch_ios::test::Block;
using switch_ios::test::CodeText;
using switch_ios::test::SourceText;

namespace {

TEST(SwitchRelbufInfo, PackPayloadMatchesRelbufinfoNotifyFuncLayout)
{
    uint64_t words[switch_relbuf_info::kPayloadWords] = {};
    const uint64_t t1 = 0x1122334455667788ULL;
    const uint64_t t2 = 0x99aabbccddeeff01ULL;
    switch_relbuf_info::packPayload(42u, t1, t2, words);
    EXPECT_EQ(words[0], 42u);
    EXPECT_EQ(words[1], 0x55667788u);
    EXPECT_EQ(words[2], 0x11223344u);
    EXPECT_EQ(words[3], 0xddeeff01u);
    EXPECT_EQ(words[4], 0x99aabbccu);
    // Reconstruct exactly as 24B119 IOMobileFramebuffer _RelbufinfoNotifyFunc does.
    EXPECT_EQ((words[1] & 0xffffffffULL) | ((words[2] & 0xffffffffULL) << 32), t1);
    EXPECT_EQ((words[3] & 0xffffffffULL) | ((words[4] & 0xffffffffULL) << 32), t2);
}

TEST(SwitchRelbufInfo, NotificationCallFilterMatchesSelector72Type7Only)
{
    const uint64_t enableRelbuf[4] = {0x22d29eb20ULL, 0x10000ULL, 7ULL, 0ULL};
    const uint64_t disableRelbuf[4] = {0ULL, 0ULL, 7ULL, 0ULL};
    const uint64_t enableVsync[4] = {0x22d29eb20ULL, 0x10000ULL, 5ULL, 0ULL};
    const uint64_t enableFrameInfo[4] = {0x22d29eb20ULL, 0x10000ULL, 3ULL, 0ULL};

    EXPECT_TRUE(switch_relbuf_info::isNotificationCall(72, enableRelbuf, 4));
    EXPECT_TRUE(switch_relbuf_info::isNotificationCall(72, disableRelbuf, 4));
    EXPECT_FALSE(switch_relbuf_info::isNotificationCall(72, enableVsync, 4));
    EXPECT_FALSE(switch_relbuf_info::isNotificationCall(72, enableFrameInfo, 4));
    EXPECT_FALSE(switch_relbuf_info::isNotificationCall(12, enableRelbuf, 4));
    EXPECT_FALSE(switch_relbuf_info::isNotificationCall(72, enableRelbuf, 2));
    EXPECT_FALSE(switch_relbuf_info::isNotificationCall(72, nullptr, 4));
}

TEST(SwitchRelbufInfo, ClientLifecyclePortReplacementEnableDisableAndDetach)
{
    switch_relbuf_info::Table<void *, uintptr_t, void *> table;
    void *c1 = reinterpret_cast<void *>(0x1000);
    void *c2 = reinterpret_cast<void *>(0x2000);
    void *t1 = reinterpret_cast<void *>(0xa000);
    void *t2 = reinterpret_cast<void *>(0xb000);

    uintptr_t replaced = 99;
    EXPECT_FALSE(table.registerPort(c1, 0x11, replaced));
    EXPECT_EQ(replaced, 0u);
    EXPECT_FALSE(table.setEnabled(c1, 0xdeadbeef, 0x1234));

    ASSERT_TRUE(table.attach(c1, t1));
    ASSERT_TRUE(table.attach(c2, t2));
    EXPECT_FALSE(table.anyReady());

    // Register port then enable (IOMFBServer's order: GetRunLoopSource(7) then RelbufInfo(..., 1)).
    EXPECT_TRUE(table.registerPort(c1, 0x11, replaced));
    EXPECT_EQ(replaced, 0u);
    EXPECT_FALSE(table.anyReady());
    EXPECT_TRUE(table.setEnabled(c1, 0x22d29eb20ULL, 0xfaceULL));
    EXPECT_TRUE(table.anyReady());

    // Enable before port also works once port arrives.
    EXPECT_TRUE(table.setEnabled(c2, 0x22d29eb20ULL, 0xbeefULL));
    EXPECT_TRUE(table.registerPort(c2, 0x22, replaced));
    EXPECT_EQ(replaced, 0u);

    struct Sent {
        uintptr_t port;
        uint64_t cb;
        uint64_t ref;
        void *task;
    };

    std::vector<Sent> sent;
    const auto collect = [&] {
        sent.clear();
        return table.forEachReady([&](uintptr_t port, uint64_t cb, uint64_t ref, void *task) {
            sent.push_back({port, cb, ref, task});
        });
    };

    EXPECT_EQ(collect(), 2u);
    ASSERT_EQ(sent.size(), 2u);
    EXPECT_EQ(sent[0].port, 0x11u);
    EXPECT_EQ(sent[0].ref, 0xfaceULL);
    EXPECT_EQ(sent[0].task, t1);
    EXPECT_EQ(sent[1].port, 0x22u);
    EXPECT_EQ(sent[1].ref, 0xbeefULL);
    EXPECT_EQ(sent[1].task, t2);

    // Replacing a port returns the old port for release and preserves enabled state.
    EXPECT_TRUE(table.registerPort(c1, 0x33, replaced));
    EXPECT_EQ(replaced, 0x11u);
    EXPECT_EQ(collect(), 2u);
    EXPECT_EQ(sent[0].port, 0x33u);

    // Disabling via callback == 0 keeps the registered port until detach, but stops delivery.
    EXPECT_TRUE(table.setEnabled(c1, 0, 0));
    EXPECT_EQ(collect(), 1u);
    EXPECT_EQ(sent[0].port, 0x22u);

    // Clearing port with 0 disables delivery and hands back the prior port.
    EXPECT_TRUE(table.registerPort(c2, 0, replaced));
    EXPECT_EQ(replaced, 0x22u);
    EXPECT_FALSE(table.anyReady());
    EXPECT_EQ(collect(), 0u);

    // Detach releases the remaining port owned by c1 and is idempotent on repeat calls (clientClose then free).
    uintptr_t owned = 0;
    EXPECT_TRUE(table.detach(c1, owned));
    EXPECT_EQ(owned, 0x33u);
    EXPECT_FALSE(table.detach(c1, owned));
    EXPECT_EQ(owned, 0u);

    EXPECT_TRUE(table.detach(c2, owned));
    EXPECT_EQ(owned, 0u);
}

TEST(SwitchRelbufInfo, TableHandlesFullCapacityCleanly)
{
    switch_relbuf_info::Table<void *, uintptr_t, void *> table;
    for (unsigned i = 0; i < switch_relbuf_info::kMaxClients; ++i)
        EXPECT_TRUE(table.attach(reinterpret_cast<void *>(uintptr_t(0x100 + i)), nullptr));
    EXPECT_FALSE(table.attach(reinterpret_cast<void *>(uintptr_t(0x999)), nullptr));

    uintptr_t owned = 0;
    EXPECT_TRUE(table.detach(reinterpret_cast<void *>(uintptr_t(0x103)), owned));
    EXPECT_TRUE(table.attach(reinterpret_cast<void *>(uintptr_t(0x999)), nullptr));
}

TEST(SwitchRelbufInfoSource, WiredUnder24B119AndNotifiesAfterCompleteCurrentSwap)
{
    const std::string display = SourceText("../NativeLegacyDisplay.cpp");
    EXPECT_TRUE(CodeText(display).has("setProperty(\"SupportRelbufInfoCb\", 1ULL, 32);"));
    EXPECT_FALSE(CodeText(display).has("relbufLock"));
    const CodeText retire = Block(display, "bool retireSwap(const OriginalLegacySwapRequest *request, bool force)");
    EXPECT_TRUE(retire.before("IOMobileFramebufferLegacy::completeCurrentSwap();", "notifyRelbufInfo(retiredId,"));
    const CodeText notify = Block(display, "static void notifyRelbufInfo(uint32_t retiredId, uint64_t shownAt)");
    EXPECT_TRUE(notify.has("relbufClients.anyReady()"));
    EXPECT_TRUE(notify.has("sendAsyncResult64WithOptions("));
    EXPECT_TRUE(notify.has("kIOUserNotifyOptionCanDrop"));
    EXPECT_FALSE(notify.has("IOLockLock"));
    const CodeText reg = Block(display, "static IOReturn relbufRegisterPort(IOUserClient *client, mach_port_t port)");
    EXPECT_TRUE(reg.before("loop->runAction(", "releaseNotificationPort("));
    const CodeText detach = Block(display, "static void relbufDetach(IOUserClient *client)");
    EXPECT_TRUE(detach.before("loop->runAction(", "releaseNotificationPort("));
    const CodeText hook = Block(display, "static void hookPrimaryClient(IOUserClient *client, task_t task)");
    EXPECT_TRUE(hook.has("loop->runAction("));
    EXPECT_TRUE(hook.has("sharedPatchedClientVtable(table)"));
    const CodeText shared = Block(display, "static uintptr_t *sharedPatchedClientVtable(const uintptr_t *table)");
    EXPECT_TRUE(shared.has("slot.table[kRegisterPort64Slot] = reinterpret_cast<uintptr_t>(&relbufRegisterPort64);"));
    EXPECT_TRUE(shared.has("slot.table[kClientCloseSlot] = reinterpret_cast<uintptr_t>(&relbufClientClose);"));
    EXPECT_TRUE(shared.has("slot.table[kFreeSlot] = reinterpret_cast<uintptr_t>(&relbufClientFree);"));
}

}  // namespace
