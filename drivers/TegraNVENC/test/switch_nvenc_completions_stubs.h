// SPDX-License-Identifier: BSD-2-Clause-Patent
#pragma once
#include <gtest/gtest.h>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <functional>
#include <map>
#include <string>
#include <vector>
#include <mach/port.h>

using IOReturn = int32_t;
using UInt32 = uint32_t;
using io_user_reference_t = uint64_t;
using task_t = void *;
using IOOptionBits = uint32_t;
using OSAsyncReference64 = io_user_reference_t[8];
constexpr IOReturn kIOReturnSuccess = 0, kIOReturnBadArgument = int32_t(0xe00002c2),
                   kIOReturnIOError = int32_t(0xe00002ca), kIOReturnNotOpen = int32_t(0xe00002cd);
constexpr int THREAD_UNINT = 0;
constexpr int THREAD_CALL_PRIORITY_KERNEL = 0;
constexpr uint32_t THREAD_CALL_OPTIONS_ONCE = 1;

struct IOLock {
    bool locked = false;
};

inline IOLock *IOLockAlloc()
{
    return new IOLock;
}

inline void IOLockFree(IOLock *lock)
{
    EXPECT_FALSE(lock->locked);
    delete lock;
}

inline void IOLockLock(IOLock *lock)
{
    EXPECT_FALSE(lock->locked);
    lock->locked = true;
}

inline void IOLockUnlock(IOLock *lock)
{
    EXPECT_TRUE(lock->locked);
    lock->locked = false;
}

inline int IOLockSleep(IOLock *lock, void *, int)
{
    EXPECT_TRUE(lock->locked);
    return 0;
}

inline void IOLockWakeup(IOLock *lock, void *, bool)
{
    EXPECT_TRUE(lock->locked);
}

using thread_call_param_t = void *;
using thread_call_func_t = void (*)(thread_call_param_t, thread_call_param_t);

struct TestThreadCall {
    thread_call_func_t fn = nullptr;
    thread_call_param_t param0 = nullptr;
    bool pending = false;
};

using thread_call_t = TestThreadCall *;

inline bool switch_test_defer_worker = false;
inline thread_call_t switch_test_last_call = nullptr;

inline thread_call_t thread_call_allocate_with_options(thread_call_func_t fn, thread_call_param_t param0, int, uint32_t)
{
    auto *call = new TestThreadCall{fn, param0, false};
    switch_test_last_call = call;
    return call;
}

inline bool thread_call_enter(thread_call_t call)
{
    const bool already = call->pending;
    call->pending = true;
    if (!switch_test_defer_worker) {
        call->pending = false;
        call->fn(call->param0, nullptr);
    }
    return already;
}

inline bool thread_call_cancel_wait(thread_call_t call)
{
    const bool was = call->pending;
    call->pending = false;
    return was;
}

inline void thread_call_free(thread_call_t call)
{
    if (switch_test_last_call == call)
        switch_test_last_call = nullptr;
    delete call;
}

inline void switch_test_run_worker()
{
    if (switch_test_last_call && switch_test_last_call->pending) {
        switch_test_last_call->pending = false;
        switch_test_last_call->fn(switch_test_last_call->param0, nullptr);
    }
}

#define IONewZero(type, count)         static_cast<type *>(std::calloc((count), sizeof(type)))
#define IODelete(pointer, type, count) ((void)(count), std::free(pointer))

struct SwitchTestSent {
    mach_port_t port;
    IOReturn result;
    std::vector<io_user_reference_t> arguments;
};

struct SwitchTestCacheOp {
    std::string op;
    uintptr_t address;
};

inline std::vector<SwitchTestSent> switch_test_sent;
inline std::vector<mach_port_t> switch_test_released_ports;
inline std::map<mach_port_t, int> switch_test_rights;
inline std::function<void(mach_port_t)> switch_test_on_release;
inline std::vector<SwitchTestCacheOp> switch_test_cache_ops;
inline std::function<void()> switch_test_on_send;

inline IOReturn switch_test_send(OSAsyncReference64 reference, IOReturn result, io_user_reference_t *arguments,
                                 UInt32 count)
{
    if (switch_test_on_send)
        switch_test_on_send();
    const auto port = mach_port_t(reference[0]);
    EXPECT_GT(switch_test_rights[port], 0) << "a reply on a port the kernel holds no right to";
    switch_test_sent.push_back({port, result, {arguments, arguments + count}});
    return kIOReturnSuccess;
}

inline void switch_test_refer(OSAsyncReference64 reference, mach_port_t port, task_t)
{
    std::memset(reference, 0, sizeof(OSAsyncReference64));
    reference[0] = port;
}

class IOUserClient {
public:
    static IOReturn releaseNotificationPort(mach_port_t port)
    {
        EXPECT_GT(switch_test_rights[port], 0) << "send right count overflow";
        --switch_test_rights[port];
        switch_test_released_ports.push_back(port);
        if (switch_test_on_release)
            switch_test_on_release(port);
        return kIOReturnSuccess;
    }
};

class IOMemoryDescriptor {};

class IOBufferMemoryDescriptor : public IOMemoryDescriptor {};
