// SPDX-License-Identifier: BSD-2-Clause-Patent
#pragma once
#include <atomic>
#include <condition_variable>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <mutex>
#include <thread>
#include <unordered_map>
#include <vector>

using IOReturn = int32_t;
using IOOptionBits = uint32_t;
using UInt32 = uint32_t;
using vm_size_t = size_t;
using task_t = void *;
using boolean_t = int;
using IOInterruptState = int;

constexpr IOReturn kIOReturnSuccess = 0;
constexpr IOReturn kIOReturnError = -536870212;
constexpr IOReturn kIOReturnNotReady = -536870184;
constexpr IOReturn kIOReturnBadArgument = -536870206;
constexpr IOReturn kIOReturnUnsupported = -536870201;

constexpr uint32_t kSecondScale = 1000000000u;
constexpr uint32_t kIOTimeOptionsWithLeeway = 1u;

constexpr UInt32 kIOMessageSystemWillSleep = 0xe0000280u;
constexpr UInt32 kIOMessageSystemWillNotSleep = 0xe0000290u;
constexpr UInt32 kIOMessageSystemWillPowerOn = 0xe0000320u;
constexpr UInt32 kIOMessageSystemHasPoweredOn = 0xe0000300u;

struct IOLock {
    std::mutex mutex;
    bool freed = false;
};

struct IOSimpleLock {
    std::mutex mutex;
};

inline IOLock *IOLockAlloc()
{
    return new IOLock;
}

inline void IOLockFree(IOLock *lock)
{
    lock->freed = true;
    delete lock;
}

inline void IOLockLock(IOLock *lock) __attribute__((no_thread_safety_analysis))
{
    lock->mutex.lock();
}

inline void IOLockUnlock(IOLock *lock) __attribute__((no_thread_safety_analysis))
{
    lock->mutex.unlock();
}

inline IOInterruptState IOSimpleLockLockDisableInterrupt(IOSimpleLock *lock) __attribute__((no_thread_safety_analysis))
{
    lock->mutex.lock();
    return 1;
}

inline void IOSimpleLockUnlockEnableInterrupt(IOSimpleLock *lock, IOInterruptState)
    __attribute__((no_thread_safety_analysis))
{
    lock->mutex.unlock();
}

inline void clock_interval_to_absolutetime_interval(uint32_t interval, uint32_t scale, uint64_t *result)
{
    *result = static_cast<uint64_t>(interval) * static_cast<uint64_t>(scale);
}

inline uint64_t mach_absolute_time()
{
    static std::atomic<uint64_t> gNow{1000000000ULL};
    return gNow.fetch_add(1000ULL, std::memory_order_relaxed);
}

inline void IOLog(const char *, ...)
{}

class IOService;
class IOTimerEventSource;

namespace watchdog_stub {
inline thread_local unsigned gGateDepth = 0;
inline bool gFailAddEventSource = false;
inline unsigned gRemoveEventSourceCalls = 0;
inline unsigned gDoubleRemoveCalls = 0;
inline unsigned gPowerRegisterInGate = 0;
inline unsigned gPowerRemoveInGate = 0;
inline unsigned gNubLookupInGate = 0;
inline unsigned gPowerRemoveCalls = 0;
inline IOTimerEventSource *gLastTimer = nullptr;
inline void (*gOnRegisterService)(IOService *) = nullptr;
inline std::mutex gThreadCallDoneMu;
inline std::condition_variable gThreadCallDoneCv;
inline unsigned gThreadCallCompletions = 0;
}  // namespace watchdog_stub

using thread_call_param_t = void *;
using thread_call_func_t = void (*)(thread_call_param_t, thread_call_param_t);
using thread_call_priority_t = int;
using thread_call_options_t = uint32_t;

constexpr thread_call_priority_t THREAD_CALL_PRIORITY_KERNEL = 1;
constexpr thread_call_options_t THREAD_CALL_OPTIONS_ONCE = 1u;

struct thread_call {
    thread_call_func_t func = nullptr;
    thread_call_param_t param0 = nullptr;
    thread_call_options_t options = 0;
    std::mutex mu;
    std::condition_variable cv;
    bool pending = false;
    bool running = false;
    bool shutdown = false;
    std::thread worker;
};

using thread_call_t = thread_call *;

inline thread_call_t thread_call_allocate_with_options(thread_call_func_t func, thread_call_param_t param0,
                                                       thread_call_priority_t, thread_call_options_t options)
{
    auto *call = new thread_call;
    call->func = func;
    call->param0 = param0;
    call->options = options;
    call->worker = std::thread([call] {
        std::unique_lock<std::mutex> lock(call->mu);
        for (;;) {
            call->cv.wait(lock, [call] {
                return call->pending || call->shutdown;
            });
            if (call->shutdown && !call->pending)
                return;
            if (!call->pending)
                continue;
            call->pending = false;
            call->running = true;
            lock.unlock();
            call->func(call->param0, nullptr);
            lock.lock();
            call->running = false;
            call->cv.notify_all();
            {
                const std::lock_guard<std::mutex> doneGuard(watchdog_stub::gThreadCallDoneMu);
                ++watchdog_stub::gThreadCallCompletions;
            }
            watchdog_stub::gThreadCallDoneCv.notify_all();
        }
    });
    return call;
}

inline boolean_t thread_call_enter(thread_call_t call)
{
    bool wasPending = false;
    {
        const std::lock_guard<std::mutex> guard(call->mu);
        wasPending = call->pending;
        call->pending = true;
    }
    call->cv.notify_all();
    return wasPending ? 1 : 0;
}

inline boolean_t thread_call_cancel_wait(thread_call_t call)
{
    std::unique_lock<std::mutex> lock(call->mu);
    const bool cancelled = call->pending;
    call->pending = false;
    call->cv.wait(lock, [call] {
        return !call->running;
    });
    return cancelled ? 1 : 0;
}

inline boolean_t thread_call_free(thread_call_t call)
{
    {
        const std::lock_guard<std::mutex> guard(call->mu);
        call->shutdown = true;
    }
    call->cv.notify_all();
    if (call->worker.joinable())
        call->worker.join();
    delete call;
    return 1;
}

class OSObject {
public:
    virtual ~OSObject() = default;

    void retain()
    {
        refs_.fetch_add(1, std::memory_order_relaxed);
    }

    void release()
    {
        if (refs_.fetch_sub(1, std::memory_order_acq_rel) == 1 && heapOwned_)
            delete this;
    }

    virtual void free()
    {}

    bool heapOwned_ = false;
    std::atomic<int> refs_{1};
};

#define OSSafeReleaseNULL(ptr) \
    do {                       \
        if (ptr) {             \
            (ptr)->release();  \
            (ptr) = nullptr;   \
        }                      \
    } while (0)

#define OSDynamicCast(cls, obj) (dynamic_cast<cls *>(obj))
#define OSDeclareDefaultStructors(cls)
#define OSDefineMetaClassAndStructors(cls, super)

class OSNumber : public OSObject {};

class OSString : public OSObject {};

class OSData : public OSObject {};

class OSDictionary : public OSObject {
public:
    virtual OSObject *getObject(const char *) const
    {
        return nullptr;
    }

    virtual unsigned getCount() const
    {
        return 0;
    }
};

class IOUserClient : public OSObject {};
class IOService;
class IOPMrootDomain;

class IOEventSource : public OSObject {};

class IOTimerEventSource : public IOEventSource {
public:
    using Action = void (*)(OSObject *, IOTimerEventSource *);

    static IOTimerEventSource *timerEventSource(OSObject *owner, Action action)
    {
        auto *src = new IOTimerEventSource;
        src->heapOwned_ = true;
        src->owner = owner;
        src->action = action;
        watchdog_stub::gLastTimer = src;
        return src;
    }

    void wakeAtTime(uint64_t abstime)
    {
        wakeAtTime(0, abstime, 0);
    }

    void wakeAtTime(uint32_t, uint64_t abstime, uint64_t)
    {
        const std::lock_guard<std::mutex> guard(mu);
        armed = true;
        lastDeadline = abstime;
        ++wakeCalls;
    }

    void cancelTimeout()
    {
        const std::lock_guard<std::mutex> guard(mu);
        armed = false;
        ++cancelCalls;
    }

    OSObject *owner = nullptr;
    Action action = nullptr;
    std::mutex mu;
    bool armed = false;
    uint64_t lastDeadline = 0;
    unsigned wakeCalls = 0;
    unsigned cancelCalls = 0;
};

class IOInterruptEventSource : public IOEventSource {
public:
    using Action = void (*)(OSObject *, IOInterruptEventSource *, int);
};

class IOFilterInterruptEventSource : public IOInterruptEventSource {
public:
    using Filter = bool (*)(OSObject *, IOFilterInterruptEventSource *);

    static IOFilterInterruptEventSource *filterInterruptEventSource(OSObject *owner, Action action, Filter filter,
                                                                    IOService *provider, int)
    {
        auto *src = new IOFilterInterruptEventSource;
        src->heapOwned_ = true;
        src->owner = owner;
        src->action = action;
        src->filter = filter;
        src->provider = provider;
        return src;
    }

    void enable()
    {
        enabled = true;
        ++enableCalls;
    }

    void disable()
    {
        enabled = false;
        ++disableCalls;
    }

    OSObject *owner = nullptr;
    Action action = nullptr;
    Filter filter = nullptr;
    IOService *provider = nullptr;
    bool enabled = false;
    unsigned enableCalls = 0;
    unsigned disableCalls = 0;
};

class IOWorkLoop : public OSObject {
public:
    using Action = IOReturn (*)(OSObject *, void *, void *, void *, void *);

    static IOWorkLoop *workLoop()
    {
        auto *wl = new IOWorkLoop;
        wl->heapOwned_ = true;
        return wl;
    }

    IOReturn addEventSource(IOEventSource *es)
    {
        const std::lock_guard<std::recursive_mutex> guard(gate_);
        if (watchdog_stub::gFailAddEventSource)
            return kIOReturnError;
        added_[es] = true;
        return kIOReturnSuccess;
    }

    IOReturn removeEventSource(IOEventSource *es)
    {
        const std::lock_guard<std::recursive_mutex> guard(gate_);
        ++watchdog_stub::gRemoveEventSourceCalls;
        if (!added_[es])
            ++watchdog_stub::gDoubleRemoveCalls;
        added_[es] = false;
        return kIOReturnSuccess;
    }

    IOReturn runAction(Action action, OSObject *target, void *a0 = nullptr, void *a1 = nullptr, void *a2 = nullptr,
                       void *a3 = nullptr)
    {
        const std::lock_guard<std::recursive_mutex> guard(gate_);
        ++watchdog_stub::gGateDepth;
        const IOReturn rc = action(target, a0, a1, a2, a3);
        --watchdog_stub::gGateDepth;
        return rc;
    }

private:
    std::recursive_mutex gate_;
    std::unordered_map<IOEventSource *, bool> added_;
};

class IONotifier : public OSObject {
public:
    void remove()
    {
        if (watchdog_stub::gGateDepth > 0)
            ++watchdog_stub::gPowerRemoveInGate;
        ++watchdog_stub::gPowerRemoveCalls;
        release();
    }
};

using IOServiceInterestHandler = IOReturn (*)(void *, void *, UInt32, IOService *, void *, vm_size_t);

class IOService : public OSObject {
public:
    static IOPMrootDomain *getPMRootDomain();

    virtual bool start(IOService *)
    {
        return true;
    }

    virtual void stop(IOService *)
    {
        ++stopCalls;
    }

    virtual void registerService(IOOptionBits = 0)
    {
        if (watchdog_stub::gOnRegisterService)
            watchdog_stub::gOnRegisterService(this);
        ++registerCalls;
    }

    virtual IOReturn newUserClient(task_t, void *, UInt32, OSDictionary *, IOUserClient **)
    {
        return kIOReturnSuccess;
    }

    virtual IOReturn setProperties(OSObject *)
    {
        return kIOReturnSuccess;
    }

    void setProperty(const char *, const char *)
    {}

    void setProperty(const char *, bool)
    {}

    void setProperty(const char *, unsigned long long, unsigned)
    {}

    void setProperty(const char *, OSObject *)
    {}

    unsigned stopCalls = 0;
    unsigned registerCalls = 0;
};

class IOPMrootDomain : public IOService {};

class IOWatchdog : public IOService {
public:
    void stop(IOService *provider) override
    {
        ++watchdogStopCalls;
        disableWatchdog();
        IOService::stop(provider);
    }

    IOReturn newUserClient(task_t, void *, UInt32, OSDictionary *, IOUserClient **) override
    {
        ++watchdogNewUserClientCalls;
        return kIOReturnSuccess;
    }

    virtual void enableWatchdog() = 0;
    virtual void disableWatchdog() = 0;
    virtual void petWatchdog() = 0;

    IOSimpleLock *checkinLock()
    {
        return &checkinLock_;
    }

    bool userspaceMonitoring() const
    {
        return userspaceMonitoring_;
    }

    void setUserspaceMonitoring(bool v)
    {
        userspaceMonitoring_ = v;
    }

    void setIOKitMonitoring(bool v)
    {
        ioKitMonitoring_ = v;
    }

    bool ioKitMonitoring() const
    {
        return ioKitMonitoring_;
    }

    uint64_t checkinDeadline() const
    {
        return checkinDeadline_;
    }

    void setCheckinDeadline(uint64_t v)
    {
        checkinDeadline_ = v;
    }

    unsigned watchdogStopCalls = 0;
    unsigned watchdogNewUserClientCalls = 0;

private:
    IOSimpleLock checkinLock_;
    bool userspaceMonitoring_ = false;
    bool ioKitMonitoring_ = true;
    uint64_t checkinDeadline_ = 0;
};

extern "C" {
bool switch_original_watchdog_start(IOWatchdog *watchdog, IOService *provider, void *unused, uint32_t flags);
void switch_original_watchdog_check(IOWatchdog *watchdog);
boolean_t IOPMRootDomainGetWillShutdown(void);
IONotifier *registerPrioritySleepWakeInterest(IOServiceInterestHandler handler, void *self, void *ref = nullptr);
}
