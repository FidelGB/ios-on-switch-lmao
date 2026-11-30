// SPDX-License-Identifier: GPL-2.0-only
#ifndef SWITCH_DISPLAYPORT_TEST_PD_ALT_MODE_STUBS_H
#define SWITCH_DISPLAYPORT_TEST_PD_ALT_MODE_STUBS_H

#include <cstdarg>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <stdexcept>
#include <string>
#include <vector>

using IOReturn = int;
constexpr IOReturn kIOReturnSuccess = 0;

struct Panic : std::runtime_error {
    using std::runtime_error::runtime_error;
};

[[noreturn]] __attribute__((format(printf, 1, 2))) inline void panic(const char *format, ...)
{
    char line[512];
    va_list ap;
    va_start(ap, format);
    vsnprintf(line, sizeof(line), format, ap);
    va_end(ap);
    throw Panic(line);
}

__attribute__((format(printf, 1, 2))) inline void IOLog(const char *, ...)
{}

struct IOLock {
    bool held = false;
};

inline IOLock *IOLockAlloc()
{
    return new IOLock;
}

inline void IOLockFree(IOLock *lock)
{
    delete lock;
}

inline void IOLockLock(IOLock *lock)
{
    if (lock->held)
        throw Panic("IOLock taken twice");
    lock->held = true;
}

inline void IOLockUnlock(IOLock *lock)
{
    if (!lock->held)
        throw Panic("IOLock released while not held");
    lock->held = false;
}

#define OSSafeReleaseNULL(obj) \
    do {                       \
        if (obj) {             \
            (obj)->release();  \
            (obj) = nullptr;   \
        }                      \
    } while (0)

class OSObject {
    int refs = 1;

public:
    virtual ~OSObject() = default;

    void retain() const
    {
        ++const_cast<OSObject *>(this)->refs;
    }

    void release() const
    {
        auto *self = const_cast<OSObject *>(this);
        if (--self->refs == 0)
            delete self;
    }
};

class IOService : public OSObject {};

class IOEventSource : public OSObject {
public:
    OSObject *owner = nullptr;
    bool attached = false;
};

class IOWorkLoop : public OSObject {
public:
    std::vector<IOEventSource *> sources;

    IOReturn addEventSource(IOEventSource *source)
    {
        source->attached = true;
        sources.push_back(source);
        return kIOReturnSuccess;
    }

    IOReturn removeEventSource(IOEventSource *source)
    {
        source->attached = false;
        for (auto it = sources.begin(); it != sources.end(); ++it) {
            if (*it == source) {
                sources.erase(it);
                break;
            }
        }
        return kIOReturnSuccess;
    }
};

class IOTimerEventSource : public IOEventSource {
public:
    typedef void (*Action)(OSObject *owner, IOTimerEventSource *sender);
    Action action = nullptr;
    bool armed = false;
    uint32_t timeoutMs = 0;
    static inline std::vector<IOTimerEventSource *> all;

    static IOTimerEventSource *timerEventSource(OSObject *owner, Action action)
    {
        auto *timer = new IOTimerEventSource;
        timer->owner = owner;
        timer->action = action;
        all.push_back(timer);
        return timer;
    }

    ~IOTimerEventSource() override
    {
        for (auto it = all.begin(); it != all.end(); ++it) {
            if (*it == this) {
                all.erase(it);
                break;
            }
        }
    }

    IOReturn setTimeoutMS(uint32_t ms)
    {
        if (!attached)
            throw Panic("setTimeoutMS on detached timer");
        armed = true;
        timeoutMs = ms;
        return kIOReturnSuccess;
    }

    void cancelTimeout()
    {
        armed = false;
    }

    void fire()
    {
        if (!armed)
            throw Panic("timer fired while disarmed");
        armed = false;
        action(owner, this);
    }
};

#endif
