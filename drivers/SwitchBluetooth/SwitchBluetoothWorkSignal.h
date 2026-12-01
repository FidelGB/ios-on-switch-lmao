// SPDX-License-Identifier: BSD-2-Clause-Patent
#ifndef SWITCH_BLUETOOTH_WORK_SIGNAL_H
#define SWITCH_BLUETOOTH_WORK_SIGNAL_H

#include <IOKit/IOEventSource.h>
#include <stdint.h>

// Lock-free multi-producer coalescing signal into SwitchBluetooth's IOWorkLoop.
// Safe to trigger from primary ISR, APB DMA callbacks, BSD socket/devfs paths, or another work loop.
// NOLINTNEXTLINE(misc-use-internal-linkage): OSDefineMetaClassAndStructors needs external linkage
class SwitchBluetoothWorkSignal : public IOEventSource {
    // NOLINTNEXTLINE(misc-explicit-constructor): IOKit's structors macro declares the metaclass constructor
    OSDeclareDefaultStructors(SwitchBluetoothWorkSignal);

public:
    using Handler = void (*)(void *context, uint32_t bits);

    static SwitchBluetoothWorkSignal *withHandler(OSObject *owner, Handler handler, void *context);

    void trigger(uint32_t bits)
    {
        if (!bits)
            return;
        if ((__atomic_fetch_or(&pending_, bits, __ATOMIC_ACQ_REL) & bits) != bits)
            signalWorkAvailable();
    }

protected:
    bool checkForWork() override;

private:
    uint32_t pending_ = 0;
    Handler handler_ = nullptr;
    void *context_ = nullptr;
};

#endif
