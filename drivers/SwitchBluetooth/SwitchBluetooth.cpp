// SPDX-License-Identifier: BSD-2-Clause-Patent
// Switch OLED Bluetooth: the BCM4356A3's Bluetooth core on UART-D, brought up here and handed to iOS's Bluetooth
// daemons as the H4 byte stream they open on an iPad. Boot-arg switch-no-bt turns it off; see SwitchBluetooth.h.
//
// Hardware (switchroot tegra210b01-nx-common.dtsi / tegra210b01-fric-{gpio,pinmux}.dtsi, the OLED DTB):
// serial@70006300 is "nvidia,tegra114-hsuart" with a "brcm,bcm43438-bt" child: max-speed 3000000, RTS/CTS on
// uart4_{tx,rx,rts,cts}_pi4..7 (function uartd), shutdown-gpios PH4 (BT_REG_ON, active high), device-wakeup-gpios
// PH3 (active low), PH5 the chip's host wake (input). Interrupt: GIC SPI 90, level high = INTID 122 (Linux
// tegra210.dtsi:655 `interrupts = <GIC_SPI 90 IRQ_TYPE_LEVEL_HIGH>`; OLED DTB serial@70006300 `<0x00 0x5a 0x04>`;
// MyEcoria/nxk user/bluetooth "UART-D interrupt: SPI 90").
//
// Bring-up (MyEcoria/nxk user/bluetooth/src/{main,bcm,uart}.rs, proven on a Switch; Linux hci_bcm.c / btbcm.c):
// BT_REG_ON low 50 ms, high, 200 ms; HCI Reset at 115200; Broadcom 0xFC18 to 3 Mbaud; 0xFC2E download minidriver,
// 50 ms; the .hcd's own records (0xFC4C Write_RAM ... 0xFC4E Launch_RAM); 500 ms; the patched firmware restarts
// at 115200: Reset, 0xFC18 to 3 Mbaud again, Reset; 0xFC27 sleep mode off (BT_WAKE stays asserted); 0xFC01 BD
// address. A Hardware Error event means only a power cycle helps (nxk: Erista's first bring-up after a cold boot
// gets one for seconds), so the first bring-up retries with 1-8 s pauses.
//
// Why the kernel does the firmware (path "b"), from 21H461's /usr/sbin/BlueTool and /usr/sbin/bluetoothd: on an
// iPad, bluetoothd asks BlueTool (XPC "RunBuiltinScript" {script: boot}) to power and patch the chip. BlueTool picks a
// compiled-in boot function and .hcd from a 247-entry table keyed on MobileGestalt ProductHash, the chip it derives
// from HCI Read Local Version's LMP subversion (BCM4355C0, 4350C5, 4357B1, ...; anything else is "BCM") and
// MobileGestalt WifiVendor. There is no BCM4356A3 entry, and its /etc/bluetool override scripts are read only on
// Vendor/Internal release types. So the controller must arrive ready.
//
// UART-D (Linux serial-tegra.c, T210 = tegra30_uart_chip_data: TX FIFO full in LSR bit 8, no TX FIFO reset in FIFO
// mode; hekate bdk/soc/uart.c and clock.c for the clock): a 16550 with 32-byte FIFOs and hardware RTS/CTS
// (MCR CTS_EN | RTS_EN). Clock source PLLP 408 MHz: 3 Mbaud through the UART fractional divider (8.5 -> 48 MHz,
// divisor latch 1), 115200 from undivided PLLP with divisor latch 221 (hekate clock_uart_use_src_div, uart_init;
// nxk notes Erista needed 115200 outside the 16x divider mode). Everything moves by interrupt: an
// IOFilterInterruptEventSource drains the RX FIFO into a ring and refills the TX FIFO from another (THRI at the
// 16-byte trigger) in primary context; its work loop action hands received bytes to the bring-up's HCI parser or to
// the connected client and wakes waiting writers. A full RX ring masks the RX interrupts; the FIFO then fills and
// RTS stops the chip, so nothing is lost. A wait that times out while the UART shows a pending, enabled condition
// for 50 ms more is a lost interrupt and panics with one line.
// The filter never leaves a condition it cannot clear asserted: a line held low (a core that is not driving its TX,
// so breaks), a stuck BI/FIFOE that comes straight back after the FIFO reset, an IIR condition that survives
// kFilterRounds, or a line that re-fires with IIR showing nothing (kIdleStorm; first cleared as serial-tegra clears
// latched interrupts, clearInterruptsLocked, and masked if it comes back) masks RX (maskRxFaultLocked) until the
// next flush (every bring-up step, every connect) or send (kickTx). Before r8 such a line re-fired the moment the
// filter returned, pinned CPU0 and froze the thread there for good, often holding the work-loop gate: stackshots
// stacks-2026-11-04-045010 (r6k) and -055657 (r7a, "BT Stack Stuck") show bluetoothd's connect 30 s on-core in
// ml_set_interrupts_enabled under the flush's runAction; r7b-r7d's first bring-up never ended (no line at all) and
// every connect timed out after kConnectWaitMs.
//
// TX by APB DMA (r15-offload; ../TegraAPBDMA): what bluetoothd sends (an A2DP stream to AirPods is ~45 KB/s; the
// firmware download at every bring-up ~40 KB) took a THR-empty interrupt per 16 bytes and two register accesses per
// byte. The TX ring now lives in DMA-able memory and leaves as serial-tegra's tegra_uart_start_next_tx sends it: from a
// 4-byte-aligned ring offset, whole 16-byte bursts contiguous to the ring's end go by channel 2 (UART-D's request line,
// flow-controlled by the UART, so CTS still holds the chip's pace), one end-of-count interrupt for the lot; the
// unaligned head and the tail below 16 bytes by PIO and THR-empty as before. The ring's tail moves when the channel's
// end-of-count is taken (txDone, primary interrupt context), which also starts what follows and wakes writers through
// the work loop. Lost interrupt: a transfer that the channel shows ended but no interrupt took, after the 50 ms grace,
// panics (checkDelivery). Never
// booted: a channel that does not open, or a transfer that has not moved with the TX FIFO empty and CTS asserted (the
// UART asked and the channel did not serve), turns TX DMA off for the boot with one line; the ring keeps every byte
// the channel did not take, and PIO sends it.
//
// RX by APB DMA (r17-iodma; SwitchBluetoothRxDma.h, ../TegraAPBDMA): at peak (two Joy-Cons' 59-byte HID reports at
// 120 Hz, AirPods' A2DP completions, LE scanning for AirDrop) every byte took two UART register reads and every 16 bytes
// an interrupt. Linux serial-tegra's RX DMA stops the channel at every packet end (RTS off, a 20 us burst wait, residue,
// PIO, restart); the Joy-Con rails' ring (../SwitchJoyCon) takes the 1-3 bytes below a 4-byte burst by PIO, which is
// safe only because a rail's Joy-Con says nothing until asked again: this controller sends whenever it has something,
// and a byte the channel took while PIO read the FIFO would reorder the H4 stream. So here the channel is the FIFO's
// only reader while the UART is in DMA mode (FCR DMA select, RX trigger 1): channel 3 (UART-D's request line, as TX)
// reads RBR 32 bits at a time, one byte a read, one word a byte (tegra_apbdma_start_rx_words), into transfers that
// always start at word 0 of rxBuf. The CPU takes what moved, cache lines invalidated, into the same ring and framing as
// PIO did, at two points only: the line going idle (EORD, 4 characters after the last byte, the PIO path's RX timeout:
// an isolated packet is one interrupt) and a transfer's end of count, which also starts the next one, sized
// (SwitchBluetoothRxDma.h) to end 5 bytes (the longest H4 header) past the end of the packet it starts in, so a packet
// sent back to back with the next, no idle between, is seen 5 characters after its end where PIO's 16-byte trigger took
// up to 16 (host model at the peak load, test/switch_bluetooth_rx_dma_test: 1531 interrupts/s and 0.96% of CPU0
// against 4343 and 4.5%, the worst HID report's last byte taken 30 us after it against 64). Nothing waits on a timer,
// no transfer is stopped while bytes may flow, no PIO read ever races the channel. A ring with no room for what moved
// leaves the rest in rxBuf and the next transfer unstarted: the FIFO fills and RTS holds the chip, as PIO's stall did;
// resumeRx takes it and starts the channel again. Leaving DMA mode (a flush, power off, a fault, a stuck BI/FIFOE that
// PIO's FIFO reset then takes, the checks below) turns DMA select off first and waits 4 us for a read the channel had
// started, so PIO again sees every byte in order. Line errors lose the framing until the next sync, as an errored byte
// did under PIO. Lost interrupt (checkDelivery): a transfer ended with no interrupt taken, or bytes moved with the line
// idle and no EORD taken, 50 ms on: one line, panic. Never booted (one line, RX by PIO for the boot): a channel that
// does not open; a first packet after power-on that is not an HCI event; bytes left in the FIFO across two line-idle
// interrupts with the channel not moving; and, until a line-idle interrupt has once delivered what the channel moved,
// moved bytes no interrupt took.
//
// Userland interface: kernel control "com.apple.uart.bluetooth" (one client), SOCK_STREAM, raw H4 both ways;
// TIOCGETA / TIOCSETA as SYSPROTO_CONTROL socket options carry a struct termios whose speed is applied to the UART
// (flow control stays on). That is what BlueTool's "device -D" opens (FUN_10001e988) and what bluetoothd's POSIX
// HCI driver opens when named (FUN_1000ddaa8); bluetoothd's unnamed default is the Skywalk variant
// "com.apple.uart.sk.bluetooth", so kern_exec.c names this one in bluetoothd's BT_HCI_TRANSPORT. Its
// chip-boot requests go to the BlueTool stand-in (BlueTool/BlueTool.c, shown at /usr/sbin/BlueTool from the Data
// overlay), which reports success: the work is done here. A client that sent anything leaves the chip in an unknown
// state (an original BlueTool would push its own baud rate and firmware), so the next connect brings the chip up
// again.
//
// BD address: the unit's own from the fuses (publishAddress), or Horizon's when deploy staged hekate's "Dump Joy-Con BT"
// (switchroot/joycon_mac.ini on the FAT, read there by tools/deploy/joycon_pairing.py and written to Data as
// kStagedAddressPath: 6 bytes, display order), as switchroot's U-Boot sets the controller to the host address in
// joycon_mac.bin so that Joy-Cons paired in Horizon reconnect without being paired again. bluetoothd must see one
// address for its whole life: it reads local-mac-address at its start (21H461 FindLocalMacAddress, "Got
// local-mac-address", before it connects) and the controller's (Read BD_ADDR) once its stack is up, and every classic
// link key it keeps carries the local address it was stored under. When its stack starts it drops each key stored
// under another one ("We have a link key for the wrong local device", "Not link key, result 150"), and a link key
// request for that device then finds none. Until r14 the staged address replaced the fuses' only at bluetoothd's
// first connect, after it had read local-mac-address: every boot's stack start dropped the Joy-Con and AirPods keys
// stored under the other address (two or three a boot in r7r's logs), and only the keys joyconpaird imported after
// that check were there for the boot. r7r 11:02:51 dropped the right Joy-Con's (imported
// just before) and kept the left's (just after); at 11:07:43-:46 the right one connected four times and dropped the
// link within 330 ms without authenticating, at :49 its link key request found no key, and after it was put back on
// the rail (re-import, 11:07:57) its key was found. So the staged address is published once Data is mounted, before
// launchd (switch_bluetooth_data_mounted, called by SwitchNVRAM's hook in load_init_program): bluetoothd reads it at
// its start, and its first connect writes it to the controller (0xFC01) before the stream is handed over. Every
// connect then hands the controller's address to the rail Joy-Con driver, which pairs rail Joy-Cons to it
// (switch_joycon_bluetooth_address, ../SwitchJoyCon/SwitchJoyCon.h).
#include <IOKit/IOCommandGate.h>
#include <IOKit/IOLib.h>
#include <IOKit/IOLocks.h>
#include <IOKit/IOService.h>
#include <IOKit/IOFilterInterruptEventSource.h>
#include <IOKit/IOTimerEventSource.h>
#include <IOKit/IOWorkLoop.h>
#include <IOKit/IODeviceTreeSupport.h>
#include <libkern/c++/OSData.h>
#include <libkern/c++/OSNumber.h>
#include <libkern/c++/OSString.h>
#include <kern/clock.h>
#include <kern/thread.h>
#include <os/log.h>
#include <pexpert/pexpert.h>
#include <sys/errno.h>
#include <sys/kern_control.h>
#include <sys/kpi_mbuf.h>
#include <sys/fcntl.h>
#include <sys/termios.h>
#include <sys/ttycom.h>
#include <sys/vnode.h>
#include <sys/conf.h>
#include <miscfs/devfs/devfs.h>
#include <string.h>
#include "SwitchBluetooth.h"
#ifndef SWITCH_IPSW_BUILD
#error "SwitchBluetooth requires the selected IPSW build"
#endif
#include "SwitchBluetoothLeFilter.h"
#include "SwitchBluetoothHci.h"
#include "SwitchBluetoothPatch.h"
#include "firmware/payload.h"
#include "../../kits/SwitchDMA/SwitchDcache.h"
#include "../../kits/SwitchDT/SwitchDTProperty.h"
#include "../../kits/SwitchMMIO/SwitchMMIOKernel.h"
#include "../../kits/SwitchRefusal/SwitchRefusal.h"
#include "SwitchBluetoothLinks.h"
#include "SwitchBluetoothRxDma.h"
#include "SwitchCoex.h"
#if (DEVELOPMENT || DEBUG) && defined(SWITCH_BT_PROBE) && SWITCH_BT_PROBE
#include "SwitchBluetoothProbe.h"
#endif
#if DEVELOPMENT || DEBUG
#include <sys/mount.h>
#include "SwitchBluetoothRomDump.h"
#endif
#include "../ArmGIC/SwitchInterrupts.h"
#include "../TegraAPBDMA/TegraAPBDMA.h"
#include "../TegraGPIO/TegraGPIO.h"
#include "../SwitchSuspend/SwitchWake.h"

// The rail Joy-Con driver's strong definition wins when it is linked (../SwitchJoyCon/SwitchJoyCon.h).
extern "C" __attribute__((weak)) void switch_joycon_bluetooth_address(const uint8_t[6])
{}

// SwitchWLAN.cpp: the Wi-Fi infra channel in MHz while associated, else 0 (for AFH, "Coexistence").
extern "C" __attribute__((weak)) uint16_t swlan_awdl_infra_freq(void)
{
    return 0;
}

extern "C" __attribute__((weak)) int swlan_awdl_active(void)
{
    return 0;
}

// SwitchWLAN.cpp: the controller's link count, at every change (the Wi-Fi coexistence mode follows it).
extern "C" __attribute__((weak)) void switch_wlan_bt_links(unsigned)
{}

namespace {
constexpr vm_offset_t kUartPA = 0x70006000, kUartD = 0x300;  // UART-A page; UART-D at +0x300 (hekate uart.c)
constexpr vm_offset_t kCarPA = 0x60006000, kGpioPA = 0x6000D000, kPinmuxPA = 0x70003000, kFusePA = 0x7000F000;
constexpr uint32_t kIntid = 32 + 90;
constexpr uint32_t kPllpHz = 408000000;
constexpr uint32_t kInitBaud = 115200, kFastBaud = 3000000;
constexpr const char *kControlName = "com.apple.uart.bluetooth";
constexpr const char *kStagedAddressPath = "/private/var/Switch/bluetooth/host-address";  // see the header

// Clock and reset controller (hekate bdk/soc/clock.h, clock.c _clock_uart[3]): UARTD is bit 1 of the U registers.
enum : uint32_t {
    RST_DEVICES_U = 0x00c,
    CLK_OUT_ENB_U = 0x018,
    CLK_SOURCE_UARTD = 0x1c0,
    RST_DEV_U_SET = 0x310,
    RST_DEV_U_CLR = 0x314,
    CLK_ENB_U_SET = 0x330,
};

constexpr uint32_t kUartDBit = 1u << 1;

// The fuse block is readable only while clocked (CLK_OUT_ENB_H bit 7) and visible (MISC_CLK_ENB bit 28); an
// unclocked read stalls the bus (hekate clock_enable_fuse; SwitchWLANChip.cpp switch_wlan_mac).
enum : uint32_t {
    CLK_OUT_ENB_H = 0x014,
    MISC_CLK_ENB = 0x048
};

constexpr uint32_t kFuseClock = 1u << 7, kFuseVisible = 1u << 28;
constexpr uint32_t kFuseLotCode0 = 0x800 + 0x208;  // FUSE_OPT_LOT_CODE_0 (FUSE_BASE 0x7000F800 + 0x208)
constexpr uint32_t kUartDivEnable = 1u << 24;      // source bits 31:29 = 0 (PLLP); divider is 7.1 fixed point minus 1

// UART registers (4 bytes apart) and bits: Linux serial_reg.h + serial-tegra.c, hekate bdk/soc/uart.h.
enum : uint32_t {
    THR = 0x00,
    IER = 0x04,
    IIR = 0x08,
    FCR = 0x08,
    LCR = 0x0c,
    MCR = 0x10,
    LSR = 0x14,
    MSR = 0x18,
    SPR = 0x1c,
    IRDA_CSR = 0x20
};

enum : uint32_t {
    IER_RDI = 1u << 0,
    IER_THRI = 1u << 1,
    IER_RLSI = 1u << 2,
    IER_RTOIE = 1u << 4,  // RTOIE: Tegra RX timeout
    IER_EORD = 1u << 5,  // end of receive data: the line idle 4 characters (DMA mode; serial-tegra TEGRA_UART_IER_EORD)
    IER_RX = IER_RDI | IER_RLSI | IER_RTOIE,
    IER_RX_DMA = IER_RLSI | IER_RTOIE | IER_EORD,  // DMA mode: no RDI, the channel takes every byte
    IIR_NO_INT = 1u << 0,
    FCR_ENABLE = 1u << 0,
    FCR_CLEAR_RX = 1u << 1,
    FCR_CLEAR_TX = 1u << 2,
    FCR_DMA = 1u << 3,         // UART_FCR_DMA_SELECT: RX DMA requests (header "RX by APB DMA")
    FCR_RX_TRIG_1 = 0u << 6,   // DMA mode: a request per byte, one APB read each
    FCR_TX_TRIG_16 = 0u << 4,  // Tegra's TX trigger runs backwards: 0 = interrupt at 16 bytes left
    FCR_RX_TRIG_16 = 3u << 6,  // RX data interrupt above 16 bytes; the timeout one takes the rest (RX trigger below)
    LCR_8N1 = 3u,
    LCR_DLAB = 1u << 7,
    MCR_RTS = 1u << 1,
    MCR_CTS_EN = 1u << 5,
    MCR_RTS_EN = 1u << 6,
    LSR_DR = 1u << 0,
    LSR_ERRORS = (1u << 1) | (1u << 2) | (1u << 3) | (1u << 4),  // OE PE FE BI
    LSR_BI = 1u << 4,
    LSR_THRE = 1u << 5,
    LSR_TEMT = 1u << 6,
    LSR_FIFOE = 1u << 7,  // an errored character in the RX FIFO
    LSR_TXFIFO_FULL = 1u << 8,
    MSR_CTS = 1u << 4,
};

enum : uint32_t {
    ID_MODEM = 0,
    ID_TX = 1,
    ID_RX = 2,
    ID_LINE = 3,
    ID_EORD = 4,
    ID_RX_TIMEOUT = 6
};  // (IIR >> 1) & 7

constexpr uint32_t kFifoBytes = 32;
constexpr uint32_t kIrqRxBudget =
    64;  // RX bytes one interrupt moves before masking RX and handing the rest to the work loop
constexpr uint32_t kFilterRounds = 32;  // IIR conditions one interrupt services; more is one it cannot clear
constexpr uint32_t kRxDmaSettleUs = 4;  // leaving DMA mode: a read the channel had started lands (one byte, < 1 us)
constexpr uint32_t kFaultRun = 2;       // break / stuck-error events with no good byte between them that mask RX
// Interrupts in a row that find nothing to do, within kIdleStormNs: the line re-fires straight away with IIR showing
// nothing (one such entry after a real interrupt is the level line's deassert latency; ~1 ms apart is normal too).
constexpr uint32_t kIdleStorm = 64, kIdleStormNs = 1000000;

// GPIO (TegraGPIO.h numbering, gpio = port * 8 + pin) and its per-port registers; the masked copies at +0x80
// (bits 15:8 select, 7:0 value) change one pin without a read-modify-write, so TegraGPIO's pins are never touched.
constexpr unsigned PH3 = 7 * 8 + 3, PH4 = 7 * 8 + 4, PH5 = 7 * 8 + 5, PI4 = 8 * 8 + 4;

enum : uint32_t {
    GPIO_CNF = 0x00,
    GPIO_OE = 0x10,
    GPIO_OUT = 0x20,
    GPIO_IN = 0x30,
    GPIO_MSK = 0x80
};

inline uint32_t portReg(unsigned gpio, uint32_t reg)
{
    return (gpio >> 5) * 0x100 + ((gpio >> 3) & 3) * 4 + reg;
}

// Pinmux, low 7 bits of PINMUX_AUX (function 1:0, pull 3:2, tristate 4, park 5 cleared, input 6), as nxk's
// Pads::setup with the switchroot DT values (fric-pinmux.dtsi lines 750-780 and 1149-1173).
enum : uint32_t {
    PM_PULL_DOWN = 1u << 2,
    PM_TRISTATE = 1u << 4,
    PM_INPUT = 1u << 6,
    PM_LOW = 0x7f
};

struct Pad {
    uint16_t offset;
    uint8_t value;
};

constexpr Pad kPads[] = {
    {0x114, 0},                                      // uart4_tx_pi4: uartd, driven
    {0x118, PM_PULL_DOWN | PM_TRISTATE | PM_INPUT},  // uart4_rx_pi5
    {0x11c, 0},                                      // uart4_rts_pi6
    {0x120, PM_PULL_DOWN | PM_TRISTATE | PM_INPUT},  // uart4_cts_pi7
    {0x1c0, PM_PULL_DOWN | PM_INPUT},                // ap_wake_bt_ph3 (input on: GPIO_IN reads back the level driven)
    {0x1c4, PM_PULL_DOWN | PM_INPUT},                // bt_rst_ph4
    {0x1c8, PM_TRISTATE | PM_INPUT},                 // bt_wake_ap_ph5
};

// HCI (Bluetooth Core spec; Broadcom vendor commands as Linux btbcm.c / hci_bcm.c).
enum : uint16_t {
    OP_RESET = 0x0c03,
    OP_READ_LOCAL_NAME = 0x0c14,
    OP_READ_VERSION = 0x1001,
    OP_BCM_WRITE_BDADDR = 0xfc01,
    OP_BCM_UART_BAUD = 0xfc18,
    OP_BCM_SLEEP_MODE = 0xfc27,
    OP_BCM_MINIDRIVER = 0xfc2e,
    OP_BCM_WRITE_RAM = 0xfc4c,
    OP_BCM_LAUNCH_RAM = 0xfc4e,
};

enum : uint8_t {
    H4_COMMAND = 1,
    H4_ACL = 2,
    H4_SCO = 3,
    H4_EVENT = 4
};

enum : uint8_t {
    EV_COMMAND_COMPLETE = 0x0e,
    EV_COMMAND_STATUS = 0x0f,
    EV_HARDWARE_ERROR = 0x10
};

enum : uint8_t {
    EV_NUM_COMPLETED = 0x13,
    EV_LE_META = 0x3e,
    EV_VENDOR = 0xff,
    LE_ADV_REPORT = 0x02
};

enum : uint8_t {
    EV_FLUSH_OCCURRED = 0x11
};  // {handle}: an ACL packet flushed after its flush timeout

constexpr uint16_t OP_READ_BUFFER_SIZE = 0x1005;  // returns {ACL length, SCO length, ACL packets, SCO packets}

enum : uint8_t {
    LE_CONN_COMPLETE = 0x01,
    LE_ENH_CONN_COMPLETE = 0x0a
};

// LE commands bluetoothd's own (Apple-chip) choices meet on this controller (BLE section in the client-mode comments).
enum : uint16_t {
    OP_SET_EVENT_MASK = 0x0c01,
    OP_SET_EVENT_MASK_2 = 0x0c63,
    OP_WRITE_LE_HOST_SUPPORT = 0x0c6d,
    OP_LE_SET_ADV_PARAMS = 0x2006,
    OP_LE_SET_SCAN_ENABLE = 0x200c,
    OP_BCM_LE_META = 0xfce9,           // Broadcom LE meta VSC: sub-operation first (bluetoothd _BCM_LEMeta*)
    OP_BCM_MULTI_ADV_PARAMS = 0xfd4a,  // bluetoothd _BCM_SetMultipleAdvInstanceParams
    OP_ACCEPT_CONNECTION = 0x0409,     // Accept Connection Request {address, role} (SwitchBluetoothLinks.h)
    OP_LINK_KEY_REPLY = 0x040b,        // Link Key Request Reply {address, key[16]} (SwitchBluetoothLinks.h)
    OP_DISCONNECT = 0x0406,            // Disconnect {handle, reason}: Command Status, then Disconnection Complete
};

// 0xFCE9 sub-operations not passed on (BLE section): enable features, PCF feature selection, PCF service UUID (and
// its V2/V3 forms).
constexpr uint8_t kRefusedLeMeta[] = {0x01, 0x05, 0x07, 0x50, 0x61};
constexpr uint16_t kAdvIntervalMinNonConnectable = 0x00a0;  // 100 ms: Core 4.x, LE Set Advertising Parameters
constexpr uint8_t kHciVersion50 = 9;                        // Core 5.0 dropped that minimum
// Client-mode completion fix (frameRx): the one command that has no completion event, the LE controller OGF, the
// vendor OGF, and the status bluetoothd already copes with for vendor commands this controller lacks.
constexpr uint16_t OP_HOST_NUMBER_OF_COMPLETED_PACKETS = 0x0c35;
constexpr uint16_t kOgfLe = 0x08, kOgfVendor = 0x3f;
constexpr uint8_t kUnknownCommand = 0x01;
constexpr uint32_t kMaxPending = 16;
constexpr uint16_t kBroadcom = 0x000f;

constexpr uint32_t kPowerOffMs = 50, kPowerOffAfterErrorMs = 500, kPowerOnMs = 200;  // nxk POWER_OFF/ON_MS
constexpr uint32_t kMinidriverMs = 50, kLaunchMs = 500;                              // btbcm, nxk LAUNCH_MS
constexpr uint32_t kCommandMs = 500, kRecordMs = 1000, kGraceMs = 50;
constexpr uint32_t kWriteMs = 2000, kInjectMs = 100;
constexpr uint32_t kClientTxBytes = 32768;
constexpr uint32_t kRetrySeconds[] = {1, 2, 4, 8};
// A bring-up attempt takes about a second and, every wait in it being bounded, ~20 s at worst; a connect less. One
// still running after this has stopped for a reason the driver does not know, and says so once (watch()).
constexpr uint32_t kStuckMs = 60000;
constexpr uint32_t kRingBytes = 16384;
constexpr uint32_t kStatsMs = 10000;  // the stats line: at most this often, and only after traffic (logStats)
#if DEVELOPMENT || DEBUG
constexpr uint32_t kStatsRoutineWindows = 6;  // routine LE scanning only: one line per 6 windows (a minute)
#endif
constexpr uint32_t kTraceEntries = 80, kTraceParams = 24, kTraceReturn = 12;
#if DEVELOPMENT || DEBUG
constexpr uint32_t kLinkTraceLines = 600;  // link trace lines a boot (os_log; "Links" section)
#endif
// Traced once a boot with their completions besides the LE and vendor commands: Read Local Supported Features, Read
// Buffer Size (the ACL and SCO buffers every link shares), Read BD_ADDR (the address bluetoothd takes from the
// controller), controller-to-host flow control and Host Buffer Size, Write Simple Pairing Mode, Write Secure
// Connections Host Support, Write Class Of Device, Write Page Timeout, Write Connection Accept Timeout, Write Page
// Scan Type, Write Inquiry Scan Type.
#if DEVELOPMENT || DEBUG
constexpr uint16_t kTracedSetup[] = {0x1003, 0x1005, 0x1009, 0x0c31, 0x0c33, 0x0c56,
                                     0x0c7a, 0x0c24, 0x0c18, 0x0c16, 0x0c47, 0x0c43};
#endif

inline uint16_t le16(const uint8_t *p)
{
    return static_cast<uint16_t>(p[0] | static_cast<unsigned>(p[1]) << 8);
}

inline unsigned flag(uint32_t value, uint32_t mask)
{
    return (value & mask) ? 1 : 0;
}

// Header bytes after an outgoing packet's H4 type: a command's 3, ACL's 4, SCO's 3; 0 for anything else.
inline uint8_t txHeaderBytes(uint8_t type)
{
    switch (type) {
    case H4_COMMAND:
    case H4_SCO:
        return 3;
    case H4_ACL:
        return 4;
    default:
        return 0;
    }
}

// Header bytes after an incoming packet's H4 type: an event's 2, ACL's 4, SCO's 3; 0 for anything else.
inline uint8_t rxHeaderBytes(uint8_t type)
{
    switch (type) {
    case H4_EVENT:
        return 2;
    case H4_ACL:
        return 4;
    case H4_SCO:
        return 3;
    default:
        return 0;
    }
}

// A .hcd is HCI commands back to back (opcode, length, parameters): Write_RAM records, Launch_RAM last.
bool validPatch(const uint8_t *p, uint32_t size)
{
    uint32_t at = 0;
    uint32_t records = 0;
    uint16_t op = 0;
    while (at + 3 <= size) {
        op = le16(p + at);
        if (op != OP_BCM_WRITE_RAM && op != OP_BCM_LAUNCH_RAM)
            return false;
        at += 3u + p[at + 2];
        ++records;
    }
    return (records != 0u) && at == size && op == OP_BCM_LAUNCH_RAM;
}

// Single producer, single consumer; indices run free and are masked on use.
struct Ring {
    uint8_t *data;
    uint32_t head, tail;

    uint32_t used() const
    {
        return __atomic_load_n(&head, __ATOMIC_ACQUIRE) - __atomic_load_n(&tail, __ATOMIC_ACQUIRE);
    }

    uint32_t space() const
    {
        return kRingBytes - used();
    }
};

// H4 framing of what the controller sends while the kernel itself talks to it.
struct H4Parser {
    uint8_t state;  // 0 packet type, 1 header, 2 payload
    uint8_t type, need, have;
    uint8_t header[4];
    uint16_t length, got;
    uint8_t payload[255];
};

enum State {
    kStarting,
    kBusy,
    kReady,
    kFailed
};

enum Mode {
    kIdle,
    kKernel,
    kClient
};  // who receives the controller's bytes
}

// NOLINTNEXTLINE(misc-use-internal-linkage): OSDefineMetaClassAndStructors needs the class's external linkage (its kalloc type view)
class SwitchBluetooth : public IOService {
    // NOLINTNEXTLINE(misc-explicit-constructor): IOKit's structors macro declares the metaclass constructor
    OSDeclareDefaultStructors(SwitchBluetooth)

        volatile uint8_t *uart = nullptr,
                         *car = nullptr, *gpio = nullptr, *pinmux = nullptr;
    IOWorkLoop *loop = nullptr;
    IOCommandGate *gate = nullptr;
    IOFilterInterruptEventSource *irq = nullptr;
    IOTimerEventSource *bringUpTimer = nullptr;
    IOTimerEventSource *injectTimer = nullptr;
    IOTimerEventSource *coexTimer = nullptr;
    IOTimerEventSource *lpmTimer = nullptr;
    IOTimerEventSource *stuckTimer = nullptr;
    IOSimpleLock *hwLock = nullptr;  // primary ISR (filter / APB DMA) <-> work loop UART registers & rings
    Ring rx = {}, tx = {};
    uint32_t ier = 0, baud = 0;
    bool chipOn = false;              // BT_REG_ON high; RX interrupts are only on while it is (hwLock)
    bool rxStalled = false;           // RX interrupts masked: ring full or an interrupt's budget spent (hwLock)
    bool rxFault = false;             // RX masked until the next flush or send: see maskRxFaultLocked (hwLock)
    bool rxFifoResetPending = false;  // PIO stuck BI/FIFOE: reset deferred from primary ISR to work loop (hwLock)
    uint32_t rxFaultRun = 0;          // break / stuck-error events since the last good byte (hwLock)
    volatile bool txWanted = false;   // work loop waits for ring space or an empty ring
    volatile bool actionDue = false;  // the filter asked for the action; the line stays masked until it has run
    bool coexDirty = false;           // atomic: cross-driver wake from SwitchWLAN into action()
    uint32_t pendingBaud = 0;         // client TIOCSETA baud switch waiting for TX drain (work loop)
    bool pendingBaudSettle = false;   // host baud changed, waiting for 2-char settle before re-enabling IER
    uint32_t irqs = 0, rxBytes = 0, txBytes = 0, lineErrors = 0, dropped = 0, resyncs = 0, hardwareErrors = 0;
    uint32_t idleIrqs = 0, rxResets = 0;  // interrupts that moved no byte; RX FIFO resets for a stuck BI/FIFOE
    // TX by DMA (header "TX by APB DMA"), hwLock: the channel and the ring's DMA-able memory (null channel: PIO only),
    // the bytes the transfer in flight takes from the tail (0: none), transfers done, a reason it went off (logged by
    // checkDelivery's caller thread once).
    tegra_apbdma_channel *txDma = nullptr;
    tegra_apbdma_buffer txBuf = {};
    uint32_t txDmaBytes = 0, txDmaRuns = 0;
    bool txDmaOff = false;
    static void txDone(void *context);
    void txDmaFailedLocked(uint32_t moved);
    // RX by DMA (header "RX by APB DMA"), hwLock: the channel and its buffer of words (null channel: PIO only); DMA
    // mode on; a transfer running from word 0 (rxDmaLength words, rxDmaTaken of them taken); off for the boot; a
    // line-idle interrupt has delivered what moved (until then a lost one is a failed check, not a panic); the first
    // packet after power-on was looked at; bytes seen in the FIFO at the last line-idle interrupt with the channel at
    // rxDmaIdleMoved. Counts: transfers, ends of count taken, line-idle takes, bytes. rxDmaFailed: why it went off (the
    // action logs it).
    tegra_apbdma_channel *rxDma = nullptr;
    tegra_apbdma_buffer rxBuf = {};
    bool rxDmaOn = false, rxDmaArmed = false, rxDmaOff = false, rxDmaProven = false, rxDmaChecked = false;
    bool rxDmaIdleFull = false;
    uint32_t rxDmaLength = 0, rxDmaTaken = 0, rxDmaIdleMoved = 0;
    uint32_t rxDmaTransfers = 0, rxDmaEnds = 0, rxDmaIdleTakes = 0, rxDmaBytes = 0;
    const char *rxDmaFailed = nullptr;
    char rxDmaWhy[96] = {};
    uint64_t isrTicks = 0;  // time in the UART filter and the channels' handlers (the stats line's interrupt time)
    static void rxDone(void *context);
    bool takeRxDmaLocked(uint32_t movedBytes, bool ended);
    bool endRxDmaLocked();
    bool rxDmaIdleLocked(bool idle, bool lineError);
    void armRxDmaLocked();
    void enterRxDmaLocked();
    void leaveRxDmaLocked(bool keep);
    void rxDmaFailedLocked(const char *why);
    uint32_t rxFaults = 0;  // times RX was masked for a fault
    uint32_t idleRun = 0;   // idle interrupts in a row (hwLock), the first at idleSince
    uint64_t idleSince = 0, idleStormAbs = 0;
    bool stormCleared = false;       // a storm got clearInterruptsLocked; the next one masks (hwLock)
    const char *lastFault = "none";  // what the last RX fault was, for describe() and a failed bring-up
    // One work loop wakeup per controller packet in client mode (filter): the H4 framing of the bytes the filter puts
    // in the ring, kept in step with frameRx's by syncFramerLocked (hwLock). Lost (a line error or dropped bytes):
    // every interrupt wakes the work loop until the next sync. RX DMA sizes its transfers from it too.
    switch_bt_h4_frame rxFrame = {};
    bool rxPacketDone = false;  // a packet ended in the ring since the last wakeup
    bool framePackets = false;  // client mode: wake the work loop at packet ends only
    void frameByteLocked(uint8_t byte);
    void syncFramerLocked();

    // Kernel HCI (bring-up / sleep), work loop only.
    H4Parser h4 = {};
    uint16_t cmdOpcode = 0;
    bool cmdWaiting = false;

    // Userland side and framing, work loop only.
    kern_ctl_ref control = nullptr;
    State state = kStarting;
    Mode mode = kIdle;
    uint32_t client = 0;
    bool clientUsed = false, chipDirty = false, clientBlocked = false;
    struct termios tio = {};

    // Client-mode HCI bookkeeping (frameRx / noteClientTx), work loop only.
    uint16_t sentCmds[kMaxPending] = {};
    uint32_t sentCount = 0;

    struct {
        uint8_t state, type, have, need;
        uint8_t header[4];
        uint32_t left;
    } txFrame = {};

    uint32_t rxPacketLeft = 0;  // bytes of the controller's packet being passed on still to go
    bool framingLost = false;   // either stream stopped parsing as H4: everything goes through untouched
    bool rxDrop = false;        // the packet being taken is a completion the client did not ask for: not passed on
    bool sentOverflow = false;  // a command left `sentCmds` unanswered: unknown completions pass as they come
    uint32_t completionFixes = 0, strayDrops = 0;
    uint16_t strayOps[8] = {};  // opcodes of the stray completions logged this boot
    uint32_t strayOpCount = 0;
    void resetClientFraming();
    size_t noteClientTx(const uint8_t *bytes, size_t length);
    void noteCommand(uint16_t opcode);
    bool frameRx(uint32_t avail);
    bool takePending(uint16_t opcode);
    uint16_t takeVendor();

    // BLE (client-mode comments): whole commands looked at before they go out, the answers given here, the trace and
    // the stats line.
    uint8_t hciVersion = 0;      // Read Local Version's HCI version at the last bring-up (0 unknown)
    uint8_t lastCredits = 1;     // the controller's Num_HCI_Command_Packets in its last completion (work loop)
    uint8_t answers[4][8] = {};  // Command Complete events made here, not yet passed on (work loop)
    uint32_t answerHead = 0, answerTail = 0;
    switch_le_filter leFilter = {};
    bool leApcf = false, leScanning = false, leCapsLogged = false;
    bool fwOffloadActive = false, fwOffloadLogged = false;
    bool answer(uint16_t opcode, uint8_t status, int sub);
    uint8_t *clientTxData = nullptr;
    switch_bt_tx_queue clientTx = {};
    switch_bt_hci_seq hciSeq = {};
    uint32_t injectTimerSeq = 0;
    bool txPaused = false;
    void signalDeliver();
    void pumpTx();
    void finishInjectResult(const switch_bt_hci_done &done);
    void onInjectComplete(uint8_t status, const uint8_t *ret, uint8_t retLength);
    static void injectTimerFired(OSObject *owner, IOTimerEventSource *sender);
#if (DEVELOPMENT || DEBUG) && defined(SWITCH_BT_PROBE) && SWITCH_BT_PROBE
    switch_bt_probe hciProbe = {};
#endif

    struct Traced {
        uint16_t opcode;
        uint8_t sub;     // 0xFCE9's sub-operation, else 0
        uint8_t state;   // 1 sent, waiting for its completion; 2 logged
        uint8_t length;  // parameter bytes the command had
        uint8_t params[kTraceParams];
    } traced[kTraceEntries] = {};

    uint32_t tracedCount = 0;  // cmdLock

    struct Stats {
        uint32_t actions;                                // runs of the interrupt action (work loop wakeups)
        uint32_t events, acl, sco;                       // controller packets passed to the client
        uint32_t cc, cs, nocp, le, vendor, otherEvents;  // events by code
        uint32_t leAdv, leAdvReports, leConn, leOther;   // LE meta events by sub-event
        uint32_t commands, leCommands, vendorCommands;   // client commands
        uint32_t answered, advFixed, scanOn, scanOff;    // answered here, intervals raised, LE scan enables
        uint32_t central;                                // gamepads accepted as central (acceptAsCentral)
    } st = {}, stLogged = {};

    struct Failed {
        uint16_t opcode;
        uint8_t status;
        uint32_t count;
    } failed[8] = {}, failedLogged[8] = {};  // completions with a non-zero status, by opcode (work loop)

    uint32_t irqsLogged = 0, rxBytesLogged = 0, txBytesLogged = 0;
    uint32_t rxDmaBytesLogged = 0, rxDmaTransfersLogged = 0, rxDmaEndsLogged = 0, rxDmaIdleTakesLogged = 0;
    uint32_t txDmaRunsLogged = 0;
    uint64_t isrTicksLogged = 0;
    uint64_t statsAt = 0;      // mach_absolute_time of the last stats line
    uint64_t statsWindow = 0;  // kStatsMs in absolute time units
    errno_t clientCommand(uint8_t *packet, size_t size);
    bool answerHere(uint16_t opcode, const uint8_t *params, uint8_t length);
    bool fixAdvertising(uint16_t opcode, uint8_t *params, uint8_t length);
    void traceCommand(uint16_t opcode, const uint8_t *params, uint8_t length, bool answered);
    void traceCompletion(uint16_t opcode, bool status, uint8_t result, const uint8_t *ret, uint32_t retLength);
    void countCompletion(uint16_t opcode, uint8_t result);
    bool passAnswers();
    bool clientRoom(size_t need);
    void logStats(bool force);

    // Links ("Links" section, SwitchBluetoothLinks.h): ACL packets per connection handle (cmdLock) and the link trace.
    switch_bt_links links = {};
    uint8_t roleAddr[6] = {};  // the last Role Change's address and role, for a link whose Connection Complete follows
    uint8_t role = SWITCH_BT_ROLE_UNKNOWN;
    uint32_t linkLines = 0;            // link trace lines logged this boot (atomic)
    switch_bt_requests requests = {};  // incoming Connection Requests until their Accept (cmdLock)
    bool centralLogged = false;
    bool acceptAsCentral(uint8_t *params, uint8_t length);

    // Coexistence ("Coexistence" section, SwitchCoex.h): the scans and the ACL priority bluetoothd has set (cmdLock),
    // one line per change, and a snapshot for SwitchWLAN's stats line.
    switch_coex_bt coex = {0, 0, 0, 0, 0, 0, 0, 0, 0, 0, SWITCH_COEX_NO_HANDLE, 0};
    void coexCommand(uint16_t opcode, const uint8_t *params, uint8_t length);
    // AFH from the Wi-Fi channel: a command of ours put into the client's stream between its commands (cmdLock: the
    // opcode outstanding, its status and return parameters), the Wi-Fi channel the controller's classification is
    // for (0: every channel usable, as after a reset), when to read the links' maps back, and whether it refused.
    uint16_t injectOp = 0;
    bool sleepInject = false;
    static constexpr uint8_t kInjectMax = sizeof(switch_le_command::params);
    // Air-time evidence for the stats lines: Flush Occurred events (packets the controller dropped after the flush
    // timeout, A2DP's 60 or 200 ms) and the controller's ACL buffers (Read Buffer Size), against which a link's most
    // held packets in a window is read.
    uint32_t coexFlushes = 0, coexFlushesSeen = 0;
    uint16_t aclBuffers = 0;
    uint16_t afhMhz = 0;                      // the Wi-Fi channel the checks below are for (0: none on 2.4 GHz)
    uint64_t afhCheckAt = 0;                  // when to read the links' AFH maps (0: not due)
    unsigned afhLinks = 0;                    // ACL links at the last check
    bool afhSet = false, afhRefused = false;  // our classification is in the controller; it refused one
    uint8_t rawLeScan[7] = {}, appliedLeScan[7] = {};
    uint8_t rawLeScanLen = 0, leScanFilterDup = 0;
    bool haveRawLeScan = false, haveAppliedLeScan = false;
    void scheduleCoex(uint64_t deadline = 0);
    void coexSync();
    static void coexTimerFired(OSObject *owner, IOTimerEventSource *sender);

    // System sleep (SwitchBluetooth.h), event-driven on the work loop; SwitchSuspend waits once on gate->commandSleep.
    bool asleep = false, slept = false;
    bool sleepDone = true, sleepHostWake = false, sleepBoundary = false, sleepDrained = true;
    uint8_t sleepPhase = 0;
    uint16_t sleepHandles[SWITCH_BT_BUTTON_LINKS] = {};
    unsigned sleepHandleCount = 0, sleepHandleIdx = 0, sleepAsked = 0, sleepLinksDropped = 0;
    uint32_t sleepDiscBefore = 0;
    uint32_t disconnects = 0;
    IOInterruptEventSource *hostWakeIrq = nullptr;
    uint32_t btwakeCount = 0;
    uint64_t lpmLastActivityAbs = 0;
    bool lpmEnabled = false, btWakeAsserted = true, lpmTimerArmed = false;
    void startSleepOnLoop();
    void advanceSleepOnLoop();
    void finishSleepOnLoop();
    void onSleepCmdDone(int error);
    void wakeOnLoop();
    void setBtWake(bool assertWake);
    void scheduleBtWakeRelease();
    static void lpmTimerFired(OSObject *owner, IOTimerEventSource *sender);
    static void hostWakeAction(OSObject *owner, IOInterruptEventSource *sender, int count);

public:
    bool sleep();
    void wake();
    void btwakeChange(int delta);

private:
public:
    bool coexSnapshot(switch_coex_bt *out, char *linksText, size_t size);
    void awdlActiveChanged();

private:
    // Scratch for the work loop's link event and stats line, off the caller stack.
    uint8_t linkParams[255] = {};
    char linkText[200] = {};
    switch_bt_links statsLinks = {};
    char statsHeld[520] = {};
    char statsLine[1024] = {};
    void linkEvent(uint8_t code, uint32_t length);
    void linkCommand(uint16_t opcode, const uint8_t *params, uint8_t length);
    void linkCompletion(uint16_t opcode, bool status, uint8_t result);
    void linkLog(const char *direction, const char *line, const switch_bt_link *last = nullptr);

    const OSData *patch = nullptr;
    uint8_t address[6] = {};
    bool haveAddress = false;
    const char *addressFrom = "ADT";
    uint8_t chipAddress[6] = {};  // what the controller was last given (Write BD_ADDR), valid with chipAddressSet
    bool chipAddressSet = false;
    bool stagedChecked = false;
    bool adoptStagedAddress();
    void publishAddressProperties();

    enum BuPhase : uint8_t {
        kBuIdle = 0,
        kBuPowerOffWait,
        kBuPowerOnWait,
        kBuBaudSettle,
        kBuResetCmd,
        kBuReadVerRom,
        kBuFastCmd,
        kBuFastSettle,
        kBuFastVerify,
        kBuMinidriverCmd,
        kBuMinidriverWait,
        kBuPatchRecord,
        kBuLaunchWait,
        kBuPostWakeHighWait,
        kBuPostResetCmd,
        kBuReadVerPost,
        kBuReadName,
        kBuProbeFw,
        kBuVendorCaps,
        kBuRomDump,
        kBuSleepMode,
        kBuWriteBdAddr,
        kBuReaddressCmd,
        kBuRetryWait,
        kBuCheckDeliveryGrace,
    };

    BuPhase buPhase = kBuIdle;
    BuPhase buAfterBaud = kBuIdle;
    BuPhase buFastReturn = kBuIdle;
    BuPhase buGraceReturn = kBuIdle;
    bool buInitialBoot = false;
    bool buFastOk = false;
    bool buPostFast = false;
    bool buWakeHighActive = false;
    uint8_t buResetStage = 0;
    uint8_t buTriesLeft = 0;
    uint8_t buHciVersion = 0;
    unsigned buAttempt = 0;
    uint32_t buOffMs = kPowerOffMs;
    uint32_t buOldBaud = 0;
    uint32_t buFaultsBefore = 0;
    uint16_t buRomSubversion = 0, buManufacturer = 0, buSubversion = 0;
    uint16_t buLastOp = 0;
    uint32_t buRecords = 0;
    char buLocalName[256] = {};
    char buWhy[128] = {};
    char buLastWhy[128] = {};
    switch_bt_hcd_iter buHcdIter = {};

    // Non-blocking delivery grace check snapshot (work loop only).
    const char *graceWhat = nullptr;
    uint32_t graceTxInFlight = 0;
    bool graceTxCheck = false;
    bool graceRxCheck = false;
    uint32_t graceRxSeen = 0, graceRxMoved = 0;
    bool graceUartCheck = false;
    uint32_t graceUartSeen = 0;

    void startBringUp(bool onlyReaddress, bool initialBoot);
    void beginPowerCycle();
    void startFastSwitch(BuPhase returnPhase);
    void finishFastSwitch(bool ok);
    void startResetStep();
    void startPostResetStep();
    void beginPatchDownload();
    void sendNextPatchRecord();
    void advanceAfterProbe();
    void finishBringUpSuccess();
    void failBringUp(const char *reason);
    void sendKernelCmd(uint16_t opcode, const uint8_t *params, uint8_t length, uint32_t timeoutMs, BuPhase waitPhase);
    void onBringUpCmdDone(int error, const uint8_t *data, uint8_t length);
    void onBringUpTimer();
    static void bringUpTimerFired(OSObject *owner, IOTimerEventSource *sender);
    bool startDeliveryGrace(const char *what, BuPhase returnPhase);
    void finishDeliveryGrace();

public:
    void kickReaddress();

private:
    const char *stuckWhat = nullptr;
    static void stuckTimerFired(OSObject *owner, IOTimerEventSource *sender);
    void watch(const char *what);
    void unwatch();

    template <typename F> void onLoop(F &&fn)
    {
        gate->runAction(
            [](OSObject *, void *arg, void *, void *, void *) -> IOReturn {
                (*static_cast<F *>(arg))();
                return kIOReturnSuccess;
            },
            &fn);
    }

    // Registers and pins.
    void setPin(unsigned pin, uint32_t reg, bool on)
    {
        switch_mmio_write32(gpio, portReg(pin, reg) + GPIO_MSK, (1u << (pin & 7)) << 8 | (on ? 1u << (pin & 7) : 0));
    }

    bool pin(unsigned p, uint32_t reg) const
    {
        return (switch_mmio_read32(gpio, portReg(p, reg)) & (1u << (p & 7))) != 0u;
    }

    void setupPins();

    // BT_REG_ON. RX interrupts follow the core's power: an unpowered core leaves RX on its pull-down, a break that keeps
    // the line-status interrupt asserted on CPU0 (r6k: bluetoothd's re-bring-up spun 30 s in the flush after power-on).
    // The flush after power-on turns them back on.
    void power(bool on)
    {
        const IOInterruptState s = IOSimpleLockLockDisableInterrupt(hwLock);
        chipOn = on;
        if (!on) {
            leaveRxDmaLocked(false);  // what an unpowered core sends is noise; the flush after power-on starts it again
            ier &= ~IER_RX;
            rxStalled = false;
            rxFifoResetPending = false;
            switch_mmio_write32(uart, IER, ier);
        }
        IOSimpleLockUnlockEnableInterrupt(hwLock, s);
        setPin(PH4, GPIO_OUT, on);
    }

    void resetRxFifo();
    void maskRxFaultLocked(const char *what);
    bool rxFaultEventLocked(const char *what);
    void clearInterruptsLocked();
    void setupUart(bool rts = true);
    void setBaudLocked(uint32_t rate);
    void beginHostBaud(uint32_t rate);
    void finishHostBaud();
    void describe(char *buffer, size_t size);

    // Interrupt path.
    static bool filter(OSObject *owner, IOFilterInterruptEventSource *sender);
    static void action(OSObject *owner, IOInterruptEventSource *sender, int count);
    bool drainRx(uint32_t &budget, bool stallWhenSpent);
    bool resumeRx();
    bool fillTx();
    void kickTx();
    void deliver();

    // Kernel HCI parser (work loop).
    void parse(const uint8_t *bytes, uint32_t length);
    void event(uint8_t code, const uint8_t *params, uint8_t length);
#if DEVELOPMENT || DEBUG
    struct RomDumpSlot {
        uint8_t *data;
        uint32_t capacity;
        uint32_t length;
        int readError;
        int probeError;
    };

    bool romDumped = false;
    bool romDumpReady = false;
    RomDumpSlot romDump[SWITCH_BT_ROM_DUMP_REGIONS] = {};
    RomDumpSlot buRomSlots[SWITCH_BT_ROM_DUMP_REGIONS] = {};
    size_t buRomRegion = 0;
    uint32_t buRomOffset = 0;
    uint8_t buRomChunkLen = 0;
    bool buRomTailPhase = false;
    bool buRomAnyProbeStop = false;
    bool buRomVerifyCmd = false;
    bool startRomDumpIfRequested();
    void sendNextRomDumpCmd();
    void onRomDumpCmdDone(int error, const uint8_t *data, uint8_t length);
    void finishRomDump(bool stalled);
#endif

    // Work loop mode/flush helpers.
    void flushRx();
    void setMode(Mode m);

    // Kernel control.
    static errno_t ctlConnect(kern_ctl_ref ref, struct sockaddr_ctl *sac, void **unitinfo);
    static errno_t ctlDisconnect(kern_ctl_ref ref, u_int32_t unit, void *unitinfo);
    static errno_t ctlSend(kern_ctl_ref ref, u_int32_t unit, void *unitinfo, mbuf_t m, int flags);
    errno_t clientSend(u_int32_t unit, mbuf_t m);
    static errno_t ctlSetopt(kern_ctl_ref ref, u_int32_t unit, void *unitinfo, int opt, void *data, size_t len);
    static errno_t ctlGetopt(kern_ctl_ref ref, u_int32_t unit, void *unitinfo, int opt, void *data, size_t *len);
    static void ctlRcvd(kern_ctl_ref ref, u_int32_t unit, void *unitinfo, int flags);

public:
    bool start(IOService *provider) override;
    void run();
#if DEVELOPMENT || DEBUG
    void flushRomDump();
#endif
};

OSDefineMetaClassAndStructors(SwitchBluetooth, IOService)

    namespace
{
    SwitchBluetooth *gDriver;
    bool gAddressFromFuses;
#if DEVELOPMENT || DEBUG
    bool gRomDataMounted;

    bool romDumpEnabled()
    {
        uint32_t dumpArg = 0;
        return (PE_parse_boot_argn("switch-bt-dump-rom", &dumpArg, sizeof(dumpArg)) != 0) && (dumpArg != 0u);
    }

    int writeRomDumpFile(const char *filename, const uint8_t *bytes, uint32_t length, char *writtenPath,
                         size_t writtenPathSize)
    {
        static const char *const kDirs[] = {
            "/private/var/Switch/bluetooth",
            "/private/var/Switch",
        };
        vfs_context_t ctx = vfs_context_kernel();
        vnode_t vp = NULLVP;
        int error = ENOENT;
        writtenPath[0] = '\0';
        for (const char *dir : kDirs) {
            snprintf(writtenPath, writtenPathSize, "%s/%s", dir, filename);
            error = vnode_open(writtenPath, O_CREAT | FWRITE | O_NOFOLLOW, 0644, 0, &vp, ctx);
            if (!error)
                break;
            if (error != ENOENT)
                return error;
        }
        if (error)
            return error;
        uint32_t done = 0;
        while (!error && done < length) {
            const uint32_t chunk = length - done;
            int resid = 0;
            error = vn_rdwr(UIO_WRITE, vp, reinterpret_cast<caddr_t>(reinterpret_cast<uintptr_t>(bytes + done)),
                            static_cast<int>(chunk), static_cast<off_t>(done), UIO_SYSSPACE, IO_NOAUTH | IO_UNIT,
                            vfs_context_ucred(ctx), &resid, vfs_context_proc(ctx));
            if (!error && resid == static_cast<int>(chunk))
                error = EIO;
            if (!error)
                done += chunk - static_cast<uint32_t>(resid);
        }
        if (!error) {
            struct vnode_attr va;
            VATTR_INIT(&va);
            VATTR_SET(&va, va_data_size, static_cast<uint64_t>(length));
            error = vnode_setattr(vp, &va, ctx);
        }
        if (!error)
            error = VNOP_FSYNC(vp, MNT_WAIT, ctx);
        const int closeError = vnode_close(vp, FWRITE, ctx);
        return error ? error : closeError;
    }
#endif

    // The staged address (see the header, "BD address"), looked for once Data is mounted, before launchd
    // (switch_bluetooth_data_mounted): kStagedNone until then and when there is none, kStagedFound with it in gStaged.
    enum {
        kStagedUnread,
        kStagedNone,
        kStagedFound
    };

    int gStagedState = kStagedUnread;  // atomic; gStaged is written before kStagedFound is stored (release)
    uint8_t gStaged[6];

    // Leaf lock guarding gRailKeys between SwitchJoyConRail workloops and SwitchBluetooth's workloop.
    IOSimpleLock *gRailKeyLock = nullptr;
    switch_bt_rail_keys gRailKeys = {};

    bool patchRailLinkKey(uint8_t *params, uint8_t length)
    {
        IOSimpleLock *lock = __atomic_load_n(&gRailKeyLock, __ATOMIC_ACQUIRE);
        if (!lock)
            return false;
        IOSimpleLockLock(lock);
        const bool patched = switch_bt_rail_key_patch(&gRailKeys, params, length);
        IOSimpleLockUnlock(lock);
        return patched;
    }

    void clearRailLinkKey(const uint8_t addr[6])
    {
        IOSimpleLock *lock = __atomic_load_n(&gRailKeyLock, __ATOMIC_ACQUIRE);
        if (!lock)
            return;
        IOSimpleLockLock(lock);
        switch_bt_rail_key_clear(&gRailKeys, addr);
        IOSimpleLockUnlock(lock);
    }

    // kStagedAddressPath, read with the kernel's context: true with a unicast address in `out`. A missing file is the
    // normal case (no dump staged); anything else is one line and no staged address.
    bool readStagedAddress(uint8_t out[6])
    {
        vfs_context_t ctx = vfs_context_kernel();
        vnode_t vp = NULLVP;
        const int opened = vnode_open(kStagedAddressPath, FREAD | O_NOFOLLOW, 0, 0, &vp, ctx);
        if (opened) {
            if (opened != ENOENT)
                IOLog("SwitchBluetooth: %s not opened (%d)\n", kStagedAddressPath, opened);
            return false;
        }
        uint8_t staged[7] = {};
        int resid = 0;
        const int error = vn_rdwr(UIO_READ, vp, reinterpret_cast<caddr_t>(staged), sizeof(staged), 0, UIO_SYSSPACE,
                                  IO_NOAUTH, vfs_context_ucred(ctx), &resid, vfs_context_proc(ctx));
        vnode_close(vp, FREAD, ctx);
        static const uint8_t zero[6] = {};
        static const uint8_t ones[6] = {0xff, 0xff, 0xff, 0xff, 0xff, 0xff};
        // Exactly 6 bytes (one more asked for, so a longer file shows), a unicast address.
        if (error || resid != 1 || !memcmp(staged, zero, 6) || !memcmp(staged, ones, 6) || (staged[0] & 1)) {
            IOLog("SwitchBluetooth: %s is not a BD address (error %d, %d bytes); ignored\n", kStagedAddressPath, error,
                  static_cast<int>(sizeof(staged)) - resid);
            return false;
        }
        memcpy(out, staged, 6);
        return true;
    }

    // Where bluetoothd (/arm-io/bluetooth local-mac-address) and MobileGestalt (/chosen mac-address-bluetooth0) read
    // the address.
    void publishAddressBytes(const uint8_t bytes[6])
    {
        OSData *value = OSData::withBytes(bytes, 6);
        IORegistryEntry *node = IORegistryEntry::fromPath("/arm-io/bluetooth", gIODTPlane);
        IORegistryEntry *chosen = IORegistryEntry::fromPath("/chosen", gIODTPlane);
        if (value && node)
            node->setProperty("local-mac-address", value);
        if (value && chosen)
            chosen->setProperty("mac-address-bluetooth0", value);
        OSSafeReleaseNULL(chosen);
        OSSafeReleaseNULL(node);
        OSSafeReleaseNULL(value);
    }

    // The rails pair seated Joy-Cons to the address bluetoothd reads at its start, before backboardd and
    // gamecontrollerd open their HID devices: pairing replaces a running Joy-Con's device, and done at bluetoothd's
    // first connect it took away both devices gamecontrollerd had just prepared. That connect then finds the same
    // address and pairs nothing.
    void announceAddressToRails()
    {
        const IORegistryEntry *node = IORegistryEntry::fromPath("/arm-io/bluetooth", gIODTPlane);
        uint8_t unit[6];
        if (switch_dt_value(node, "local-mac-address", &unit))
            switch_joycon_bluetooth_address(unit);
        OSSafeReleaseNULL(node);
    }

    // The unit's own BD address, as U-Boot derives device_bt_mac (switchroot board/nintendo/switch/nintendo-switch.c
    // generate_and_set_serial): Nintendo's OUI 98:B6:E9, bits 23:16 and 15:8 of FUSE_OPT_LOT_CODE_0, its low byte + 1
    // (+2 is Wi-Fi's). It replaces the packager's shared fallback where bluetoothd (/arm-io/bluetooth
    // local-mac-address) and MobileGestalt (/chosen mac-address-bluetooth0) read it. Runs in switch_bluetooth_start,
    // ahead of launchd and of anything that can sleep, and so (the board thread's first step, seconds before the Data
    // mount) ahead of a staged address, which it never replaces. Left alone when the fuses cannot be read safely or
    // are blank.
    void publishAddress()
    {
        if (__atomic_load_n(&gStagedState, __ATOMIC_ACQUIRE) == kStagedFound)
            return;
        volatile uint8_t *car = switch_mmio_map(kCarPA, 0x1000);
        if (!car || !(switch_mmio_read32(car, CLK_OUT_ENB_H) & kFuseClock) ||
            !(switch_mmio_read32(car, MISC_CLK_ENB) & kFuseVisible))
            return;
        volatile uint8_t *fuse = switch_mmio_map(kFusePA, 0x1000);
        const uint32_t lot0 = fuse ? switch_mmio_read32(fuse, kFuseLotCode0) : 0;
        if (!lot0)
            return;
        const uint8_t unit[6] = {0x98,
                                 0xb6,
                                 0xe9,
                                 static_cast<uint8_t>(lot0 >> 16),
                                 static_cast<uint8_t>(lot0 >> 8),
                                 static_cast<uint8_t>(lot0 + 1)};
        publishAddressBytes(unit);
        gAddressFromFuses = true;
    }
}

// ---- Setup -------------------------------------------------------------------------------------------------------

bool SwitchBluetooth::start(IOService *provider)
{
    if (!IOService::start(provider))
        return false;
    uart = switch_mmio_map(kUartPA, 0x1000);
    car = switch_mmio_map(kCarPA, 0x1000);
    gpio = switch_mmio_map(kGpioPA, 0x1000);
    pinmux = switch_mmio_map(kPinmuxPA, 0x1000);
    hwLock = IOSimpleLockAlloc();
    rx.data = static_cast<uint8_t *>(IOMalloc(kRingBytes));
    tx.data = tegra_apbdma_alloc(kRingBytes, &txBuf) ? txBuf.va : static_cast<uint8_t *>(IOMalloc(kRingBytes));
    clientTxData = static_cast<uint8_t *>(IOMalloc(kClientTxBytes));
    if (clientTxData)
        switch_bt_tx_queue_init(&clientTx, clientTxData, kClientTxBytes);
    loop = IOWorkLoop::workLoop();
    gate = loop ? IOCommandGate::commandGate(this) : nullptr;
    bringUpTimer = IOTimerEventSource::timerEventSource(this, &SwitchBluetooth::bringUpTimerFired);
    injectTimer = IOTimerEventSource::timerEventSource(this, &SwitchBluetooth::injectTimerFired);
    coexTimer = IOTimerEventSource::timerEventSource(this, &SwitchBluetooth::coexTimerFired);
    lpmTimer = IOTimerEventSource::timerEventSource(this, &SwitchBluetooth::lpmTimerFired);
    stuckTimer = IOTimerEventSource::timerEventSource(this, &SwitchBluetooth::stuckTimerFired);
    nanoseconds_to_absolutetime(kIdleStormNs, &idleStormAbs);
    nanoseconds_to_absolutetime(static_cast<uint64_t>(kStatsMs) * 1000000ULL, &statsWindow);
    if (!uart || !car || !gpio || !pinmux || !hwLock || !rx.data || !tx.data || !clientTxData || !loop || !gate ||
        !bringUpTimer || !injectTimer || !coexTimer || !lpmTimer || !stuckTimer ||
        loop->addEventSource(gate) != kIOReturnSuccess || loop->addEventSource(bringUpTimer) != kIOReturnSuccess ||
        loop->addEventSource(injectTimer) != kIOReturnSuccess || loop->addEventSource(coexTimer) != kIOReturnSuccess ||
        loop->addEventSource(lpmTimer) != kIOReturnSuccess || loop->addEventSource(stuckTimer) != kIOReturnSuccess) {
        IOLog("SwitchBluetooth: out of memory or mappings\n");
        return false;
    }
    uart += kUartD;

    // The packager's /arm-io/bluetooth node (it is also the IOService bluetoothd finds by name). The patch must be
    // whole Write_RAM records ending in Launch_RAM before the chip ever sees it.
    if (const IORegistryEntry *node = IORegistryEntry::fromPath("/arm-io/bluetooth", gIODTPlane)) {
        const OSData *data = switch_dt_data(node, "switch,patchram");
        if (data && validPatch(static_cast<const uint8_t *>(data->getBytesNoCopy()), data->getLength())) {
            patch = data;
            patch->retain();
        } else if (data) {
            IOLog("SwitchBluetooth: switch,patchram is not a .hcd record list (%u bytes); ignored\n",
                  data->getLength());
        }
        if (switch_dt_value(node, "local-mac-address", &address)) {  // the unit's, see publishAddress()
            haveAddress = true;
            if (__atomic_load_n(&gStagedState, __ATOMIC_ACQUIRE) == kStagedFound && !memcmp(address, gStaged, 6)) {
                addressFrom = "staged";
            } else if (gAddressFromFuses) {
                addressFrom = "fuses";
            }
        }
        node->release();
    }

    setupPins();
    setupUart();

    // UART-D's level interrupt (switch_interrupt_nub sleeps until ArmCpu has the GIC up).
    IOService *nub = switch_interrupt_nub(kIntid, false);
    irq = nub ? IOFilterInterruptEventSource::filterInterruptEventSource(this, &SwitchBluetooth::action,
                                                                         &SwitchBluetooth::filter, nub, 0)
              : nullptr;
    if (!irq || loop->addEventSource(irq) != kIOReturnSuccess) {
        char gic[160];
        switch_interrupt_describe(kIntid, gic, sizeof(gic));
        panic("SwitchBluetooth: cannot attach the UART-D interrupt (INTID %u): %s", kIntid, gic);
    }
    // RX interrupts stay off: setupPins left the core unpowered (see power()); the first flush after power-on enables them.
    irq->enable();
    if (IOService *wakeNub = tegra_gpio_interrupt_nub(PH5, TEGRA_GPIO_EDGE_FALLING)) {
        hostWakeIrq = IOInterruptEventSource::interruptEventSource(this, &SwitchBluetooth::hostWakeAction, wakeNub, 0);
        if (hostWakeIrq && loop->addEventSource(hostWakeIrq) == kIOReturnSuccess)
            hostWakeIrq->enable();
        else
            OSSafeReleaseNULL(hostWakeIrq);
    }
    // TX by DMA (header): the ring is sent by PIO without it.
    char why[128] = "the TX ring is not DMA-able";
    if (txBuf.va)
        txDma = tegra_apbdma_open(TEGRA_APBDMA_CH_UARTD_TX, loop, &SwitchBluetooth::txDone, this, why, sizeof(why));
    if (!txDma)
        IOLog("SwitchBluetooth: TX DMA off (%s): TX by THR-empty interrupt\n", why);
    // RX by DMA (header "RX by APB DMA"): PIO without it. DMA mode starts at the first flush after power-on.
    char rxWhy[128] = "no DMA-able memory for its buffer";
    if (tegra_apbdma_alloc(SWITCH_BT_RX_DMA_WORDS * 4, &rxBuf))
        rxDma = tegra_apbdma_open(TEGRA_APBDMA_CH_UARTD_RX, loop, &SwitchBluetooth::rxDone, this, rxWhy, sizeof(rxWhy));
    if (!rxDma)
        IOLog("SwitchBluetooth: RX DMA off (%s): RX by interrupt per FIFO trigger\n", rxWhy);

    tio.c_iflag = IGNPAR;
    tio.c_cflag = CS8 | CREAD | CLOCAL | CRTSCTS;
    tio.c_ispeed = tio.c_ospeed = kFastBaud;
    registerService();
    return true;
}

// UART pads to the UART (GPIO CNF 0 = special function), BT_WAKE asserted (low) and BT_REG_ON low (core off),
// host wake an input. Masked GPIO writes only; nxk Pads::setup and power() order.
void SwitchBluetooth::setupPins()
{
    for (const Pad &pad : kPads)
        switch_mmio_rmw32(pinmux, pad.offset, PM_LOW, pad.value);
    for (unsigned p = PI4; p < PI4 + 4; ++p)
        setPin(p, GPIO_CNF, false);
    setPin(PH3, GPIO_OUT, false);
    setPin(PH3, GPIO_OE, true);
    setPin(PH3, GPIO_CNF, true);
    setPin(PH4, GPIO_OUT, false);
    setPin(PH4, GPIO_OE, true);
    setPin(PH4, GPIO_CNF, true);
    setPin(PH5, GPIO_OE, false);
    setPin(PH5, GPIO_CNF, true);
    (void)switch_mmio_read32(gpio, portReg(PH4, GPIO_OUT));
}

// Reset and clock UART-D, then hekate uart_init's order with Linux tegra_uart_hw_init's FIFO setup: 8N1, FIFOs on
// (RX trigger 16, TX trigger 16), 115200, hardware flow control. Interrupts stay off until the event source is up.
//
// RX trigger (r15-offload): above 16 bytes, Linux serial-tegra's choice for RX by PIO (UART_FCR_R_TRIG_11), not 8. A
// controller packet then takes about a third fewer interrupts (the host model in test/switch_bluetooth_rx_test.cpp: a
// Joy-Con's 59-byte HID report 6 -> 4, an LE advertising report 5 -> 3, a 300-byte ACL burst 18 -> 9.5). A packet's
// last bytes below the trigger still come by the RX timeout, 4 characters (13 us at 3 Mbaud) after the last one, as
// before for any packet that did not end on a trigger: no byte waits longer than that timeout plus the interrupt's own
// latency (19 us in the model, the same worst case as at 8). The FIFO's other 15 bytes are 50 us at 3 Mbaud; past
// that RTS holds the chip (MCR RTS_EN), as when the ring is full, so nothing is lost.
void SwitchBluetooth::setupUart(bool rts)
{
    switch_mmio_write32(car, RST_DEV_U_SET, kUartDBit);
    switch_mmio_write32(car, CLK_ENB_U_SET, kUartDBit);
    switch_mmio_write32(car, CLK_SOURCE_UARTD, 0);
    IODelay(10);
    switch_mmio_write32(car, RST_DEV_U_CLR, kUartDBit);
    (void)switch_mmio_read32(car, RST_DEVICES_U);

    IOInterruptState s = IOSimpleLockLockDisableInterrupt(hwLock);
    switch_mmio_write32(uart, IER, 0);
    switch_mmio_write32(uart, LCR, LCR_8N1);
    switch_mmio_write32(uart, IRDA_CSR, 0);  // no line inversion left behind
    switch_mmio_write32(uart, FCR, FCR_ENABLE);
    (void)switch_mmio_read32(uart, SPR);
    IOSimpleLockUnlockEnableInterrupt(hwLock, s);
    IODelay(20);
    s = IOSimpleLockLockDisableInterrupt(hwLock);
    setBaudLocked(kInitBaud);
    switch_mmio_write32(uart, FCR, FCR_ENABLE | FCR_CLEAR_RX | FCR_CLEAR_TX | FCR_RX_TRIG_16 | FCR_TX_TRIG_16);
    switch_mmio_write32(uart, MCR, rts ? MCR_CTS_EN | MCR_RTS_EN | MCR_RTS : MCR_CTS_EN);
    (void)switch_mmio_read32(uart, SPR);
    IOSimpleLockUnlockEnableInterrupt(hwLock, s);
    IODelay(100);
}

// hekate clock_uart_use_src_div + uart_init. 3 M and 1 M come from PLLP through the fractional divider (8.5 ->
// 48 MHz, 25.5 -> 16 MHz, 16x oversampling, divisor latch 1); other rates from undivided PLLP and the divisor latch.
// IER and the data registers are banked behind DLAB, so the filter must not run meanwhile (hwLock held).
void SwitchBluetooth::setBaudLocked(uint32_t rate)
{
    uint32_t divisor = 1;
    if (rate == 3000000) {
        switch_mmio_write32(car, CLK_SOURCE_UARTD, kUartDivEnable | 15);
    } else if (rate == 1000000) {
        switch_mmio_write32(car, CLK_SOURCE_UARTD, kUartDivEnable | 49);
    } else {
        switch_mmio_write32(car, CLK_SOURCE_UARTD, 2);
        divisor = (8 * rate + kPllpHz) / (16 * rate);
    }
    switch_mmio_write32(uart, LCR, LCR_DLAB | LCR_8N1);
    switch_mmio_write32(uart, THR, divisor & 0xff);
    switch_mmio_write32(uart, IER, (divisor >> 8) & 0xff);
    switch_mmio_write32(uart, LCR, LCR_8N1);
    (void)switch_mmio_read32(uart, SPR);
    baud = rate;
}

// Clear latched interrupts, mask IER while the clock and divisor change; caller re-enables IER after a timer settle.
void SwitchBluetooth::beginHostBaud(uint32_t rate)
{
    const IOInterruptState s = IOSimpleLockLockDisableInterrupt(hwLock);
    clearInterruptsLocked();
    switch_mmio_write32(uart, IER, 0);
    setBaudLocked(rate);
    IOSimpleLockUnlockEnableInterrupt(hwLock, s);
}

void SwitchBluetooth::finishHostBaud()
{
    const IOInterruptState s = IOSimpleLockLockDisableInterrupt(hwLock);
    switch_mmio_write32(uart, IER, ier);
    IOSimpleLockUnlockEnableInterrupt(hwLock, s);
}

// ---- Interrupt path ----------------------------------------------------------------------------------------------

// Primary interrupt context on CPU0 (every SPI targets it). Services the UART until IIR reports nothing pending, so
// the level line drops; returns true when the work loop has something to deliver or a writer to wake. RX is bounded
// to kIrqRxBudget bytes per interrupt: once that is spent (or the ring fills) drainRx masks the RX interrupts and
// rxStalled is set, so the level line drops and this cannot be re-entered until deliver() drains the ring and
// re-enables RX. A real producer/consumer hand-off, no re-fire storm, no polling: CPU0 is never pinned here, so the
// GPU fence interrupt it shares CPU0 with is not starved. Nor by a condition that no read clears: that masks RX (and,
// should something else be left, every source) before the filter returns, so the line drops either way.
//
// Received bytes wake the work loop once per controller packet in client mode, not at every RX FIFO trigger (16 bytes,
// ~53 us at 3 Mbaud: about 60 wakeups for one 1021-byte ACL packet of an A2DP stream): the filter frames the H4
// stream it puts in the ring (frameByteLocked) and wakes the work loop when a packet has ended there, when the line
// went idle (RX timeout: the controller paused, a packet's last bytes below the FIFO trigger come this way anyway), and
// for whatever the work loop must see at once (RX stalled, a fault, a line error, framing it could not follow). Bytes
// in the middle of a packet stay in the ring until its end, which is the earliest the client could use them: no packet
// reaches bluetoothd later than before. frameRx's framing is the reference, and deliver() puts the filter's back in step
// with it whenever the ring is empty (syncFramerLocked). The kernel's own HCI (bring-up) keeps a wakeup per interrupt.
//
// DMA mode (header "RX by APB DMA"): a receive condition (EORD, RX timeout, line status) masks the RX sources as
// serial-tegra's tegra_uart_isr does (RDI written on, then every RX source off: that clears EORD); once IIR is clear
// what the channel moved is taken (rxDmaIdleLocked) and the sources come back.
bool SwitchBluetooth::filter(OSObject *owner, IOFilterInterruptEventSource *)
{
    auto *self = static_cast<SwitchBluetooth *>(owner);
#if DEVELOPMENT || DEBUG
    const uint64_t entered = mach_absolute_time();
#endif
    bool work = false;
    bool rxWork = false;
    bool idle = false;
    bool done = false;
    bool dmaRx = false;
    bool dmaLineError = false;
    bool dmaStuck = false;
    IOSimpleLockLock(self->hwLock);
    ++self->irqs;
    const uint32_t rxBefore = self->rx.head;
    const uint32_t txBefore = self->tx.tail;
    const uint32_t resetsBefore = self->rxResets;
    const uint32_t faultsBefore = self->rxFaults;
    const uint32_t errorsBefore = self->lineErrors;
    uint32_t budget = kIrqRxBudget;
    for (unsigned round = 0; round < kFilterRounds && !done; ++round) {
        const uint32_t iir = switch_mmio_read32(self->uart, IIR);
        if (iir & IIR_NO_INT) {
            done = true;
            break;
        }
        const uint32_t id = (iir >> 1) & 7;
        if (self->rxDmaOn && id != ID_TX && id != ID_MODEM) {
            if (!dmaRx) {
                switch_mmio_write32(self->uart, IER, self->ier | IER_RDI);
                switch_mmio_write32(self->uart, IER, self->ier & ~(IER_RX | IER_EORD));
            }
            dmaRx = true;
            idle |= id == ID_EORD || id == ID_RX_TIMEOUT;
            if (id == ID_LINE) {
                const uint32_t lsr = switch_mmio_read32(self->uart, LSR);  // the read clears the error bits
                if (lsr & LSR_ERRORS) {
                    ++self->lineErrors;
                    dmaLineError = true;
                }
                // T210's BI/FIFOE that stays with the FIFO empty (drainRx): PIO's FIFO reset and fault counting take
                // it.
                dmaStuck |= ((lsr & LSR_DR) == 0u) && ((lsr & (LSR_BI | LSR_FIFOE)) != 0u);
            }
            continue;
        }
        switch (id) {
        case ID_TX:
            work |= self->fillTx();
            break;
        case ID_RX_TIMEOUT:
            idle = true;
            [[fallthrough]];
        case ID_RX:
        case ID_LINE:
        case ID_EORD:
            rxWork |= self->drainRx(budget, true);
            break;
        case ID_MODEM:
            (void)switch_mmio_read32(self->uart, MSR);
            break;
        default:
            break;  // 5 and 7: T210's break indications (serial-tegra), receive side like the line status
        }
        // RX masked (budget spent, ring full, or a fault): the work loop drains and, but for a fault, re-enables it.
        if (self->rxStalled || self->rxFault)
            done = true;
    }
    if (dmaRx)
        rxWork |= self->rxDmaIdleLocked(idle, dmaLineError);
    if (dmaStuck) {
        self->leaveRxDmaLocked(true);  // PIO until the next flush; its next interrupt resets the FIFO (drainRx)
        rxWork = true;
    }
    // The middle of a packet: its end wakes the work loop (above).
    if (rxWork && self->framePackets && !self->rxFrame.lost && !self->rxPacketDone && !idle && !self->rxStalled &&
        !self->rxFault && self->lineErrors == errorsBefore)
        rxWork = false;
    if (rxWork)
        self->rxPacketDone = false;
    work |= rxWork;
    if (!done) {
        // kFilterRounds conditions and IIR still reports one. All but THRE and modem status (both cleared above) are
        // receive conditions, so RX goes off; anything left after that takes every source with it.
        self->maskRxFaultLocked("an IIR condition no read clears");
        if (!(switch_mmio_read32(self->uart, IIR) & IIR_NO_INT)) {
            self->ier = 0;
            switch_mmio_write32(self->uart, IER, 0);
        }
    }
    // Counted for describe(): a steady rate of these is an interrupt source the loop above does not clear. kIdleStorm
    // of them in a row within kIdleStormNs is the line re-firing with nothing to clear: RX goes off, then every source.
    if (self->rx.head == rxBefore && self->tx.tail == txBefore && self->rxResets == resetsBefore &&
        self->rxFaults == faultsBefore) {
        ++self->idleIrqs;
        const uint64_t now = mach_absolute_time();
        if (!self->idleRun++)
            self->idleSince = now;
        if (self->idleRun >= kIdleStorm) {
            if (now - self->idleSince < self->idleStormAbs) {
                if (!self->stormCleared) {  // serial-tegra's way to drop latched interrupts first
                    self->clearInterruptsLocked();
                    self->stormCleared = true;
                } else if (!self->rxFault) {
                    self->maskRxFaultLocked("an interrupt storm with IIR clear");
                } else {
                    self->ier = 0;
                    switch_mmio_write32(self->uart, IER, 0);
                }
            }
            self->idleRun = 0;
        }
    } else {
        self->idleRun = 0;
        self->stormCleared = false;
    }
    work |= self->rxFaults != faultsBefore;  // the work loop runs once more; RX comes back at a flush or a send
    work |= self->rxDmaFailed != nullptr;    // its one line
#if DEVELOPMENT || DEBUG
    self->isrTicks += mach_absolute_time() - entered;
#endif
    IOSimpleLockUnlock(self->hwLock);
    if (work)
        self->actionDue = true;
    return work;
}

// hwLock held. Reading LSR clears its error bits, so they are counted here; a byte with an error is still kept
// (H4 resynchronises on the next packet type). The FIFO is drained until it empties, the ring fills, or this
// interrupt's byte budget is spent. In the latter two cases the RX interrupts are masked and rxStalled is set: the
// rest stays in the FIFO, where RTS holds the chip, and deliver() drains the ring and re-enables RX. Bounding the
// batch keeps one interrupt short so CPU0 is not pinned by a sender that outruns the slow UART MMIO. With
// stallWhenSpent false (resumeRx) a spent budget just stops the drain and RX stays on: only a full ring stalls.
// A break character, or a stuck BI/FIFOE that the FIFO reset does not cure, is a fault event (rxFaultEventLocked).
bool SwitchBluetooth::drainRx(uint32_t &budget, bool stallWhenSpent)
{
    uint32_t head = rx.head;
    const uint32_t tail = __atomic_load_n(&rx.tail, __ATOMIC_ACQUIRE);
    bool any = false;
    uint32_t lsr = 0;
    while ((lsr = switch_mmio_read32(uart, LSR)) & LSR_DR) {
        if (lsr & LSR_ERRORS)
            ++lineErrors;
        if (head - tail == kRingBytes || budget == 0) {
            if (head - tail == kRingBytes || stallWhenSpent) {
                ier &= ~IER_RX;
                switch_mmio_write32(uart, IER, ier);
                rxStalled = true;
            }
            break;
        }
        const uint8_t byte = static_cast<uint8_t>(switch_mmio_read32(uart, THR));
        rx.data[head++ & (kRingBytes - 1)] = byte;
        if (lsr & LSR_ERRORS)
            rxFrame.lost = true;  // the byte may not be the one sent: framing unknown till the sync
        frameByteLocked(byte);
        --budget;
        any = true;
        if (lsr & LSR_BI) {  // the line was low for a whole character: nothing drives it
            if (rxFaultEventLocked("the line held low (break)"))
                break;
        } else if (!(lsr & LSR_ERRORS)) {
            rxFaultRun = 0;  // a good byte: what came before was a glitch
        }
    }
    // T210 (serial-tegra tegra_uart_decode_rx_error): a break, or an errored character, can leave BI or FIFOE set with
    // the FIFO empty, and the line-status interrupt then stays asserted until the RX FIFO is reset. Defer the reset to
    // the work loop so the primary ISR never spins with interrupts disabled.
    if (!rxFault && !(lsr & LSR_DR) && (lsr & (LSR_BI | LSR_FIFOE)) && !rxFaultEventLocked("a stuck BI/FIFOE")) {
        ier &= ~IER_RX;
        switch_mmio_write32(uart, IER, ier);
        rxFifoResetPending = true;
        ++rxResets;
    }
    rxBytes += head - rx.head;
    __atomic_store_n(&rx.head, head, __ATOMIC_RELEASE);
    return any || rxStalled || rxFault || rxFifoResetPending;
}

// hwLock held. One more byte of the controller's H4 stream in the ring (filter): rxPacketDone when it ends a packet.
// Anything that is not an H4 packet type loses the framing until the next sync.
void SwitchBluetooth::frameByteLocked(uint8_t byte)
{
    if (switch_bt_h4_frame_byte(&rxFrame, byte))
        rxPacketDone = true;
}

// hwLock held, work loop, client mode, the ring empty: the filter's framing set to frameRx's, the reference. Between
// packets, or in the payload of one with rxPacketLeft bytes still to come; lost while frameRx's is.
void SwitchBluetooth::syncFramerLocked()
{
    rxFrame = {};
    rxPacketDone = false;
    rxFrame.lost = framingLost;
    if (rxPacketLeft) {
        rxFrame.state = 2;
        rxFrame.left = rxPacketLeft;
    }
}

// hwLock held. One break or stuck-error event; true when it masked RX: kFaultRun of them with no good byte between.
bool SwitchBluetooth::rxFaultEventLocked(const char *what)
{
    if (++rxFaultRun < kFaultRun)
        return false;
    maskRxFaultLocked(what);
    return true;
}

// hwLock held. The receiver reports a condition no read or FIFO reset clears: the line held low (a core that is not
// driving its TX, e.g. not yet up or gone), an IIR condition the filter cannot clear, or a line that re-fires with
// none. Left enabled, its level line re-fires the moment the filter returns and pins CPU0, and with it whatever thread
// ran there: a flush or the work loop thread, either holding the work-loop gate, so every later runAction (bring-up,
// connect) waits for good. RX stays off until the next flush (every bring-up step, every connect) or send (kickTx);
// ctlConnect brings the chip up again if it faulted since. checkDelivery sees RX disabled: no lost interrupt.
void SwitchBluetooth::maskRxFaultLocked(const char *what)
{
    leaveRxDmaLocked(true);  // DMA mode too ends here; the next flush starts it again
    ier &= ~IER_RX;
    switch_mmio_write32(uart, IER, ier);
    if (!rxFault)
        ++rxFaults;
    rxFault = true;
    rxFaultRun = 0;
    lastFault = what;
}

// hwLock held. serial-tegra's tegra_uart_set_termios before it changes the configuration: "Clear all interrupts" by
// writing IER with RDI set, then 0, reading each back; IER as it was afterwards.
void SwitchBluetooth::clearInterruptsLocked()
{
    switch_mmio_write32(uart, IER, ier | IER_RDI);
    (void)switch_mmio_read32(uart, IER);
    switch_mmio_write32(uart, IER, 0);
    (void)switch_mmio_read32(uart, IER);
    switch_mmio_write32(uart, IER, ier);
}

// hwLock held. Tops the TX FIFO up from the ring; THRI stays enabled while the ring has bytes. With TX DMA (header): a
// transfer in flight owns the tail (nothing to do until txDone); from an aligned tail, whole 16-byte bursts up to the
// ring's end start one; otherwise PIO takes the bytes up to the next 4-byte boundary, or the last ones below 16.
bool SwitchBluetooth::fillTx()
{
    if (txDmaBytes) {
        if (ier & IER_THRI) {  // the FIFO stays below the trigger while the channel fills it
            ier &= ~IER_THRI;
            switch_mmio_write32(uart, IER, ier);
        }
        return txWanted;
    }
    uint32_t tail = tx.tail;
    const uint32_t head = __atomic_load_n(&tx.head, __ATOMIC_ACQUIRE);
    uint32_t stop = head;
    if (txDma && !txDmaOff && tail != head) {
        const uint32_t at = tail & (kRingBytes - 1);
        const uint32_t run = head - tail < kRingBytes - at ? head - tail : kRingBytes - at;
        if (!(at & 3) && run >= 16) {
            txDmaBytes = run & ~15u;
            switch_dcache_clean(tx.data + at, txDmaBytes);
            if (ier & IER_THRI) {
                ier &= ~IER_THRI;
                switch_mmio_write32(uart, IER, ier);
            }
            tegra_apbdma_start_once(txDma, static_cast<uint32_t>(kUartPA + kUartD + THR), TEGRA_APBDMA_REQ_UARTD,
                                    txBuf.pa + at, txDmaBytes);
            return txWanted;
        }
        const uint32_t piece = (at & 3) ? 4 - (at & 3) : run;  // to the boundary, or the short rest of the run
        stop = tail + (piece < run ? piece : run);
    }
    while (tail != stop && !(switch_mmio_read32(uart, LSR) & LSR_TXFIFO_FULL))
        switch_mmio_write32(uart, THR, tx.data[tail++ & (kRingBytes - 1)]);
    txBytes += tail - tx.tail;
    __atomic_store_n(&tx.tail, tail, __ATOMIC_RELEASE);
    if (tail == head && (ier & IER_THRI)) {
        ier &= ~IER_THRI;
        switch_mmio_write32(uart, IER, ier);
    }
    return txWanted;
}

// Thread context: starts transmission of what was just queued and arms THRI for the rest. RX masked for a fault comes
// back here too: what is sent now gets an answer, and reading it is what clears a receiver left waiting on data. The
// fault, if it is still there, masks RX again within an interrupt or two (one more fault per send at most).
void SwitchBluetooth::kickTx()
{
    setBtWake(true);
    const IOInterruptState s = IOSimpleLockLockDisableInterrupt(hwLock);
    (void)fillTx();
    uint32_t want = ier;
    if (tx.used() && !txDmaBytes)
        want |= IER_THRI;  // a DMA transfer in flight ends by its own interrupt (txDone)
    if (rxFault && chipOn && !rxStalled) {
        want |= IER_RX;
        rxFault = false;
        rxFaultRun = 0;
        stormCleared = false;
    }
    if (want != ier) {
        ier = want;
        switch_mmio_write32(uart, IER, ier);
    }
    IOSimpleLockUnlockEnableInterrupt(hwLock, s);
}

// Primary interrupt context, CPU0 (TegraAPBDMA.h): channel 2's end of count. The transfer's bytes leave the ring, what
// follows starts (the next transfer or PIO with THRI), and a waiting writer is woken through the work loop.
void SwitchBluetooth::txDone(void *context)
{
    auto *self = static_cast<SwitchBluetooth *>(context);
#if DEVELOPMENT || DEBUG
    const uint64_t entered = mach_absolute_time();
#endif
    IOSimpleLockLock(self->hwLock);
    if (self->txDmaBytes) {
        __atomic_store_n(&self->tx.tail, self->tx.tail + self->txDmaBytes, __ATOMIC_RELEASE);
        self->txBytes += self->txDmaBytes;
        self->txDmaBytes = 0;
        ++self->txDmaRuns;
    }
    (void)self->fillTx();
    if (self->tx.used() && !self->txDmaBytes && !(self->ier & IER_THRI)) {
        self->ier |= IER_THRI;
        switch_mmio_write32(self->uart, IER, self->ier);
    }
    const bool wake = self->txWanted;
#if DEVELOPMENT || DEBUG
    self->isrTicks += mach_absolute_time() - entered;
#endif
    IOSimpleLockUnlock(self->hwLock);
    if (wake) {
        self->actionDue = true;
        self->irq->signalInterrupt();
    }
}

// hwLock held: a never-booted check failed (header "TX by APB DMA"): the channel stopped, the bytes it moved off the
// ring, PIO (THRI) for the rest of the boot. The caller logs it, unlocked.
void SwitchBluetooth::txDmaFailedLocked(uint32_t moved)
{
    tegra_apbdma_stop(txDma);
    if (moved > txDmaBytes)
        moved = txDmaBytes;
    __atomic_store_n(&tx.tail, tx.tail + moved, __ATOMIC_RELEASE);
    txBytes += moved;
    txDmaBytes = 0;
    txDmaOff = true;
    (void)fillTx();
    if (tx.used() && !(ier & IER_THRI)) {
        ier |= IER_THRI;
        switch_mmio_write32(uart, IER, ier);
    }
}

// ---- RX by APB DMA (header "RX by APB DMA") -------------------------------------------------------------------------

// hwLock held, DMA mode. What the transfer shows written since the last take (cache lines invalidated first: the
// channel does not snoop), a byte a word, into the ring and framing as drainRx puts them. True when bytes were taken. A
// ring with no room for all of it stalls RX: the rest stays in rxBuf for resumeRx and no transfer starts meanwhile, so
// the FIFO fills and RTS holds the chip. The first packet after power-on is looked at once a boot (never booted: it is
// the controller's answer to HCI Reset, an event); a failure marks DMA off, which the caller then leaves.
bool SwitchBluetooth::takeRxDmaLocked(uint32_t movedBytes, bool ended)
{
    const uint32_t visible = switch_bt_rx_dma_visible(rxDmaLength, movedBytes, ended, rxDmaTaken);
    const uint32_t count = visible - rxDmaTaken;
    if (!count)
        return false;
    uint32_t head = rx.head;
    const uint32_t room = kRingBytes - (head - __atomic_load_n(&rx.tail, __ATOMIC_ACQUIRE));
    const uint32_t n = count < room ? count : room;
    if (n) {
        const uint32_t *words = reinterpret_cast<const uint32_t *>(rxBuf.va) + rxDmaTaken;
        switch_dcache_clean_invalidate(words, static_cast<size_t>(n) * sizeof(*words));
        if (!rxDmaChecked && !rxFrame.lost) {
            rxDmaChecked = true;
            const uint8_t type = static_cast<uint8_t>(words[0]);
            const uint8_t code = n > 1 ? static_cast<uint8_t>(words[1]) : EV_COMMAND_COMPLETE;
            if (rxDmaTaken || type != H4_EVENT ||
                (code != EV_COMMAND_COMPLETE && code != EV_COMMAND_STATUS && code != EV_HARDWARE_ERROR &&
                 code != EV_VENDOR)) {
                snprintf(rxDmaWhy, sizeof(rxDmaWhy), "the first bytes by DMA after power-on were %02x %02x at word %u",
                         type, n > 1 ? static_cast<uint8_t>(words[1]) : 0, rxDmaTaken);
                rxDmaOff = true;
                rxDmaFailed = rxDmaWhy;
            }
        }
        for (uint32_t i = 0; i < n; ++i) {
            const uint8_t byte = static_cast<uint8_t>(words[i]);
            rx.data[head++ & (kRingBytes - 1)] = byte;
            frameByteLocked(byte);
        }
        rxDmaTaken += n;
        rxBytes += n;
        rxDmaBytes += n;
        __atomic_store_n(&rx.head, head, __ATOMIC_RELEASE);
    }
    if (n < count && !rxStalled) {
        rxStalled = true;
        ier &= ~(IER_RX | IER_EORD);
        switch_mmio_write32(uart, IER, ier);
    }
    return n != 0;
}

// hwLock held, DMA mode, RX sources masked (filter): a line-idle (EORD, RX timeout) or line-status interrupt. What
// moved is taken, the never-booted FIFO check runs (header), the sources come back unless RX stalled. True when the
// work loop has something.
bool SwitchBluetooth::rxDmaIdleLocked(bool idle, bool lineError)
{
    if (lineError)
        rxFrame.lost = true;  // an errored byte somewhere in what moved: framing unknown till the sync
    bool took = false;
    bool ended = false;
    const uint32_t moved = rxDmaArmed ? tegra_apbdma_moved(rxDma, &ended) : 0;
    if (rxDmaArmed && ended) {
        // Ended, its end of count not taken yet: done here, so what waits in the FIFO moves on now (UART-D's INTID is
        // below the channel's, and its RX timeout would come back first for as long as those bytes waited).
        took = endRxDmaLocked();
        if (idle)
            ++rxDmaIdleTakes;
    } else if (rxDmaArmed) {
        took = takeRxDmaLocked(moved, false);
        if (idle) {
            ++rxDmaIdleTakes;
            if (took)
                rxDmaProven = true;
            // Bytes in the FIFO 4 characters after the line went quiet, the transfer running and not moving: the
            // channel does not serve the UART. Twice in a row with no progress (one that landed just now is not that).
            const bool waiting = (switch_mmio_read32(uart, LSR) & LSR_DR) != 0u;
            if (waiting && rxDmaIdleFull && moved == rxDmaIdleMoved)
                rxDmaFailedLocked("bytes waited in the FIFO across two line-idle interrupts and the channel took none");
            rxDmaIdleFull = waiting;
            rxDmaIdleMoved = moved;
        }
    }
    if (rxDmaOff && rxDmaOn)
        leaveRxDmaLocked(true);
    if (rxDmaOn && !rxStalled)
        switch_mmio_write32(uart, IER, ier);
    return took || lineError || rxStalled || (rxDmaFailed != nullptr);
}

// hwLock held: the running transfer ended (its end of count, or seen ended first by the UART filter or resumeRx): taken
// whole, the next one started unless RX stalled. A start clears an end of count the channel's filter has not taken yet
// (TegraAPBDMA stopLocked), which then finds nothing.
bool SwitchBluetooth::endRxDmaLocked()
{
    rxDmaArmed = false;
    ++rxDmaEnds;
    const bool took = takeRxDmaLocked(rxDmaLength * 4, true);
    if (rxDmaOff)
        leaveRxDmaLocked(true);
    if (!rxStalled)
        armRxDmaLocked();
    return took;
}

// hwLock held: the next transfer, from word 0 (everything before it taken), as long as the framing says
// (SwitchBluetoothRxDma.h switch_bt_rx_dma_length).
void SwitchBluetooth::armRxDmaLocked()
{
    if (!rxDmaOn || rxDmaArmed)
        return;
    rxDmaLength = switch_bt_rx_dma_length(&rxFrame);
    rxDmaTaken = 0;
    rxDmaIdleFull = false;
    tegra_apbdma_start_rx_words(rxDma, static_cast<uint32_t>(kUartPA + kUartD + THR), TEGRA_APBDMA_REQ_UARTD, rxBuf.pa,
                                rxDmaLength);
    rxDmaArmed = true;
    ++rxDmaTransfers;
}

// Primary interrupt context, CPU0 (TegraAPBDMA.h): channel 3's end of count. The transfer is taken whole and the next
// one starts at once (bytes that land meanwhile wait in the FIFO, in order); the work loop wakes for a packet end.
void SwitchBluetooth::rxDone(void *context)
{
    auto *self = static_cast<SwitchBluetooth *>(context);
#if DEVELOPMENT || DEBUG
    const uint64_t entered = mach_absolute_time();
#endif
    IOSimpleLockLock(self->hwLock);
    bool work = false;
    if (self->rxDmaOn && self->rxDmaArmed) {
        const bool took = self->endRxDmaLocked();
        work = (took && (!self->framePackets || self->rxPacketDone || self->rxFrame.lost)) || self->rxStalled ||
               (self->rxDmaFailed != nullptr);
        if (work)
            self->rxPacketDone = false;
    }
#if DEVELOPMENT || DEBUG
    self->isrTicks += mach_absolute_time() - entered;
#endif
    IOSimpleLockUnlock(self->hwLock);
    if (work) {
        self->actionDue = true;
        self->irq->signalInterrupt();
    }
}

// hwLock held: DMA mode on, if the channel is there and nothing keeps RX off. What the FIFO holds goes by PIO first,
// with DMA select still off; from the FCR write on the channel is the FIFO's only reader.
void SwitchBluetooth::enterRxDmaLocked()
{
    if (!rxDma || rxDmaOff || rxDmaOn || !chipOn || rxFault)
        return;
    uint32_t budget = kFifoBytes;
    (void)drainRx(budget, false);
    if (rxFault)
        return;  // the drain found a fault (maskRxFaultLocked): RX stays off until the next flush or send
    switch_mmio_write32(uart, FCR, FCR_ENABLE | FCR_DMA | FCR_RX_TRIG_1 | FCR_TX_TRIG_16);
    rxDmaOn = true;
    rxDmaArmed = false;
    rxDmaLength = rxDmaTaken = 0;
    if (!rxStalled)
        armRxDmaLocked();
    ier = (ier & IER_THRI) | (rxStalled ? 0 : IER_RX_DMA);
    switch_mmio_write32(uart, IER, ier);
}

// hwLock held: back to PIO (RX interrupt per FIFO trigger). DMA select off first, then the read the channel may have
// started lands (kRxDmaSettleUs), then what moved is taken (keep) and the channel stops: PIO sees the rest in order.
void SwitchBluetooth::leaveRxDmaLocked(bool keep)
{
    if (!rxDmaOn)
        return;
    switch_mmio_write32(uart, FCR, FCR_ENABLE | FCR_RX_TRIG_16 | FCR_TX_TRIG_16);
    (void)switch_mmio_read32(uart, LSR);
    IODelay(kRxDmaSettleUs);
    if (keep) {
        bool ended = !rxDmaArmed;
        const uint32_t moved = rxDmaArmed ? tegra_apbdma_moved(rxDma, &ended) : rxDmaLength * 4;
        (void)takeRxDmaLocked(moved, ended);
        const uint32_t left = switch_bt_rx_dma_visible(rxDmaLength, moved, ended, rxDmaTaken) - rxDmaTaken;
        if (left) {  // no room in the ring for them: gone, and the framing with them
            dropped += left;
            rxFrame.lost = true;
        }
    }
    tegra_apbdma_stop(rxDma);
    rxDmaOn = rxDmaArmed = false;
    ier = (ier & IER_THRI) | (chipOn && !rxFault && !rxStalled ? IER_RX : 0);
    switch_mmio_write32(uart, IER, ier);
}

// hwLock held: a never-booted check failed (header "RX by APB DMA"): PIO for the boot; the action logs `why` once.
void SwitchBluetooth::rxDmaFailedLocked(const char *why)
{
    if (rxDmaOff)
        return;
    snprintf(rxDmaWhy, sizeof(rxDmaWhy), "%s", why);
    rxDmaOff = true;
    rxDmaFailed = rxDmaWhy;
    leaveRxDmaLocked(true);
}

void SwitchBluetooth::action(OSObject *owner, IOInterruptEventSource *, int)
{
    auto *self = static_cast<SwitchBluetooth *>(owner);
    self->actionDue = false;  // IOKit unmasks the line when this returns
    ++self->st.actions;
    if (const char *why = __atomic_exchange_n(&self->rxDmaFailed, nullptr, __ATOMIC_ACQ_REL)) {
        char dma[320];
        tegra_apbdma_describe(self->rxDma, dma, sizeof(dma));
        IOLog("SwitchBluetooth: RX DMA off for this boot (%s): RX by interrupt per FIFO trigger; %s\n", why, dma);
    }
    bool needReset = false;
    {
        const IOInterruptState s = IOSimpleLockLockDisableInterrupt(self->hwLock);
        needReset = self->rxFifoResetPending;
        self->rxFifoResetPending = false;
        IOSimpleLockUnlockEnableInterrupt(self->hwLock, s);
    }
    if (needReset) {
        self->resetRxFifo();
        const IOInterruptState s = IOSimpleLockLockDisableInterrupt(self->hwLock);
        if (self->chipOn && !self->rxFault && !self->rxStalled) {
            self->ier |= IER_RX;
            switch_mmio_write32(self->uart, IER, self->ier);
        }
        IOSimpleLockUnlockEnableInterrupt(self->hwLock, s);
    }
    if (__atomic_exchange_n(&self->coexDirty, false, __ATOMIC_ACQ_REL))
        self->coexSync();
    self->deliver();
}

// Work loop. Received bytes go to the kernel's HCI parser during a bring-up, to the client once connected
// (as much as its socket takes; the rest when it reads, ctlRcvd), and are dropped otherwise.
void SwitchBluetooth::deliver()
{
    if (pendingBaud && !tx.used() && !txDmaBytes) {
        const uint32_t rate = pendingBaud;
        pendingBaud = 0;
        pendingBaudSettle = true;
        beginHostBaud(rate);
        bringUpTimer->setTimeoutMS(2);
    }
    if (sleepPhase == 5 && !tx.used() && !txDmaBytes) {
        txWanted = false;
        advanceSleepOnLoop();
    }
again:
    // Completions made here (answerHere) go out between the controller's packets.
    if (mode == kClient && !framingLost && !rxPacketLeft)
        (void)passAnswers();
    for (uint32_t avail = 0; (avail = rx.used());) {
        const uint32_t tail = rx.tail;
        const uint32_t at = tail & (kRingBytes - 1);
        uint32_t chunk = avail < kRingBytes - at ? avail : kRingBytes - at;
        if (mode == kKernel) {
            parse(rx.data + at, chunk);
        } else if (mode == kClient) {
            // One controller packet at a time (frameRx); a completion waits here until it has all arrived.
            if (!framingLost && !rxPacketLeft && (!passAnswers() || !frameRx(avail)))
                break;
            if (!framingLost && chunk > rxPacketLeft)
                chunk = rxPacketLeft;
            if (!framingLost && rxDrop) {  // a completion the client did not ask for (frameRx): taken, not passed on
                rxPacketLeft -= chunk;
                rxDrop = rxPacketLeft != 0;
                __atomic_store_n(&rx.tail, tail + chunk, __ATOMIC_RELEASE);
                continue;
            }
            size_t room = 0;
            if (ctl_getenqueuespace(control, client, &room) != 0)
                room = chunk;  // client gone: drop below
            if (room < chunk)
                chunk = static_cast<uint32_t>(room);
            if (!chunk) {
                if (clientRoom(1))
                    continue;
                break;
            }
            if (ctl_enqueuedata(control, client, rx.data + at, chunk, 0) != 0)
                dropped += chunk;
            if (!framingLost)
                rxPacketLeft -= chunk;
        } else {
            dropped += chunk;
        }
        __atomic_store_n(&rx.tail, tail + chunk, __ATOMIC_RELEASE);
    }
    if (rxStalled && rx.space() >= kRingBytes / 2 && resumeRx())
        goto again;
    if (mode == kClient) {
        pumpTx();
        if (!framingLost && !rxPacketLeft)
            (void)passAnswers();
        const IOInterruptState s = IOSimpleLockLockDisableInterrupt(hwLock);
        if (!rx.used())
            syncFramerLocked();  // nothing in the ring: frameRx's framing is the filter's (filter)
        IOSimpleLockUnlockEnableInterrupt(hwLock, s);
#if DEVELOPMENT || DEBUG
        logStats(false);
#endif
    }
    scheduleBtWakeRelease();
}

// Work loop: whether the client's socket takes `need` bytes now. If not, ctlRcvd is asked to run deliver() again once it
// reads; a read between the space query and that flag would not have seen the flag, so the space is asked once more
// after raising it, or the client and the ring would wait on each other with RX masked.
bool SwitchBluetooth::clientRoom(size_t need)
{
    size_t room = 0;
    if (ctl_getenqueuespace(control, client, &room) != 0 || room >= need)
        return true;  // gone: the enqueue drops
    __atomic_store_n(&clientBlocked, true, __ATOMIC_SEQ_CST);
    if (ctl_getenqueuespace(control, client, &room) == 0 && room >= need) {
        __atomic_store_n(&clientBlocked, false, __ATOMIC_SEQ_CST);
        return true;
    }
    return false;
}

// ---- Client-mode completions ---------------------------------------------------------------------------------------
//
// bluetoothd takes this BCM4356A3 for the BCM4355C0 of the J120 table and adds a peer's IRK (MagicPairing's key update
// from AirPods) with Broadcom's RPA vendor command, _BCM_LEMetaAddIrk: opcode 0xFCE9, sub-command 2, IRK, address type,
// address (24 bytes; Android's HCI_VENDOR_BLE_RPA_VSC BTM_BLE_META_ADD_IRK_ENTRY). This firmware evidently answers it
// with the Command Complete of the standard command it maps it to, LE Add Device To Resolving List (0x2027; Command
// Disallowed while LE scanning runs): with the controller's single command credit the vendor command was the only one
// outstanding when that completion came. bluetoothd has no 0x2027 outstanding, and an unknown completion of a
// non-vendor command makes it restart ("Command Complete, orphan event, opcode: 2027", then "Bluetooth error -
// restarting { reason=635 }"; r6k 04:49:39, r7j 17:27:50), every time AirPods connect. A completion of a vendor command
// it did not expect it lets pass. So here a Command Complete or Status for an LE command the client has not
// outstanding, while a vendor command is, is passed on as that vendor command's, status Unknown HCI Command: the answer
// bluetoothd already gets, and copes with, for every other vendor command this controller lacks (its Stack.VSC "status
// 701" lines). The credits in the event stay the controller's.
//
// The firmware also answers 0xFCE9 properly (Command Complete, status 0) and then, tens of ms later, sends that LE
// completion for 0x2027 anyway, with nothing of the client's outstanding (r7m 18:52:29 and :39: bluetoothd's
// startup loads a paired device's IRK, so it restarted on every start). Any Command Complete or Status for an opcode
// the client has not outstanding (and that the rule above does not take) is not passed on at all: bluetoothd sets its
// command credits from every completion it gets and counts them down as it sends, so one whose credit belongs to no
// command of its own (even as the no-op form, opcode 0) would let it send a second command past the controller's
// single slot. One line per opcode per boot. If `sentCmds` ever pushed a command off unanswered, completions it
// cannot place pass as they come, as before, until the client reconnects.
//
// BLE. bluetoothd drives this controller's LE side with the Broadcom vendor commands of J120's BCM4355C0, which this
// firmware (CYW4356A3) implements in part; r7p5 (23:08:34-:55, AirDrop's 21 s advert) and the r7p6 live log show three
// mismatches, and each command bluetoothd sends whole (clientCommand) is looked at for them before it goes out:
// - Advertising. bluetoothd's multi-advertising instances (_BCM_*MultipleAdvInstance*: 0xFD48 create, 0xFD4A set
//   parameters {instance, interval min, interval max, type, channel map, filter policy}, 0xFD4B data, 0xFD4D enable,
//   0xFD4E address) work on this firmware: the same AirDrop advert started at once (status 0) when sharingd slowed it
//   to 181.25 ms. Asked for 30 ms (interval 48, ADV_NONCONN_IND), 0xFD4A got Invalid HCI Command Parameters ("STATUS
//   718"): Core 4.x sets a 100 ms floor (0x00A0) for scannable and non-connectable advertising, which 5.0 removed
//   and bluetoothd's chips are newer than. Each refusal made bluetoothd force-stop its 4 instances twice (0xFD4D
//   enable 0 with no callback, Command Disallowed: "status 712, hlCb" the no-op default) and start again at once,
//   ~140 times a second: 23,608 of those and 2,951 refusals in 21 s, the SwitchBluetooth thread at the top of kprof.
//   So on a controller older than 5.0 (HCI version from Read Local Version), the interval of 0xFD4A and of LE Set
//   Advertising Parameters (0x2006) for those two types is raised to the floor (fixAdvertising): the fastest this
//   controller can advertise them at all, one SwitchRefusal line and a count in the stats.
// - Scanning. bluetoothd filters adverts in the controller with two Broadcom LE meta (0xFCE9) features together: the
//   packet content filter (sub-operations 5 feature selection and 7 service UUID, status 0 here) holding the
//   service UUIDs some sessions scan for, and Apple's matching rules (0x32/0x33/0x1E/0x35: Unknown HCI Command here,
//   "Failed to add rule") passing the Apple-manufacturer adverts the others want, both switched on by 0xFCE9
//   sub-operation 1 (enable features, 0xA043 seen). With the rules missing, only adverts carrying the one UUID
//   asked for passed: 23 scan windows on r7p5 and every window since on r7p6 ended "0 Advertising Events" with
//   filter policy 0, a 30/300 ms window and passive scanning. A controller without those features answers Unknown
//   HCI Command, as this one already does for the matching rules, and bluetoothd then gets every advert and filters
//   in the host; so 0xFCE9 sub-operations 1, 5 and 7 (and the UUID filter's later forms 0x50, 0x61) are answered here
//   with that status and never reach the controller, which keeps its default of reporting every advert
//   (answerHere: a Command Complete with the controller's last credit count, passed on between its packets).
//   A controller with Android's APCF (0xFD53 at bring-up) takes the filtering: bluetoothd's UUIDs, Apple matching
//   rules, address list and duplicate bypass become three APCF filters (SwitchBluetoothLeFilter.h), programmed by
//   injected commands as each of those commands changes them, and each is answered here with the status of that
//   programming and its sub-operation. An APCF command refused, unanswered or not taken leaves APCF off until the next
//   bring-up; the rest stay refused, one SwitchRefusal line per sub-operation.
// - The stats line (logStats, os_log only: at most every kStatsMs and only after traffic, and when the client goes)
//   counts the controller's packets and events by type, LE meta events by sub-event with the advertising reports
//   they carry, the client's commands, those answered here, intervals raised, scan enables, and the completions
//   with a non-zero status by opcode; the first of each LE and vendor command (and the event mask commands) is
//   logged once per boot with its parameters and its completion (traceCommand, traceCompletion).

void SwitchBluetooth::resetClientFraming()
{
    rxPacketLeft = 0;
    framingLost = false;
    rxDrop = false;
    injectTimer->cancelTimeout();
    coexTimer->cancelTimeout();
    switch_bt_tx_queue_reset(&clientTx);
    switch_bt_hci_seq_reset(&hciSeq);
    txFrame = {};
    sentCount = 0;
    sentOverflow = false;
    answerHead = answerTail = 0;
    links = {};  // a new client: the controller has no links (a used one was brought up again)
    leFilter = {};
    leFilter.apcf = __atomic_load_n(&leApcf, __ATOMIC_RELAXED);
    switch_wake_bt_reset();  // nor any controller's buttons held
    requests = {};
    role = SWITCH_BT_ROLE_UNKNOWN;
    switch_coex_bt_reset(&coex);  // and none of its scans or priorities
    injectOp = 0;
    sleepInject = false;
    coexFlushesSeen = __atomic_load_n(&coexFlushes, __ATOMIC_RELAXED);
    afhMhz = 0;
    afhCheckAt = 0;
    afhLinks = 0;
    afhSet = false;
    rawLeScanLen = 0;
    leScanFilterDup = 0;
    haveRawLeScan = haveAppliedLeScan = false;
    switch_wlan_bt_links(0);
}

// Work loop (clientSend), before the bytes go out: the commands in the client's H4 stream join `sentCmds`. ACL and SCO
// payloads are skipped by their lengths. Anything that is not H4 turns the bookkeeping off for the connection. Returns
// how many of `bytes` were taken: up to the end of the first packet that ends in them, so that ctlSend can look at a
// whole command that starts next (clientCommand), else all of them.
size_t SwitchBluetooth::noteClientTx(const uint8_t *bytes, size_t length)
{
    if (framingLost)
        return length;
    auto &f = txFrame;
    size_t i = 0;
    while (i < length && !framingLost) {
        if (f.state == 0) {
            f.type = bytes[i++];
            f.need = txHeaderBytes(f.type);
            f.have = 0;
            if (f.need) {
                f.state = 1;
            } else {
                framingLost = true;
            }
        } else if (f.state == 1) {
            f.header[f.have++] = bytes[i++];
            if (f.have < f.need)
                continue;
            f.left = f.type == H4_ACL ? le16(f.header + 2) : f.header[2];
            if (f.type == H4_COMMAND)
                noteCommand(le16(f.header));
            if (f.type == H4_ACL)
                switch_bt_link_tx(&links, switch_bt_acl_handle(f.header));
            f.state = f.left ? 2 : 0;
            if (!f.state)
                break;
        } else {
            const size_t skip = length - i < f.left ? length - i : f.left;
            i += skip;
            f.left -= static_cast<uint32_t>(skip);
            if (!f.left) {
                f.state = 0;
                break;
            }
        }
    }
    return framingLost ? length : i;
}

void SwitchBluetooth::noteCommand(uint16_t opcode)
{
    if (opcode == OP_HOST_NUMBER_OF_COMPLETED_PACKETS)
        return;
    if (sentCount == kMaxPending) {  // a command that was never answered: the oldest goes
        memmove(sentCmds, sentCmds + 1, (kMaxPending - 1) * sizeof(sentCmds[0]));
        --sentCount;
        sentOverflow = true;
    }
    sentCmds[sentCount++] = opcode;
}

bool SwitchBluetooth::takePending(uint16_t opcode)
{
    for (uint32_t i = 0; i < sentCount; ++i) {
        if (sentCmds[i] != opcode)
            continue;
        memmove(sentCmds + i, sentCmds + i + 1, (sentCount - i - 1) * sizeof(sentCmds[0]));
        --sentCount;
        return true;
    }
    return false;
}

uint16_t SwitchBluetooth::takeVendor()
{
    for (uint32_t i = 0; i < sentCount; ++i) {
        if ((sentCmds[i] >> 10) != kOgfVendor)
            continue;
        const uint16_t opcode = sentCmds[i];
        (void)takePending(opcode);
        return opcode;
    }
    return 0;
}

// Work loop, client mode, at a packet boundary of the controller's stream: the next packet's length into
// rxPacketLeft. A Command Complete or Status waits until it is all in the ring and is matched against `sentCmds` first
// (top of section). False while what is needed has not arrived; the next interrupt's action comes back here.
bool SwitchBluetooth::frameRx(uint32_t avail)
{
    const uint32_t tail = rx.tail;
    const auto at = [this, tail](uint32_t i) -> uint8_t & {
        return rx.data[(tail + i) & (kRingBytes - 1)];
    };
    uint32_t total = 0;
    switch (at(0)) {
    case H4_EVENT: {
        if (avail < 3)
            return false;
        total = 3u + at(2);
        const uint8_t code = at(1);
        const bool status = code == EV_COMMAND_STATUS;  // Status: status, credits, opcode; Complete: credits, opcode
        const bool completion = status ? at(2) >= 4 : code == EV_COMMAND_COMPLETE && at(2) >= 3;
        // A completion is looked at whole; an LE meta event once its sub-event and report count (bytes 3, 4) are in,
        // and whole if it is a connection complete; a link event ("Links") whole.
        if (code == EV_LE_META && avail < (total < 5 ? total : 5))
            return false;
        const bool linked = !completion && switch_bt_event_wanted(code, code == EV_LE_META && at(2) ? at(3) : 0);
        if ((completion || linked) && avail < total)
            return false;
        if (linked)
            linkEvent(code, at(2));
        ++st.events;
        switch (code) {
        case EV_COMMAND_COMPLETE:
            ++st.cc;
            break;
        case EV_COMMAND_STATUS:
            ++st.cs;
            break;
        case EV_NUM_COMPLETED:
            ++st.nocp;
            break;
        case EV_VENDOR:
            ++st.vendor;
            break;
        case EV_FLUSH_OCCURRED:  // a packet the controller gave up on after the flush timeout ("Coexistence")
            __atomic_fetch_add(&coexFlushes, 1, __ATOMIC_RELAXED);
            ++st.otherEvents;
            break;
        case EV_LE_META: {
            ++st.le;
            const uint8_t sub = at(2) >= 1 ? at(3) : 0;
            if (sub == LE_ADV_REPORT) {
                ++st.leAdv;
                st.leAdvReports += at(2) >= 2 ? at(4) : 0;
            } else if (sub == LE_CONN_COMPLETE || sub == LE_ENH_CONN_COMPLETE) {
                ++st.leConn;
            } else {
                ++st.leOther;
            }
            break;
        }
        default:
            ++st.otherEvents;
            break;
        }
        if (!completion)
            break;
        const uint8_t credits = status ? at(4) : at(3);
        if (credits)
            lastCredits = credits;
        const uint32_t op = status ? 5 : 4;
        const uint16_t opcode = static_cast<uint16_t>(at(op) | static_cast<unsigned>(at(op + 1)) << 8);
        if (!opcode)
            break;  // credits only
        uint16_t vendor = 0;
        bool stray = false;
        if (injectOp && opcode == injectOp) {  // our own command's answer ("Coexistence"): never the client's
            uint8_t injected = 0xff;
            if (status) {
                injected = at(3);
            } else if (at(2) >= 4) {
                injected = at(6);
            }
            uint8_t ret[16] = {};
            uint8_t retLen = 0;
            for (uint32_t i = 7; !status && i < 3u + at(2) && retLen < sizeof(ret); ++i)
                ret[retLen++] = at(i);
            const bool wasSleep = sleepInject;
            injectOp = 0;
            sleepInject = false;
            if (wasSleep) {
                onSleepCmdDone(injected ? EIO : 0);
            } else {
                onInjectComplete(injected, ret, retLen);
                if (sleepPhase == 1 && sentCount == 0u && injectOp == 0u)
                    advanceSleepOnLoop();
            }
            rxDrop = true;
            break;
        }
        if (!takePending(opcode)) {
            if ((opcode >> 10) == kOgfLe)
                vendor = takeVendor();
            stray = (vendor == 0u) && !sentOverflow;
        }
        if (sleepPhase == 1 && sentCount == 0u && injectOp == 0u)
            advanceSleepOnLoop();
        uint8_t *statusByte = nullptr;
        if (status) {
            statusByte = &at(3);
        } else if (at(2) >= 4) {
            statusByte = &at(6);
        }
        const unsigned was = statusByte ? *statusByte : 0;
        if (!stray) {
            uint8_t ret[kTraceReturn];
            uint32_t retLength = 0;
            if (!status && at(2) > 4)
                retLength = at(2) - 4u < kTraceReturn ? at(2) - 4u : kTraceReturn;
            for (uint32_t i = 0; i < retLength; ++i)
                ret[i] = at(7 + i);
            countCompletion(opcode, static_cast<uint8_t>(was));
            if (opcode == OP_READ_BUFFER_SIZE && !was && retLength >= 5)
                aclBuffers = le16(ret + 3);
#if DEVELOPMENT || DEBUG
            traceCompletion(opcode, status, static_cast<uint8_t>(was), ret, retLength);
            linkCompletion(opcode, status, static_cast<uint8_t>(was));
#endif
#if (DEVELOPMENT || DEBUG) && defined(SWITCH_BT_PROBE) && SWITCH_BT_PROBE
            switch_bt_probe_completion(opcode, vendor, status, static_cast<uint8_t>(was), ret, retLength);
#endif
        }
        if (stray) {  // not passed on (top of section)
            rxDrop = true;
            ++strayDrops;
            bool logged = false;
            for (uint32_t i = 0; i < strayOpCount && !logged; ++i)
                logged = strayOps[i] == opcode;
            if (!logged && strayOpCount < sizeof(strayOps) / sizeof(strayOps[0])) {
                strayOps[strayOpCount++] = opcode;
                IOLog("SwitchBluetooth: the controller sent a Command %s for %#06x (status 0x%02x) with no such "
                      "command of the client's outstanding; not passed on\n",
                      status ? "Status" : "Complete", opcode, was);
            }
            break;
        }
        if (!vendor)
            break;
        at(op) = static_cast<uint8_t>(vendor);
        at(op + 1) = static_cast<uint8_t>(vendor >> 8);
        if (statusByte)
            *statusByte = kUnknownCommand;
        if (!completionFixes++) {
            IOLog("SwitchBluetooth: the controller answered vendor command %#06x with a Command %s for %#06x (status "
                  "%#04x); passed on as Unknown HCI Command for %#06x\n",
                  vendor, status ? "Status" : "Complete", opcode, was, vendor);
        }
        break;
    }
    case H4_ACL: {
        if (avail < 5)
            return false;
        total = 5u + (at(3) | static_cast<uint32_t>(at(4)) << 8);
        // A Nintendo controller's Home and Capture are the console's Home button and screenshot key, and its Home
        // wakes the console (../SwitchSuspend/SwitchWake.h): the packet's start (ACL, L2CAP and HIDP headers, the
        // button bytes) is looked at once it is in the ring; the packet goes on unchanged.
        const uint32_t peek = 1u + SWITCH_WAKE_BT_PEEK < total ? 1u + SWITCH_WAKE_BT_PEEK : total;
        if (avail < peek)
            return false;
        ++st.acl;
        const uint8_t header[2] = {at(1), at(2)};
        switch_bt_link_rx(&links, switch_bt_acl_handle(header));
        uint8_t acl[SWITCH_WAKE_BT_PEEK];
        for (uint32_t i = 1; i < peek; ++i)
            acl[i - 1] = at(i);
        switch_wake_bt_acl(acl, peek - 1);
        break;
    }
    case H4_SCO:
        if (avail < 4)
            return false;
        total = 4u + at(3);
        ++st.sco;
        break;
    default:
        framingLost = true;
        return true;  // not H4: pass everything on as it comes
    }
    rxPacketLeft = total;
    return true;
}

// Client thread (ctlSend): one whole command of the client's, `size` bytes from its H4 type byte, in a buffer of ours.
void SwitchBluetooth::signalDeliver()
{
    if (irq) {
        actionDue = true;
        irq->signalInterrupt();
    }
}

void SwitchBluetooth::finishInjectResult(const switch_bt_hci_done &done)
{
#if (DEVELOPMENT || DEBUG) && defined(SWITCH_BT_PROBE) && SWITCH_BT_PROBE
    if (done.apcf_probe)
        switch_bt_probe_injected(&done.apcf_probe_cmd, done.apcf_probe_status, done.apcf_probe_ret,
                                 done.apcf_probe_ret_len);
#endif
    if (done.apcf_failed) {
        const char *what = "refused";
        if (done.apcf_failure.status == SWITCH_LE_SEND_BUSY) {
            what = "not issued: a command before it was never answered";
        } else if (done.apcf_failure.status == SWITCH_LE_SEND_NOT_SENT) {
            what = "not taken by the UART";
        } else if (done.apcf_failure.status == SWITCH_LE_SEND_NO_ANSWER) {
            what = "not answered in time";
        }
        const switch_le_command &c = done.apcf_failure.command;
        IOLog("SwitchBluetooth: APCF %04x/%02x action %u %s (%#04x): bluetoothd answered %#04x, LE adverts filter in "
              "the host until the next bring-up\n",
              c.opcode, c.params[0], c.length > 1 ? c.params[1] : 0u, what, done.apcf_failure.status,
              done.answer_status);
        __atomic_store_n(&leApcf, false, __ATOMIC_RELAXED);
    }
    if (done.send_answer) {
        if (answer(done.answer_opcode, done.answer_status, done.answer_sub))
            signalDeliver();
    }
    if (done.coex_scan_applied) {
        memcpy(appliedLeScan, done.coex_scan_params, done.coex_scan_len);
        haveAppliedLeScan = true;
        coexCommand(SWITCH_COEX_OP_LE_SCAN_PARAMS, done.coex_scan_params, done.coex_scan_len);
    }
    if (done.afh_withdrawn) {
        afhSet = false;
        os_log(OS_LOG_DEFAULT,
               "SwitchBluetooth: coex: AFH host classification withdrawn (Wi-Fi %u MHz): %u "
               "channels usable, status %#04x",
               done.afh_want_mhz, done.afh_usable, done.afh_status);
    }
    if (done.afh_reads_done) {
        char text[200];
        size_t at = 0;
        text[0] = 0;
        for (unsigned i = 0; i < done.afh_handle_count && at < sizeof(text); ++i) {
            const switch_bt_afh_read_res &r = done.afh_reads[i];
            int k = 0;
            if (r.status || r.ret_len < 13) {
                k = snprintf(text + at, sizeof(text) - at, "%s%04x status %#04x", i ? ", " : "", r.handle, r.status);
            } else {
                unsigned inside = 0;
                const unsigned used = switch_coex_afh_used(r.ret + 3, done.afh_first, done.afh_last, &inside);
                k = snprintf(text + at, sizeof(text) - at, "%s%04x AFH %s, %u channels (%u in Wi-Fi's)", i ? ", " : "",
                             r.handle, r.ret[2] ? "on" : "off", used, inside);
            }
            at += k > 0 ? static_cast<size_t>(k) : 0;
        }
        bool startSet = false;
        const bool alreadySet = afhSet;
        afhCheckAt = 0;
        if (done.afh_on_wifi && !afhSet && !afhRefused && afhMhz == done.afh_mhz) {
            uint8_t map[10];
            unsigned first = 0;
            unsigned last = 0;
            const unsigned usable = switch_coex_afh_map(afhMhz, map, &first, &last);
            switch_bt_hci_seq_start_afh_set(&hciSeq, afhMhz, map, first, last, usable);
            startSet = true;
        }
        os_log(OS_LOG_DEFAULT, "SwitchBluetooth: coex: AFH maps with Wi-Fi at %u MHz (Bluetooth channels %u-%u)%s: %s",
               done.afh_mhz, done.afh_first, done.afh_last, alreadySet ? ", our classification set" : "", text);
        if (startSet)
            pumpTx();
    }
    if (done.afh_set_done) {
        if (done.afh_status) {
            afhRefused = true;
            IOLog("SwitchBluetooth: coex: AFH host channel classification refused (status %#04x)\n", done.afh_status);
        } else {
            uint64_t settle = 0;
            nanoseconds_to_absolutetime(5000000000ULL, &settle);
            const uint64_t nextCheck = mach_absolute_time() + settle;
            afhSet = true;
            afhCheckAt = nextCheck;
            scheduleCoex(nextCheck);
            os_log(OS_LOG_DEFAULT,
                   "SwitchBluetooth: coex: AFH host channel classification set: channels %u-%u bad (Wi-Fi %u "
                   "MHz), %u usable",
                   done.afh_first, done.afh_last, done.afh_mhz, done.afh_usable);
        }
    }
}

void SwitchBluetooth::onInjectComplete(uint8_t status, const uint8_t *ret, uint8_t retLength)
{
    injectTimer->cancelTimeout();
    switch_bt_hci_done done = {};
    switch_bt_hci_seq_complete(&hciSeq, &leFilter, status, ret, retLength, &done);
    finishInjectResult(done);
    pumpTx();
}

void SwitchBluetooth::injectTimerFired(OSObject *owner, IOTimerEventSource *)
{
    auto *self = static_cast<SwitchBluetooth *>(owner);
    if (!self->hciSeq.active || self->hciSeq.seq != self->injectTimerSeq)
        return;
    if (!self->sleepInject && self->injectOp == self->hciSeq.opcode)
        self->injectOp = 0;
    switch_bt_hci_done done = {};
    switch_bt_hci_seq_complete(&self->hciSeq, &self->leFilter, SWITCH_LE_SEND_NO_ANSWER, nullptr, 0, &done);
    if (self->sleepPhase == 1 && self->sentCount == 0u && self->injectOp == 0u)
        self->advanceSleepOnLoop();
    self->finishInjectResult(done);
    self->pumpTx();
}

void SwitchBluetooth::pumpTx()
{
    bool kicked = false;
    if (!txPaused && mode == kClient && client != 0 && chipOn) {
        const bool sentActive = sentCount != 0u;
        bool injActive = injectOp != 0u;
        const bool atBoundary = txFrame.state == 0u && !framingLost;
        if (!sentActive && !injActive && atBoundary && !hciSeq.active && switch_bt_hci_seq_has_work(&hciSeq)) {
            switch_le_command c = {};
            const uint32_t need = 4u + sizeof(c.params);
            bool room = tx.space() >= need;
            if (!room) {
                __atomic_store_n(&txWanted, true, __ATOMIC_SEQ_CST);
                room = tx.space() >= need;
            }
            if (room && switch_bt_hci_seq_next(&hciSeq, &c)) {
                uint8_t packet[4 + sizeof(c.params)];
                packet[0] = H4_COMMAND;
                packet[1] = static_cast<uint8_t>(c.opcode);
                packet[2] = static_cast<uint8_t>(c.opcode >> 8);
                packet[3] = c.length;
                if (c.length)
                    memcpy(packet + 4, c.params, c.length);
                const uint32_t total = 4u + c.length;
                injectOp = c.opcode;
                sleepInject = false;
                uint32_t head = tx.head;
                for (uint32_t i = 0; i < total; ++i)
                    tx.data[head++ & (kRingBytes - 1)] = packet[i];
                __atomic_store_n(&tx.head, head, __ATOMIC_RELEASE);
                injActive = true;
                kicked = true;
                injectTimerSeq = hciSeq.seq;
                injectTimer->setTimeoutMS(kInjectMs);
            }
        }
        while (const switch_bt_tx_item *item = switch_bt_tx_queue_peek(&clientTx)) {
            if (item->is_cmd && injActive)
                break;
            const uint32_t len = item->length;
            if (tx.space() < len) {
                __atomic_store_n(&txWanted, true, __ATOMIC_SEQ_CST);
                if (tx.space() < len)
                    break;
            }
            if (item->is_cmd)
                noteCommand(item->opcode);
            uint32_t head = tx.head;
            const uint32_t mask = clientTx.capacity - 1u;
            uint32_t src = clientTx.byte_tail;
            for (uint32_t i = 0; i < len; ++i)
                tx.data[head++ & (kRingBytes - 1)] = clientTx.data[src++ & mask];
            __atomic_store_n(&tx.head, head, __ATOMIC_RELEASE);
            switch_bt_tx_queue_pop(&clientTx);
            kicked = true;
        }
        if (switch_bt_tx_queue_empty(&clientTx) && (!switch_bt_hci_seq_has_work(&hciSeq) || injActive))
            txWanted = false;
    }
    if (kicked) {
        kickTx();
        scheduleBtWakeRelease();
    }
}

// Answered here (answerHere), or queued after fixAdvertising; traced and counted either way (BLE section).
errno_t SwitchBluetooth::clientCommand(uint8_t *packet, size_t size)
{
    const uint16_t opcode = le16(packet + 1);
    uint8_t *const params = packet + 4;
    const uint8_t length = packet[3];
#if (DEVELOPMENT || DEBUG) && defined(SWITCH_BT_PROBE) && SWITCH_BT_PROBE
    const switch_bt_probe_command issued = switch_bt_probe_issue(&hciProbe, opcode, params, length);
#endif
    ++st.commands;
    if ((opcode >> 10) == kOgfLe)
        ++st.leCommands;
    if ((opcode >> 10) == kOgfVendor)
        ++st.vendorCommands;
    const bool fwOffload = __atomic_load_n(&fwOffloadActive, __ATOMIC_RELAXED);
    if (opcode == OP_LE_SET_SCAN_ENABLE && length) {
        if (params[0])
            ++st.scanOn;
        else
            ++st.scanOff;
        if (length >= 2)
            leScanFilterDup = params[1];
        leScanning = params[0] != 0;
        if (!fwOffload)
            switch_le_filter_scan_enable(&leFilter, params, length);
    }
    if (opcode == OP_RESET) {
        injectTimer->cancelTimeout();
        switch_bt_hci_seq_reset(&hciSeq);
        leFilter.programmedCount = 0;  // which APCF filters a reset controller keeps is not known
        rawLeScanLen = 0;
        leScanFilterDup = 0;
        haveRawLeScan = haveAppliedLeScan = false;
        afhMhz = 0;
        afhCheckAt = 0;
        afhLinks = 0;
        afhSet = false;
        if (!sleepInject)
            injectOp = 0;
    }
    if (!fwOffload && answerHere(opcode, params, length)) {
#if DEVELOPMENT || DEBUG
        traceCommand(opcode, params, length, true);
#endif
#if (DEVELOPMENT || DEBUG) && defined(SWITCH_BT_PROBE) && SWITCH_BT_PROBE
        const bool haveAnswer = answerHead != answerTail;
        uint8_t lastAnswer[8] = {};
        if (haveAnswer)
            memcpy(lastAnswer, answers[(answerHead - 1u) % (sizeof(answers) / sizeof(answers[0]))], sizeof(lastAnswer));
        if (haveAnswer)
            switch_bt_probe_answered(&issued, lastAnswer);
#endif
        return 0;
    }
    if (!fwOffload && fixAdvertising(opcode, params, length))
        ++st.advFixed;
    if (opcode == SWITCH_COEX_OP_LE_SCAN_PARAMS && length >= 5 && length <= sizeof(rawLeScan)) {
        const unsigned clamp = switch_coex_le_scan_clamp_mode(swlan_awdl_active() != 0, swlan_awdl_infra_freq());
        memcpy(rawLeScan, params, length);
        rawLeScanLen = length;
        haveRawLeScan = true;
        switch_coex_le_scan_shape_mode(clamp, opcode, params, length);
        memcpy(appliedLeScan, params, length);
        haveAppliedLeScan = true;
    } else if (opcode == SWITCH_COEX_OP_LE_EXT_SCAN_PARAMS) {
        const unsigned clamp = switch_coex_le_scan_clamp_mode(swlan_awdl_active() != 0, swlan_awdl_infra_freq());
        switch_coex_le_scan_shape_mode(clamp, opcode, params, length);
    }
    if (opcode == OP_ACCEPT_CONNECTION && acceptAsCentral(params, length))
        ++st.central;
    if (opcode == OP_LINK_KEY_REPLY && patchRailLinkKey(params, length)) {
#if DEVELOPMENT || DEBUG
        char a[18];
        switch_bt_format_addr(a, params);
        os_log(OS_LOG_DEFAULT, "SwitchBluetooth: substituted current rail link key for %s", a);
#endif
    }
#if DEVELOPMENT || DEBUG
    traceCommand(opcode, params, length, false);
    linkCommand(opcode, params, length);
#endif
#if (DEVELOPMENT || DEBUG) && defined(SWITCH_BT_PROBE) && SWITCH_BT_PROBE
    switch_bt_probe_forwarded(&issued, params);
#endif
    coexCommand(opcode, params, length);
    if (opcode != OP_RESET) {
        const uint16_t infra = swlan_awdl_infra_freq();
        const uint16_t want = infra >= 2412 && infra <= 2484 ? infra : 0;
        const bool due = want != afhMhz || (afhCheckAt && mach_absolute_time() >= afhCheckAt);
        if (due)
            scheduleCoex();
    }
    const bool queued = switch_bt_tx_queue_push(&clientTx, packet, size, true, opcode);
    return queued ? 0 : ENOBUFS;
}

// Work loop: true when the command is answered here, not sent (BLE section): a filtering command
// switch_le_filter_take translates (programmed asynchronously by hciSeq), or 0xFCE9 with a sub-operation in
// kRefusedLeMeta, with Unknown HCI Command.
bool SwitchBluetooth::answerHere(uint16_t opcode, const uint8_t *params, uint8_t length)
{
    const uint32_t queued = answerHead - answerTail;
    if (!length || framingLost || queued >= sizeof(answers) / sizeof(answers[0]))
        return false;
    uint8_t sub = 0;
    bool tookFilter = false;
    switch_bt_hci_done immediate = {};
    if (!hciSeq.apcf_pending && switch_le_filter_take(&leFilter, opcode, params, length, &sub))
        tookFilter = switch_bt_hci_seq_start_apcf(&hciSeq, &leFilter, opcode, sub, &immediate);
    if (tookFilter) {
        if (immediate.send_answer) {
            if (answer(immediate.answer_opcode, immediate.answer_status, immediate.answer_sub))
                signalDeliver();
        } else {
            pumpTx();
        }
        return true;
    }
    if (opcode != OP_BCM_LE_META)
        return false;
    bool refused = false;
    for (const uint8_t refusedSub : kRefusedLeMeta)
        refused |= params[0] == refusedSub;
    if (!refused)
        return false;
    switch_refusal_k(switch_refusal_key_with(switch_refusal_key("bluetooth", "le-meta"), params[0]), "bluetooth",
                     "le-meta", "0xFCE9 sub-operation %#x refused: %s", params[0],
                     leFilter.apcf ? "not expressible in APCF" : "no APCF in use, adverts filter in the host");
    if (!answer(opcode, kUnknownCommand, -1))
        return false;
    signalDeliver();
    return true;
}

bool SwitchBluetooth::answer(uint16_t opcode, uint8_t status, int sub)
{
    const bool room = answerHead - answerTail < sizeof(answers) / sizeof(answers[0]);
    if (room) {
        uint8_t *const e = answers[answerHead++ % (sizeof(answers) / sizeof(answers[0]))];
        e[0] = H4_EVENT;
        e[1] = EV_COMMAND_COMPLETE;
        e[2] = sub < 0 ? 4 : 5;  // credits, opcode, status[, sub-operation]
        e[3] = lastCredits ? lastCredits : 1;
        e[4] = static_cast<uint8_t>(opcode);
        e[5] = static_cast<uint8_t>(opcode >> 8);
        e[6] = status;
        e[7] = static_cast<uint8_t>(sub);
        ++st.answered;
    }
    return room;
}

// Work loop, client mode, at a packet boundary of the controller's stream: the completions answerHere made, passed on.
// False while the client's socket has no room for the next (ctlRcvd brings deliver() back).
bool SwitchBluetooth::passAnswers()
{
    constexpr uint32_t kSlots = sizeof(answers) / sizeof(answers[0]);
    while (answerHead != answerTail) {
        const uint8_t *const e = answers[answerTail % kSlots];
        const size_t length = 3u + e[2];
        if (!clientRoom(length))
            return false;
        if (ctl_enqueuedata(control, client, const_cast<uint8_t *>(e), length, 0) != 0)
            dropped += length;
        ++answerTail;
    }
    return true;
}

// Client thread: a scannable or non-connectable advertising interval below what a controller older than Core 5.0
// takes, raised to it (BLE section); 0xFD4A {instance, min, max, type, ...} and 0x2006 {min, max, type, ...}. True if
// it changed the command.
bool SwitchBluetooth::fixAdvertising(uint16_t opcode, uint8_t *params, uint8_t length)
{
    uint8_t *interval = nullptr;
    uint8_t type = 0;
    if (opcode == OP_BCM_MULTI_ADV_PARAMS && length >= 6) {
        interval = params + 1;
        type = params[5];
    } else if (opcode == OP_LE_SET_ADV_PARAMS && length >= 5) {
        interval = params;
        type = params[4];
    } else {
        return false;
    }
    const uint8_t version = __atomic_load_n(&hciVersion, __ATOMIC_RELAXED);
    if (!version || version >= kHciVersion50 || (type != 2 && type != 3))
        return false;  // ADV_SCAN_IND, ADV_NONCONN_IND
    const uint16_t min = le16(interval);
    const uint16_t max = le16(interval + 2);
    if (min >= kAdvIntervalMinNonConnectable)
        return false;
    const uint16_t newMax = max < kAdvIntervalMinNonConnectable ? kAdvIntervalMinNonConnectable : max;
    interval[0] = static_cast<uint8_t>(kAdvIntervalMinNonConnectable);
    interval[1] = static_cast<uint8_t>(kAdvIntervalMinNonConnectable >> 8);
    interval[2] = static_cast<uint8_t>(newMax);
    interval[3] = static_cast<uint8_t>(newMax >> 8);
    switch_refusal("bluetooth", "adv-interval",
                   "%s advertising interval %u-%u (%u ms) raised to %u-%u (%#06x): this controller (HCI version %u, "
                   "older than 5.0) refuses it below 100 ms",
                   type == 3 ? "non-connectable" : "scannable", min, max, min * 5 / 8, kAdvIntervalMinNonConnectable,
                   newMax, opcode, version);
    return true;
}

#if DEVELOPMENT || DEBUG
namespace {
void hex(char *out, size_t size, const uint8_t *bytes, uint32_t count)
{
    size_t at = 0;
    out[0] = 0;
    for (uint32_t i = 0; i < count && at + 3 < size; ++i)
        at += static_cast<size_t>(snprintf(out + at, size - at, "%02x", bytes[i]));
}
}
#endif

#if DEVELOPMENT || DEBUG
void SwitchBluetooth::traceCommand(uint16_t opcode, const uint8_t *params, uint8_t length, bool answered)
{
    const uint16_t ogf = opcode >> 10;
    bool setup = false;  // the controller settings that shape every link (Links), and what it reports of itself
    for (const uint16_t op : kTracedSetup)
        setup |= opcode == op;
    if (ogf != kOgfLe && ogf != kOgfVendor && opcode != OP_SET_EVENT_MASK && opcode != OP_SET_EVENT_MASK_2 &&
        opcode != OP_WRITE_LE_HOST_SUPPORT && !setup)
        return;
    const uint8_t sub = opcode == OP_BCM_LE_META && length ? params[0] : 0;
    uint32_t i = 0;
    while (i < tracedCount && (traced[i].opcode != opcode || traced[i].sub != sub))
        ++i;
    if (i != tracedCount || tracedCount >= kTraceEntries)
        return;
    Traced &t = traced[tracedCount++];
    t.opcode = opcode;
    t.sub = sub;
    t.length = length;
    memcpy(t.params, params, length < kTraceParams ? length : kTraceParams);
    t.state = answered ? 2 : 1;
    if (!answered)
        return;
    char p[2 * kTraceParams + 1];
    hex(p, sizeof(p), t.params, t.length < kTraceParams ? t.length : kTraceParams);
    os_log(OS_LOG_DEFAULT, "SwitchBluetooth: HCI %04x/%02x %u bytes [%s] -> answered here", opcode, sub, t.length, p);
}
#endif

#if DEVELOPMENT || DEBUG
void SwitchBluetooth::traceCompletion(uint16_t opcode, bool status, uint8_t result, const uint8_t *ret,
                                      uint32_t retLength)
{
    for (uint32_t i = 0; i < tracedCount; ++i) {
        if (traced[i].opcode != opcode || traced[i].state != 1)
            continue;
        traced[i].state = 2;
        char p[2 * kTraceParams + 1];
        char r[2 * kTraceReturn + 1];
        hex(p, sizeof(p), traced[i].params, traced[i].length < kTraceParams ? traced[i].length : kTraceParams);
        hex(r, sizeof(r), ret, retLength);
        os_log(OS_LOG_DEFAULT, "SwitchBluetooth: HCI %04x/%02x %u bytes [%s] -> Command %s, status %#04x [%s]", opcode,
               traced[i].sub, traced[i].length, p, status ? "Status" : "Complete", result, r);
        return;
    }
}
#endif

void SwitchBluetooth::coexCommand(uint16_t opcode, const uint8_t *params, uint8_t length)
{
    const unsigned changed = switch_coex_bt_command(&coex, opcode, params, length);
    if (!(changed & (static_cast<unsigned>(SWITCH_COEX_LE_PARAMS) | SWITCH_COEX_CLASSIC_SCAN | SWITCH_COEX_PRIORITY)))
        return;
    char text[160];
    switch_coex_describe(&coex, text, sizeof(text));
    os_log(OS_LOG_DEFAULT, "SwitchBluetooth: coex: %s", text);
}

// Any thread: the state above and the ACL links ("3 ACL, 1 active: 000b"), false without a client.
bool SwitchBluetooth::coexSnapshot(switch_coex_bt *out, char *linksText, size_t size)
{
    bool ok = false;
    uint16_t active[SWITCH_BT_LINKS];
    unsigned acl = 0;
    unsigned le = 0;
    unsigned activeCount = 0;
    uint32_t held = 0;
    uint16_t heldBy = 0;
    uint32_t flushed = 0;
    onLoop([&] {
        if (mode != kClient)
            return;
        ok = true;
        *out = coex;
        for (switch_bt_link &l : links.link) {
            if (l.kind == SWITCH_BT_LINK_LE)
                ++le;
            if (l.kind == SWITCH_BT_LINK_FREE)
                continue;
            if (l.window > held) {
                held = l.window;
                heldBy = l.handle;
            }
            l.window = l.tx - l.done;
            if (l.kind != SWITCH_BT_LINK_ACL)
                continue;
            ++acl;
            if (l.mode == 0)
                active[activeCount++] = l.handle;
        }
        const uint32_t flushes = __atomic_load_n(&coexFlushes, __ATOMIC_RELAXED);
        flushed = flushes - coexFlushesSeen;
        coexFlushesSeen = flushes;
    });
    if (!ok)
        return false;
    if (!size)
        return true;
    int n = snprintf(linksText, size, "%u ACL", acl);
    size_t at = n > 0 ? static_cast<size_t>(n) : 0;
    if (at < size && le) {
        n = snprintf(linksText + at, size - at, ", %u LE", le);
        at += n > 0 ? static_cast<size_t>(n) : 0;
    }
    for (unsigned i = 0; i < activeCount && at < size; ++i) {
        n = snprintf(linksText + at, size - at, "%s%04x", i ? " " : ", active ", active[i]);
        at += n > 0 ? static_cast<size_t>(n) : 0;
    }
    if (at < size && held) {
        n = snprintf(linksText + at, size - at, ", held at most %u of %u (%04x)", held, aclBuffers, heldBy);
        at += n > 0 ? static_cast<size_t>(n) : 0;
    }
    if (at < size && flushed)
        snprintf(linksText + at, size - at, ", %u flushed", flushed);
    return true;
}

void SwitchBluetooth::scheduleCoex(uint64_t deadline)
{
    if (!coexTimer)
        return;
    if (deadline) {
        const uint64_t now = mach_absolute_time();
        if (deadline > now) {
            uint64_t ns = 0;
            absolutetime_to_nanoseconds(deadline - now, &ns);
            coexTimer->setTimeoutUS(static_cast<uint32_t>(ns / 1000u));
            return;
        }
    }
    coexTimer->setTimeoutUS(0);
}

void SwitchBluetooth::coexTimerFired(OSObject *owner, IOTimerEventSource *)
{
    static_cast<SwitchBluetooth *>(owner)->coexSync();
}

void SwitchBluetooth::coexSync()
{
    if (asleep || mode != kClient || client == 0 || state != kReady || !chipOn || framingLost)
        return;
    const uint16_t infra = swlan_awdl_infra_freq();
    const uint16_t want = infra >= 2412 && infra <= 2484 ? infra : 0;
    uint16_t handles[SWITCH_BT_AFH_MAX_HANDLES];
    unsigned count = 0;
    unsigned acl = 0;
    for (const switch_bt_link &l : links.link) {
        if (l.kind != SWITCH_BT_LINK_ACL)
            continue;
        ++acl;
        if (count < SWITCH_BT_AFH_MAX_HANDLES)
            handles[count++] = l.handle;
    }
    uint64_t settle = 0;
    nanoseconds_to_absolutetime(5000000000ULL, &settle);
    uint64_t nextDeadline = 0;
    bool queued = false;
    if (!txPaused) {
        if (haveRawLeScan && rawLeScanLen >= 5 && rawLeScanLen <= sizeof(rawLeScan)) {
            uint8_t target[sizeof(rawLeScan)];
            memcpy(target, rawLeScan, rawLeScanLen);
            switch_coex_le_scan_shape_mode(switch_coex_le_scan_clamp_mode(swlan_awdl_active() != 0, infra),
                                           SWITCH_COEX_OP_LE_SCAN_PARAMS, target, rawLeScanLen);
            if (!haveAppliedLeScan || memcmp(target, appliedLeScan, rawLeScanLen) != 0) {
                switch_bt_hci_seq_start_coex_scan(&hciSeq, leScanning, leScanFilterDup, target, rawLeScanLen);
                queued = true;
            }
        }
        if (hciSeq.afh_phase == SWITCH_BT_AFH_IDLE) {
            if (want != afhMhz || acl != afhLinks) {
                if (want != afhMhz && afhSet && !afhRefused) {
                    uint8_t map[10];
                    const unsigned usable = switch_coex_afh_map(want, map, nullptr, nullptr);
                    switch_bt_hci_seq_start_afh_withdraw(&hciSeq, want, map, usable);
                    queued = true;
                }
                afhMhz = want;
                afhLinks = acl;
                afhCheckAt = want && acl ? mach_absolute_time() + settle : 0;
                nextDeadline = afhCheckAt;
            } else if (afhCheckAt) {
                const uint64_t now = mach_absolute_time();
                if (now < afhCheckAt) {
                    nextDeadline = afhCheckAt;
                } else if (count) {
                    uint8_t map[10];
                    unsigned first = 0;
                    unsigned last = 0;
                    const unsigned usable = switch_coex_afh_map(afhMhz, map, &first, &last);
                    switch_bt_hci_seq_start_afh_read(&hciSeq, afhMhz, map, first, last, usable, handles, count);
                    queued = true;
                } else {
                    afhCheckAt = 0;
                }
            }
        }
    }
    if (nextDeadline)
        scheduleCoex(nextDeadline);
    if (queued)
        pumpTx();
}

void SwitchBluetooth::awdlActiveChanged()
{
    __atomic_store_n(&coexDirty, true, __ATOMIC_RELEASE);
    signalDeliver();
}

extern "C" bool switch_bluetooth_coex(struct switch_coex_bt *state, char *links, size_t size)
{
    SwitchBluetooth *self = gDriver;
    if (size)
        links[0] = 0;
    return (self != nullptr) && self->coexSnapshot(state, links, size);
}

extern "C" void switch_bluetooth_awdl_changed(void)
{
    SwitchBluetooth *self = __atomic_load_n(&gDriver, __ATOMIC_ACQUIRE);
    if (self)
        self->awdlActiveChanged();
}

// ---- Links -------------------------------------------------------------------------------------------------------
//
// What every connection does, for a controller that holds several at once (two Joy-Cons and AirPods: two classic HID
// links in sniff and an A2DP one). The table (SwitchBluetoothLinks.h, cmdLock) follows each connection handle from its
// Connection Complete to its Disconnection Complete: the ACL packets each way, the controller's completions for them
// (the credit accounting bluetoothd does across all links from Read Buffer Size's total), the most ever outstanding, the
// role and sniff mode; the stats line carries it. The link trace (os_log, kLinkTraceLines a boot) logs every command
// that makes, accepts, secures, shapes or ends a link, with its Command Status or Complete, and every link event:
// connection request and complete, role and mode changes, link key and IO capability requests, authentication,
// encryption, disconnection (with the link's counts), max slots, supervision timeout, Hardware Error and Data Buffer
// Overflow. A Link Key Request Reply is logged without its key.

#if DEVELOPMENT || DEBUG
// Any thread: one link trace line ("->" to the controller, "<-" from it), with a closed link's counts; the last line of
// the budget says the rest are not logged.
void SwitchBluetooth::linkLog(const char *direction, const char *line, const switch_bt_link *last)
{
    const uint32_t n = __atomic_fetch_add(&linkLines, 1, __ATOMIC_RELAXED);
    if (n > kLinkTraceLines)
        return;
    if (n == kLinkTraceLines) {
        os_log(OS_LOG_DEFAULT, "SwitchBluetooth: link trace: %u lines this boot, no more", kLinkTraceLines);
        return;
    }
    if (last) {
        os_log(OS_LOG_DEFAULT, "SwitchBluetooth: link %s %s: rx %u tx %u done %u outstanding %u peak %u", direction,
               line, last->rx, last->tx, last->done, last->tx - last->done, last->peak);
    } else {
        os_log(OS_LOG_DEFAULT, "SwitchBluetooth: link %s %s", direction, line);
    }
}
#endif

#if DEVELOPMENT || DEBUG
// Client thread (clientCommand): a link command on its way to the controller.
void SwitchBluetooth::linkCommand(uint16_t opcode, const uint8_t *params, uint8_t length)
{
    if (!switch_bt_link_command_name(opcode))
        return;
    char line[160];
    switch_bt_describe_command(line, sizeof(line), opcode, params, length);
    linkLog("->", line);
}
#endif

#if DEVELOPMENT || DEBUG
// Work loop (frameRx): the Command Status or Complete of a link command.
void SwitchBluetooth::linkCompletion(uint16_t opcode, bool status, uint8_t result)
{
    const char *name = switch_bt_link_command_name(opcode);
    if (!name)
        return;
    char line[96];
    snprintf(line, sizeof(line), "Command %s for %s: 0x%02x", status ? "Status" : "Complete", name, result);
    linkLog("<-", line);
}
#endif

// Work loop (frameRx): a whole link event at the ring's tail (`length` parameter bytes after its 3-byte H4 header),
// into the table and the trace. Number Of Completed Packets is only counted.
void SwitchBluetooth::linkEvent(uint8_t code, uint32_t length)
{
    uint8_t *const p = linkParams;
    const uint32_t tail = rx.tail;
    for (uint32_t i = 0; i < length; ++i)
        p[i] = rx.data[(tail + 3 + i) & (kRingBytes - 1)];
    switch_bt_link closed = {};
    bool wasOpen = false;
    switch (code) {
    case SWITCH_BT_EV_NUM_COMPLETED:
        (void)switch_bt_links_completed(&links, p, length);
        break;
    case SWITCH_BT_EV_CONNECTION_REQUEST:
        if (length >= 10) {
            switch_bt_request_note(&requests, p,
                                   p[6] | static_cast<uint32_t>(p[7]) << 8 | static_cast<uint32_t>(p[8]) << 16);
        }
        break;
    case SWITCH_BT_EV_CONNECTION_COMPLETE:
        if (length >= 11 && !p[0]) {
            (void)switch_bt_link_open(&links, switch_bt_le16(p + 1), SWITCH_BT_LINK_ACL, p + 3,
                                      memcmp(p + 3, roleAddr, 6) ? static_cast<uint8_t>(SWITCH_BT_ROLE_UNKNOWN) : role);
        }
        break;
    case SWITCH_BT_EV_LE_META:
        if (length >= 19 && !p[1]) {
            (void)switch_bt_link_open(&links, static_cast<uint16_t>(switch_bt_le16(p + 2) & 0x0fffu), SWITCH_BT_LINK_LE,
                                      p + 6, p[4]);
        }
        break;
    case SWITCH_BT_EV_DISCONNECTION_COMPLETE:
        if (length >= 4 && !p[0])
            wasOpen = switch_bt_link_close(&links, switch_bt_le16(p + 1), &closed);
        if (length >= 4 && !p[0])
            switch_wake_bt_gone(switch_bt_le16(p + 1));  // its controller's buttons go
        ++disconnects;
        if (sleepPhase == 3 && disconnects - sleepDiscBefore >= sleepAsked)
            advanceSleepOnLoop();
        break;
    case SWITCH_BT_EV_ROLE_CHANGE:
        if (length >= 8 && !p[0]) {
            memcpy(roleAddr, p + 1, 6);
            role = p[7];
            for (switch_bt_link &l : links.link) {
                if (l.kind != SWITCH_BT_LINK_FREE && !memcmp(l.addr, p + 1, 6))
                    l.role = p[7];
            }
        }
        break;
    case SWITCH_BT_EV_MODE_CHANGE: {
        switch_bt_link *l = length >= 6 && !p[0] ? switch_bt_link_find(&links, switch_bt_le16(p + 1)) : nullptr;
        if (l) {
            l->mode = p[3];
            l->interval = switch_bt_le16(p + 4);
        }
        break;
    }
    case SWITCH_BT_EV_ENCRYPTION_CHANGE: {
        switch_bt_link *l = length >= 4 && !p[0] ? switch_bt_link_find(&links, switch_bt_le16(p + 1)) : nullptr;
        if (l)
            l->encrypted = p[3];
        break;
    }
    case SWITCH_BT_EV_LINK_KEY_NOTIFICATION:
        if (length >= 23)
            clearRailLinkKey(p);
        break;
    default:
        break;
    }
    unsigned linkCount = 0;
    const bool linksMayChange = code == SWITCH_BT_EV_CONNECTION_COMPLETE || code == SWITCH_BT_EV_LE_META ||
                                code == SWITCH_BT_EV_DISCONNECTION_COMPLETE;
    if (linksMayChange) {
        for (const switch_bt_link &l : links.link)
            linkCount += static_cast<unsigned int>(l.kind != SWITCH_BT_LINK_FREE);
    }
    if (linksMayChange) {
        switch_wlan_bt_links(linkCount);  // the Wi-Fi coexistence mode follows ("Coexistence")
        if (code == SWITCH_BT_EV_CONNECTION_COMPLETE || code == SWITCH_BT_EV_DISCONNECTION_COMPLETE)
            scheduleCoex();
    }
#if DEVELOPMENT || DEBUG
    if (code == SWITCH_BT_EV_NUM_COMPLETED)
        return;
    switch_bt_describe_event(linkText, sizeof(linkText), code, p, length);
    linkLog("<-", linkText, wasOpen ? &closed : nullptr);
#else
    (void)wasOpen;
#endif
}

bool SwitchBluetooth::acceptAsCentral(uint8_t *params, uint8_t length)
{
    uint32_t cod = 0;
    const bool changed = switch_bt_accept_as_central(&requests, params, length, &cod);
    if (changed && !centralLogged) {
        centralLogged = true;
        char a[18];
        switch_bt_format_addr(a, params);
        IOLog(
            "SwitchBluetooth: gamepad %s (class %#08x) accepted as central, so the controller switches roles while it "
            "connects instead of the gamepad after it\n",
            a, cod);
    }
    return changed;
}

// Work loop: a completion with a non-zero status, counted by opcode and status for the stats line.
void SwitchBluetooth::countCompletion(uint16_t opcode, uint8_t result)
{
    if (!result)
        return;
    Failed *slot = nullptr;
    for (Failed &f : failed) {
        if (f.count && f.opcode == opcode && f.status == result) {
            slot = &f;
            break;
        }
        if (!f.count && !slot)
            slot = &f;
    }
    if (!slot)
        return;  // eight kinds already; the stats line shows those
    if (!slot->count) {
        slot->opcode = opcode;
        slot->status = result;
    }
    ++slot->count;
}

#if DEVELOPMENT || DEBUG
// Work loop, client mode: one line for what changed since the last, at most every kStatsMs and only when something
// did (force: whatever the time, as the client goes). os_log only, never the console.
void SwitchBluetooth::logStats(bool force)
{
    const uint64_t now = mach_absolute_time();
    if (!force && now - statsAt < statsWindow)
        return;
    Stats n = st;
    n.commands = __atomic_load_n(&st.commands, __ATOMIC_RELAXED);
    n.leCommands = __atomic_load_n(&st.leCommands, __ATOMIC_RELAXED);
    n.vendorCommands = __atomic_load_n(&st.vendorCommands, __ATOMIC_RELAXED);
    n.answered = __atomic_load_n(&st.answered, __ATOMIC_RELAXED);
    n.advFixed = __atomic_load_n(&st.advFixed, __ATOMIC_RELAXED);
    n.scanOn = __atomic_load_n(&st.scanOn, __ATOMIC_RELAXED);
    n.scanOff = __atomic_load_n(&st.scanOff, __ATOMIC_RELAXED);
    n.central = __atomic_load_n(&st.central, __ATOMIC_RELAXED);
    const uint32_t irqsNow = irqs;
    const uint32_t rxNow = rxBytes;
    const uint32_t txNow = txBytes;
    const uint32_t rxDmaBytesNow = rxDmaBytes;
    const uint32_t rxDmaTransfersNow = rxDmaTransfers;
    const uint32_t rxDmaEndsNow = rxDmaEnds;
    const uint32_t rxDmaIdleTakesNow = rxDmaIdleTakes;
    const uint32_t txDmaRunsNow = txDmaRuns;
    const uint64_t isrTicksNow = __atomic_load_n(&isrTicks, __ATOMIC_RELAXED);
    const Stats &o = stLogged;
    if (n.events == o.events && n.acl == o.acl && n.sco == o.sco && n.commands == o.commands &&
        n.answered == o.answered) {
        statsAt = now;
        return;
    }
    // r16-idle: a window of routine LE scanning only (advertising reports, the LE commands that turn the scan on and
    // off, and their completions: bluetoothd's duty-cycled scan on an idle Home Screen, ~20 reports a second) is
    // logged once a minute with its counts carried over; anything else (ACL, SCO, a vendor command, a connection,
    // another event, a command answered here or failed) at once, as before.
    bool failedMoved = false;
    for (uint32_t i = 0; i < sizeof(failed) / sizeof(failed[0]); ++i)
        failedMoved |= failed[i].count != failedLogged[i].count;
    const bool routine = n.acl == o.acl && n.sco == o.sco && n.vendorCommands == o.vendorCommands &&
                         n.answered == o.answered && n.leConn == o.leConn && n.leOther == o.leOther &&
                         n.vendor == o.vendor && n.otherEvents == o.otherEvents && n.nocp == o.nocp &&
                         n.central == o.central && !failedMoved;
    if (!force && routine && now - statsAt < kStatsRoutineWindows * statsWindow)
        return;
    char fails[200] = "";
    size_t at = 0;
    for (uint32_t i = 0; i < sizeof(failed) / sizeof(failed[0]) && at + 24 < sizeof(fails); ++i) {
        if (failed[i].count == failedLogged[i].count)
            continue;
        at += static_cast<size_t>(snprintf(fails + at, sizeof(fails) - at, " %04x=%#04x x%u", failed[i].opcode,
                                           failed[i].status, failed[i].count - failedLogged[i].count));
    }
    // The links as they are now (totals since each came up; "Links" section): tx - done is what each holds of the
    // controller's ACL buffers.
    switch_bt_links &snapshot = statsLinks;
    snapshot = links;
    char *const held = statsHeld;
    constexpr size_t kHeld = sizeof(statsHeld);
    held[0] = '\0';
    size_t used = 0;  // what is in `held`; an entry that would not fit ends it (snprintf returns what it wanted)
    for (const switch_bt_link &l : snapshot.link) {
        if (l.kind == SWITCH_BT_LINK_FREE)
            continue;
        char a[18];
        switch_bt_format_addr(a, l.addr);
        const char *roleName = l.role == 1 ? "peripheral" : "?";
        if (l.role == 0)
            roleName = "central";
        const int w = snprintf(held + used, kHeld - used,
                               " %04x %s %s role %s %s %u, rx %u tx %u done %u outstanding %u peak %u;", l.handle, a,
                               l.kind == SWITCH_BT_LINK_LE ? "LE" : "ACL", roleName, l.mode == 2 ? "sniff" : "active",
                               l.interval, l.rx, l.tx, l.done, l.tx - l.done, l.peak);
        if (w < 0 || used + static_cast<size_t>(w) >= kHeld) {
            held[used] = '\0';
            break;
        }
        used += static_cast<size_t>(w);
    }
    if (snapshot.strayTx || snapshot.strayDone) {
        const int w = snprintf(held + used, kHeld - used, " unknown handles: tx %u done %u", snapshot.strayTx,
                               snapshot.strayDone);
        if (w < 0 || used + static_cast<size_t>(w) >= kHeld)
            held[used] = '\0';
    }
    uint64_t ns = 0;
    uint64_t isrNs = 0;
    absolutetime_to_nanoseconds(now - statsAt, &ns);
    absolutetime_to_nanoseconds(isrTicksNow - isrTicksLogged, &isrNs);
    const uint32_t isrBasis =
        ns ? static_cast<uint32_t>(isrNs * 10000 / ns) : 0;  // hundredths of a percent of one core
    char *const line = statsLine;
    snprintf(
        line, sizeof(statsLine),
        "SwitchBluetooth: stats %llu ms: rx %u B, tx %u B, %u interrupts, %u wakeups; from the controller %u events "
        "(complete %u, status %u, completed packets %u, vendor %u, other %u), LE meta %u (advertising reports "
        "%u in %u events, connections %u, other %u), ACL %u, SCO %u; to it %u commands (LE %u, vendor %u), "
        "answered here %u, advertising intervals raised %u, scan on %u off %u, gamepads accepted as central %u; "
        "failed:%s; "
        "links:%s",
        static_cast<unsigned long long>(ns / 1000000), rxNow - rxBytesLogged, txNow - txBytesLogged,
        irqsNow - irqsLogged, n.actions - o.actions, n.events - o.events, n.cc - o.cc, n.cs - o.cs, n.nocp - o.nocp,
        n.vendor - o.vendor, n.otherEvents - o.otherEvents, n.le - o.le, n.leAdvReports - o.leAdvReports,
        n.leAdv - o.leAdv, n.leConn - o.leConn, n.leOther - o.leOther, n.acl - o.acl, n.sco - o.sco,
        n.commands - o.commands, n.leCommands - o.leCommands, n.vendorCommands - o.vendorCommands,
        n.answered - o.answered, n.advFixed - o.advFixed, n.scanOn - o.scanOn, n.scanOff - o.scanOff,
        n.central - o.central, at ? fails : " none", held[0] ? held : " none");
    os_log(OS_LOG_DEFAULT, "%s", line);
    // The transport's own line (headers "TX by APB DMA", "RX by APB DMA"): what each path moved, the interrupts it
    // took, and the time spent in them (the UART filter and both channels' handlers, all on CPU0).
    os_log(OS_LOG_DEFAULT,
           "SwitchBluetooth: transport %llu ms: rx %u B (%u by DMA in %u transfers: %u ends of count, %u line-idle "
           "takes; DMA %s), tx %u B (%u DMA transfers), %u UART interrupts, interrupt time %llu us = %u.%02u%% of CPU0",
           (unsigned long long)(ns / 1000000), rxNow - rxBytesLogged, rxDmaBytesNow - rxDmaBytesLogged,
           rxDmaTransfersNow - rxDmaTransfersLogged, rxDmaEndsNow - rxDmaEndsLogged,
           rxDmaIdleTakesNow - rxDmaIdleTakesLogged,
           !rxDma || rxDmaOff ? "off"
           : rxDmaOn          ? "on"
                              : "pio now",
           txNow - txBytesLogged, txDmaRunsNow - txDmaRunsLogged, irqsNow - irqsLogged,
           (unsigned long long)(isrNs / 1000), isrBasis / 100, isrBasis % 100);
    stLogged = n;
    memcpy(failedLogged, failed, sizeof(failed));
    irqsLogged = irqsNow;
    rxBytesLogged = rxNow;
    txBytesLogged = txNow;
    rxDmaBytesLogged = rxDmaBytesNow;
    rxDmaTransfersLogged = rxDmaTransfersNow;
    rxDmaEndsLogged = rxDmaEndsNow;
    rxDmaIdleTakesLogged = rxDmaIdleTakesNow;
    txDmaRunsLogged = txDmaRunsNow;
    isrTicksLogged = isrTicksNow;
    statsAt = now;
}
#endif

// Work loop, RX masked (rxStalled) and room in the ring again: RX interrupts back on, then what the FIFO already
// holds is taken here, bounded like one interrupt. A residue below the RX trigger (8) whose character timeout ran
// out while RX was masked raises neither RDI nor the RX timeout once unmasked: the 7 bytes left of a 71-byte
// Command Complete (Read Local Supported Commands, 64 taken by the budget) sat in the FIFO and bluetoothd's stack
// waited on them for good. At most one FIFO's worth is taken, without masking RX again: that is every byte that was in
// the FIFO when RX came back on; later ones raise RDI or the RX timeout themselves. So deliver() passes these on and
// returns. (It used to loop here while each drain spent a 64-byte budget, holding the work-loop gate for as long as
// the controller kept sending; a bring-up's runAction then waited on it for good.) True when bytes were taken.
//
// DMA mode (header "RX by APB DMA"): what the stall left in rxBuf is taken, the next transfer starts if the last has
// ended, and the RX sources come back; what the FIFO gathered meanwhile the channel then reads, in order.
bool SwitchBluetooth::resumeRx()
{
    const IOInterruptState s = IOSimpleLockLockDisableInterrupt(hwLock);
    rxStalled = false;
    bool took = false;
    if (rxDmaOn) {
        bool ended = false;
        const uint32_t moved = rxDmaArmed ? tegra_apbdma_moved(rxDma, &ended) : 0;
        if (rxDmaArmed && ended) {
            took = endRxDmaLocked();
        } else {
            took = takeRxDmaLocked(rxDmaArmed ? moved : rxDmaLength * 4, !rxDmaArmed);  // the stall's rest in rxBuf
        }
        if (rxDmaOff) {
            leaveRxDmaLocked(true);
        } else if (!rxStalled) {
            armRxDmaLocked();
            ier = (ier & IER_THRI) | IER_RX_DMA;
            switch_mmio_write32(uart, IER, ier);
        }
    } else if (chipOn && !rxFault) {  // power() and a fault mask RX until a flush (the one after power-on) enables it
        ier |= IER_RX;
        switch_mmio_write32(uart, IER, ier);
        const uint32_t before = rx.head;
        uint32_t budget = kFifoBytes;
        (void)drainRx(budget, false);
        took = rx.head != before;
    }
    IOSimpleLockUnlockEnableInterrupt(hwLock, s);
    return took;
}

// After a command wait timed out: if TX DMA, RX DMA, or UART PIO shows a condition an interrupt should service
// within microseconds, arm a single non-blocking kGraceMs timer and re-check in finishDeliveryGrace().
bool SwitchBluetooth::startDeliveryGrace(const char *what, BuPhase returnPhase)
{
    graceTxCheck = graceRxCheck = graceUartCheck = false;
    const IOInterruptState s = IOSimpleLockLockDisableInterrupt(hwLock);
    const uint32_t lsr = switch_mmio_read32(uart, LSR);
    const uint32_t msr = switch_mmio_read32(uart, MSR);
    if (txDma && txDmaBytes) {
        bool ended = false;
        (void)tegra_apbdma_moved(txDma, &ended);
        if (ended || ((lsr & LSR_THRE) && (msr & MSR_CTS))) {
            graceTxCheck = true;
            graceTxInFlight = txDmaBytes;
        }
    }
    if (rxDma && rxDmaOn && rxDmaArmed && !rxStalled) {
        bool ended = false;
        const uint32_t moved = tegra_apbdma_moved(rxDma, &ended);
        if (ended || switch_bt_rx_dma_visible(rxDmaLength, moved, false, rxDmaTaken) > rxDmaTaken) {
            graceRxCheck = true;
            graceRxSeen = irqs + tegra_apbdma_interrupts(rxDma);
            graceRxMoved = moved;
        }
    }
    const uint32_t enabled = ier;
    if (!actionDue && ((((lsr & LSR_DR) != 0u) && ((enabled & IER_RDI) != 0u) && !rxStalled) ||
                       ((tx.used() != 0u) && ((enabled & IER_THRI) != 0u) && ((lsr & LSR_THRE) != 0u)))) {
        graceUartCheck = true;
        graceUartSeen = irqs;
    }
    IOSimpleLockUnlockEnableInterrupt(hwLock, s);
    if (!graceTxCheck && !graceRxCheck && !graceUartCheck)
        return false;
    graceWhat = what;
    buGraceReturn = returnPhase;
    buPhase = kBuCheckDeliveryGrace;
    bringUpTimer->setTimeoutMS(kGraceMs);
    return true;
}

void SwitchBluetooth::finishDeliveryGrace()
{
    const char *what = graceWhat ? graceWhat : "an HCI command";
    const BuPhase retPhase = buGraceReturn;
    buGraceReturn = kBuIdle;
    buPhase = retPhase;
    if (graceTxCheck && txDma) {
        const IOInterruptState s = IOSimpleLockLockDisableInterrupt(hwLock);
        bool ended = false;
        const uint32_t inFlight = txDmaBytes;
        const uint32_t moved = inFlight ? tegra_apbdma_moved(txDma, &ended) : 0;
        const uint32_t lsr = switch_mmio_read32(uart, LSR);
        const uint32_t msr = switch_mmio_read32(uart, MSR);
        if (inFlight && !ended && !moved && (lsr & LSR_THRE) && (msr & MSR_CTS)) {
            txDmaFailedLocked(0);
            IOSimpleLockUnlockEnableInterrupt(hwLock, s);
            char dma[320];
            tegra_apbdma_describe(txDma, dma, sizeof(dma));
            IOLog(
                "SwitchBluetooth: TX DMA off for this boot (the channel moved none of %u bytes with the TX FIFO empty "
                "and CTS asserted during %s): TX by THR-empty interrupt; %s\n",
                inFlight, what, dma);
            onBringUpCmdDone(ETIMEDOUT, nullptr, 0);
            return;
        }
        IOSimpleLockUnlockEnableInterrupt(hwLock, s);
        if (inFlight && ended) {
            char dma[320];
            tegra_apbdma_describe(txDma, dma, sizeof(dma));
            panic("SwitchBluetooth: UART-D TX DMA end-of-count interrupt lost during %s: %u bytes, %s", what, inFlight,
                  dma);
        }
    }
    if (graceRxCheck && rxDma) {
        const IOInterruptState s = IOSimpleLockLockDisableInterrupt(hwLock);
        bool ended = false;
        bool pending = false;
        uint32_t moved = 0;
        if (rxDmaOn && rxDmaArmed && !rxStalled) {
            moved = tegra_apbdma_moved(rxDma, &ended);
            pending = ended || switch_bt_rx_dma_visible(rxDmaLength, moved, false, rxDmaTaken) > rxDmaTaken;
        }
        const uint32_t seen = irqs + tegra_apbdma_interrupts(rxDma);
        if (pending && seen == graceRxSeen && moved == graceRxMoved) {
            if (!ended && !rxDmaProven) {
                rxDmaFailedLocked("bytes the channel moved raised no line-idle interrupt (EORD)");
                IOSimpleLockUnlockEnableInterrupt(hwLock, s);
            } else {
                const uint32_t taken = rxDmaTaken;
                const uint32_t length = rxDmaLength;
                IOSimpleLockUnlockEnableInterrupt(hwLock, s);
                char dma[320];
                tegra_apbdma_describe(rxDma, dma, sizeof(dma));
                panic("SwitchBluetooth: UART-D RX DMA %s interrupt lost during %s: %u of %u words taken, %u moved, %s",
                      ended ? "end-of-count" : "line-idle (EORD)", what, taken, length, moved / 4, dma);
            }
        } else {
            IOSimpleLockUnlockEnableInterrupt(hwLock, s);
        }
    }
    if (graceUartCheck) {
        const IOInterruptState s = IOSimpleLockLockDisableInterrupt(hwLock);
        const uint32_t lsr = switch_mmio_read32(uart, LSR);
        const uint32_t enabled = ier;
        const uint32_t seen = irqs;
        const bool pending =
            !actionDue && ((((lsr & LSR_DR) != 0u) && ((enabled & IER_RDI) != 0u) && !rxStalled) ||
                           ((tx.used() != 0u) && ((enabled & IER_THRI) != 0u) && ((lsr & LSR_THRE) != 0u)));
        IOSimpleLockUnlockEnableInterrupt(hwLock, s);
        if (pending && seen == graceUartSeen) {
            char line[400];
            describe(line, sizeof(line));
            panic("SwitchBluetooth: UART-D interrupt lost during %s: %s", what, line);
        }
    }
    onBringUpCmdDone(ETIMEDOUT, nullptr, 0);
}

// One line for a panic or a failed bring-up: UART, pins, clock, counters and the GIC's view of INTID 122.
void SwitchBluetooth::describe(char *buffer, size_t size)
{
    char gic[160];
    switch_interrupt_describe(kIntid, gic, sizeof(gic));
    const uint32_t port = portReg(PH4, 0);
    const auto mux = [this](uint32_t o) {
        return switch_mmio_read32(pinmux, o) & PM_LOW;
    };
    const char *rxDmaState = "pio";
    if (rxDmaOn)
        rxDmaState = rxDmaArmed ? "armed" : "idle";
    if (!rxDma || rxDmaOff)
        rxDmaState = "off";
    snprintf(buffer, size,
             "lsr %#x msr %#x (cts %u) ier %#x mcr %#x lcr %#x baud %u; rx %u tx %u queued %u (dma %u, %u done%s) "
             "rx-dma %s %u/%u words, %u transfers %u ends %u idle takes; irqs %u (idle %u) "
             "errors %u rx-resets %u rx-faults %u (last %s)%s dropped %u resyncs %u hw-errors %u fixes %u strays %u; "
             "gpio H cnf/oe/out/in "
             "%02x/%02x/%02x/%02x; pinmux %x/%x/%x/%x %x/%x/%x; car clk %u rst %u src %#x; %s",
             switch_mmio_read32(uart, LSR), switch_mmio_read32(uart, MSR), flag(switch_mmio_read32(uart, MSR), MSR_CTS),
             ier, switch_mmio_read32(uart, MCR), switch_mmio_read32(uart, LCR), baud, rxBytes, txBytes, tx.used(),
             txDmaBytes, txDmaRuns, txDma && !txDmaOff ? "" : " off", rxDmaState, rxDmaTaken, rxDmaLength,
             rxDmaTransfers, rxDmaEnds, rxDmaIdleTakes, irqs, idleIrqs, lineErrors, rxResets, rxFaults, lastFault,
             rxFault ? " RX off" : "", dropped, resyncs, hardwareErrors, completionFixes, strayDrops,
             switch_mmio_read32(gpio, port + GPIO_CNF) & 0xff, switch_mmio_read32(gpio, port + GPIO_OE) & 0xff,
             switch_mmio_read32(gpio, port + GPIO_OUT) & 0xff, switch_mmio_read32(gpio, port + GPIO_IN) & 0xff,
             mux(0x114), mux(0x118), mux(0x11c), mux(0x120), mux(0x1c0), mux(0x1c4), mux(0x1c8),
             flag(switch_mmio_read32(car, CLK_OUT_ENB_U), kUartDBit),
             flag(switch_mmio_read32(car, RST_DEVICES_U), kUartDBit), switch_mmio_read32(car, CLK_SOURCE_UARTD), gic);
}

void SwitchBluetooth::watch(const char *what)
{
    stuckWhat = what;
    stuckTimer->setTimeoutMS(kStuckMs);
}

void SwitchBluetooth::unwatch()
{
    stuckTimer->cancelTimeout();
    stuckWhat = nullptr;
}

void SwitchBluetooth::stuckTimerFired(OSObject *owner, IOTimerEventSource *)
{
    auto *self = static_cast<SwitchBluetooth *>(owner);
    static bool said;
    if (said || !self->stuckWhat)
        return;
    said = true;
    char line[400];
    self->describe(line, sizeof(line));
    IOLog("SwitchBluetooth: %s still running after %u s: [%s]\n", self->stuckWhat, kStuckMs / 1000, line);
}

// ---- Kernel HCI and bring-up state machine -----------------------------------------------------------------------

// Work loop, kernel mode only: H4 framing; events go to event(), ACL/SCO and garbage are skipped.
void SwitchBluetooth::parse(const uint8_t *bytes, uint32_t length)
{
    H4Parser &p = h4;
    for (uint32_t i = 0; i < length; ++i) {
        const uint8_t b = bytes[i];
        switch (p.state) {
        case 0:
            p.type = b;
            p.have = 0;
            p.need = rxHeaderBytes(b);
            if (p.need) {
                p.state = 1;
            } else {
                ++resyncs;
            }
            break;
        case 1:
            p.header[p.have++] = b;
            if (p.have < p.need)
                break;
            p.length = p.header[2];
            if (p.type == H4_EVENT)
                p.length = p.header[1];
            if (p.type == H4_ACL)
                p.length = le16(p.header + 2);
            p.got = 0;
            p.state = p.length ? 2 : 0;
            if (!p.length && p.type == H4_EVENT)
                event(p.header[0], p.payload, 0);
            break;
        default:
            if (p.type == H4_EVENT)
                p.payload[p.got] = b;
            if (++p.got < p.length)
                break;
            if (p.type == H4_EVENT)
                event(p.header[0], p.payload, static_cast<uint8_t>(p.length));
            p.state = 0;
            break;
        }
    }
}

void SwitchBluetooth::event(uint8_t code, const uint8_t *params, uint8_t length)
{
    if (!cmdWaiting) {
        if (code == EV_HARDWARE_ERROR)
            ++hardwareErrors;
        return;
    }
    int error = 0;
    const uint8_t *data = nullptr;
    uint8_t dataLen = 0;
    if (code == EV_COMMAND_COMPLETE && length >= 4 && le16(params + 1) == cmdOpcode) {
        data = params + 3;
        dataLen = static_cast<uint8_t>(length - 3);
        error = dataLen && data[0] ? EIO : 0;
    } else if (code == EV_COMMAND_STATUS && length >= 4 && le16(params + 2) == cmdOpcode && params[0]) {
        data = params;
        dataLen = 1;
        error = EIO;
    } else if (code == EV_HARDWARE_ERROR) {
        ++hardwareErrors;
        error = EPROTO;
    } else {
        return;
    }
    cmdWaiting = false;
    bringUpTimer->cancelTimeout();
    if (asleep && sleepPhase != 0)
        onSleepCmdDone(error);
    else
        onBringUpCmdDone(error, data, dataLen);
}

void SwitchBluetooth::sendKernelCmd(uint16_t opcode, const uint8_t *params, uint8_t length, uint32_t timeoutMs,
                                    BuPhase waitPhase)
{
    const uint32_t total = 4u + length;
    buLastOp = opcode;
    if (!asleep)
        buPhase = waitPhase;
    if (tx.space() < total) {
        cmdWaiting = false;
        if (asleep && sleepPhase != 0)
            onSleepCmdDone(ETIMEDOUT);
        else
            onBringUpCmdDone(ETIMEDOUT, nullptr, 0);
        return;
    }
    cmdOpcode = opcode;
    cmdWaiting = true;
    uint32_t head = tx.head;
    tx.data[head++ & (kRingBytes - 1)] = H4_COMMAND;
    tx.data[head++ & (kRingBytes - 1)] = static_cast<uint8_t>(opcode);
    tx.data[head++ & (kRingBytes - 1)] = static_cast<uint8_t>(opcode >> 8);
    tx.data[head++ & (kRingBytes - 1)] = length;
    for (uint8_t i = 0; i < length; ++i)
        tx.data[head++ & (kRingBytes - 1)] = params[i];
    __atomic_store_n(&tx.head, head, __ATOMIC_RELEASE);
    kickTx();
    scheduleBtWakeRelease();
    bringUpTimer->setTimeoutMS(timeoutMs);
}

#if DEVELOPMENT || DEBUG
namespace {
void romDumpFlushThread(void *arg, wait_result_t)
{
    static_cast<SwitchBluetooth *>(arg)->flushRomDump();
}
}  // namespace

bool SwitchBluetooth::startRomDumpIfRequested()
{
    if (romDumped || !romDumpEnabled())
        return false;
    romDumped = true;
    size_t count = 0;
    const switch_bt_dump_region_spec *plan = switch_bt_dump_plan(&count);
    bool allocOk = true;
    for (size_t i = 0; i < count; ++i) {
        const uint32_t cap = switch_bt_dump_region_max_len(&plan[i]);
        buRomSlots[i] = {};
        buRomSlots[i].data = static_cast<uint8_t *>(IOMallocData(cap));
        buRomSlots[i].capacity = buRomSlots[i].data ? cap : 0u;
        if (!buRomSlots[i].data)
            allocOk = false;
    }
    if (!allocOk) {
        for (size_t i = 0; i < count; ++i) {
            if (buRomSlots[i].data)
                IOFreeData(buRomSlots[i].data, buRomSlots[i].capacity);
            buRomSlots[i] = {};
        }
        IOLog("SwitchBluetooth: ROM dump skipped (out of memory)\n");
        return false;
    }
    watch("ROM dump");
    buRomRegion = 0;
    buRomOffset = 0;
    buRomTailPhase = false;
    buRomAnyProbeStop = false;
    buRomVerifyCmd = false;
    sendNextRomDumpCmd();
    return true;
}

void SwitchBluetooth::sendNextRomDumpCmd()
{
    size_t count = 0;
    const switch_bt_dump_region_spec *plan = switch_bt_dump_plan(&count);
    while (true) {
        if (!buRomTailPhase) {
            if (buRomRegion >= count) {
                buRomTailPhase = true;
                buRomRegion = 0;
                buRomOffset = 0;
                continue;
            }
            const switch_bt_dump_region_spec &spec = plan[buRomRegion];
            if (buRomOffset >= spec.guaranteed_len) {
                buRomSlots[buRomRegion].length = buRomOffset;
                ++buRomRegion;
                buRomOffset = 0;
                continue;
            }
            const uint32_t remain = spec.guaranteed_len - buRomOffset;
            const uint8_t chunk = remain > SWITCH_BT_READ_RAM_CHUNK ? static_cast<uint8_t>(SWITCH_BT_READ_RAM_CHUNK)
                                                                    : static_cast<uint8_t>(remain);
            buRomChunkLen = chunk;
            uint8_t params[5];
            switch_bt_read_ram_params(params, spec.base + buRomOffset, chunk);
            sendKernelCmd(SWITCH_BT_OP_READ_RAM, params, sizeof(params), kCommandMs, kBuRomDump);
            return;
        }
        while (buRomRegion < count) {
            const switch_bt_dump_region_spec &spec = plan[buRomRegion];
            const uint32_t tailStart = spec.base + spec.guaranteed_len;
            if (buRomSlots[buRomRegion].readError != 0 || spec.probe_end <= tailStart) {
                ++buRomRegion;
                buRomOffset = 0;
                continue;
            }
            if (buRomOffset < spec.guaranteed_len)
                buRomOffset = spec.guaranteed_len;
            const uint32_t addr = spec.base + buRomOffset;
            if (addr >= spec.probe_end) {
                buRomSlots[buRomRegion].length = buRomOffset;
                ++buRomRegion;
                buRomOffset = 0;
                continue;
            }
            const uint32_t step = spec.probe_step ? spec.probe_step : SWITCH_BT_ROM_DUMP_PROBE_STEP;
            const uint32_t pageOff = (addr - tailStart) % step;
            uint32_t pageRem = step - pageOff;
            const uint32_t totalRem = spec.probe_end - addr;
            if (totalRem < pageRem)
                pageRem = totalRem;
            const uint8_t chunk = pageRem > SWITCH_BT_READ_RAM_CHUNK ? static_cast<uint8_t>(SWITCH_BT_READ_RAM_CHUNK)
                                                                     : static_cast<uint8_t>(pageRem);
            buRomChunkLen = chunk;
            uint8_t params[5];
            switch_bt_read_ram_params(params, addr, chunk);
            sendKernelCmd(SWITCH_BT_OP_READ_RAM, params, sizeof(params), kCommandMs, kBuRomDump);
            return;
        }
        if (buRomAnyProbeStop && !buRomVerifyCmd) {
            buRomVerifyCmd = true;
            sendKernelCmd(OP_READ_VERSION, nullptr, 0, kCommandMs, kBuRomDump);
            return;
        }
        finishRomDump(false);
        return;
    }
}

void SwitchBluetooth::onRomDumpCmdDone(int error, const uint8_t *data, uint8_t length)
{
    if (buRomVerifyCmd) {
        finishRomDump(error != 0);
        return;
    }
    int err = error;
    if (!err && switch_bt_read_ram_reply_len(data, length, buRomChunkLen) != buRomChunkLen)
        err = EIO;
    RomDumpSlot &slot = buRomSlots[buRomRegion];
    if (!err) {
        if (buRomChunkLen > slot.capacity - buRomOffset) {
            err = ENOSPC;
        } else {
            memcpy(slot.data + buRomOffset, data + 1, buRomChunkLen);
            buRomOffset += buRomChunkLen;
            slot.length = buRomOffset;
        }
    }
    if (err) {
        if (!buRomTailPhase) {
            slot.length = buRomOffset;
            slot.readError = err;
            if (err != EIO) {
                finishRomDump(true);
                return;
            }
        } else {
            slot.length = buRomOffset;
            slot.probeError = err;
            buRomAnyProbeStop = true;
            if (err != EIO) {
                finishRomDump(true);
                return;
            }
        }
        ++buRomRegion;
        buRomOffset = 0;
    }
    sendNextRomDumpCmd();
}

void SwitchBluetooth::finishRomDump(bool stalled)
{
    for (size_t i = 0; i < SWITCH_BT_ROM_DUMP_REGIONS; ++i) {
        romDump[i] = buRomSlots[i];
        buRomSlots[i] = {};
    }
    romDumpReady = true;
    if (__atomic_load_n(&gRomDataMounted, __ATOMIC_SEQ_CST)) {
        thread_t thread = THREAD_NULL;
        if (kernel_thread_start(&romDumpFlushThread, this, &thread) == KERN_SUCCESS)
            thread_deallocate(thread);
    }
    watch("bring-up");
    if (stalled) {
        failBringUp("ROM dump stalled the controller");
        return;
    }
    uint8_t sleepParams[SWITCH_BT_SLEEP_PARAMS];
    switch_bt_sleep_mode_params(sleepParams, true);
    sendKernelCmd(OP_BCM_SLEEP_MODE, sleepParams, sizeof(sleepParams), kCommandMs, kBuSleepMode);
}

void SwitchBluetooth::flushRomDump()
{
    RomDumpSlot slots[SWITCH_BT_ROM_DUMP_REGIONS] = {};
    bool haveSlots = false;
    onLoop([&] {
        if (!romDumpReady)
            return;
        for (size_t i = 0; i < SWITCH_BT_ROM_DUMP_REGIONS; ++i) {
            slots[i] = romDump[i];
            romDump[i] = {};
        }
        romDumpReady = false;
        haveSlots = true;
    });
    if (!haveSlots)
        return;

    size_t count = 0;
    const switch_bt_dump_region_spec *plan = switch_bt_dump_plan(&count);
    char summary[384] = {};
    size_t at = 0;
    for (size_t i = 0; i < count; ++i) {
        char path[96] = {};
        int writeErr = 0;
        if (slots[i].data && slots[i].length > 0u) {
            writeErr = writeRomDumpFile(plan[i].filename, slots[i].data, slots[i].length, path, sizeof(path));
        } else {
            strlcpy(path, plan[i].filename, sizeof(path));
        }
        if (slots[i].data)
            IOFreeData(slots[i].data, slots[i].capacity);
        const char *sep = i == 0 ? "" : ", ";
        int n = 0;
        if (writeErr) {
            n = snprintf(summary + at, sizeof(summary) - at, "%s%s write err %d (%u B)", sep, path, writeErr,
                         slots[i].length);
        } else if (slots[i].readError) {
            n = snprintf(summary + at, sizeof(summary) - at, "%s%s=%u B (read err %d)", sep, path, slots[i].length,
                         slots[i].readError);
        } else {
            n = snprintf(summary + at, sizeof(summary) - at, "%s%s=%u B", sep, path, slots[i].length);
        }
        if (n > 0) {
            const size_t added = static_cast<size_t>(n);
            at = added < sizeof(summary) - at ? at + added : sizeof(summary) - 1;
        }
    }
    IOLog("SwitchBluetooth: ROM dump: %s\n", summary);
}
#endif

void SwitchBluetooth::startBringUp(bool onlyReaddress, bool initialBoot)
{
    if (state == kBusy || client != 0 || asleep)
        return;
    state = kBusy;
    buInitialBoot = initialBoot;
    buAttempt = 0;
    buOffMs = kPowerOffMs;
    buWhy[0] = buLastWhy[0] = '\0';
    if (!stagedChecked) {
        stagedChecked = true;
        (void)adoptStagedAddress();
    }
    if (onlyReaddress && haveAddress && !chipDirty && !__atomic_load_n(&rxFault, __ATOMIC_RELAXED)) {
        if (chipAddressSet && !memcmp(chipAddress, address, sizeof(address))) {
            state = kReady;
            chipDirty = false;
            return;
        }
        setMode(kKernel);
        const uint8_t le[6] = {address[5], address[4], address[3], address[2], address[1], address[0]};
        sendKernelCmd(OP_BCM_WRITE_BDADDR, le, sizeof(le), kCommandMs, kBuReaddressCmd);
        return;
    }
    beginPowerCycle();
}

void SwitchBluetooth::beginPowerCycle()
{
    watch("bring-up");
    buFaultsBefore = rxFaults;
    buRecords = 0;
    buFastOk = false;
    buPostFast = false;
    buWakeHighActive = false;
    setMode(kKernel);
    power(false);
    chipAddressSet = false;
    setPin(PH3, GPIO_OUT, false);
    btWakeAsserted = true;
    buPhase = kBuPowerOffWait;
    bringUpTimer->setTimeoutMS(buOffMs);
}

void SwitchBluetooth::startFastSwitch(BuPhase returnPhase)
{
    buFastReturn = returnPhase;
    if (baud == kFastBaud) {
        finishFastSwitch(true);
        return;
    }
    buOldBaud = baud;
    const uint8_t p[6] = {0,
                          0,
                          static_cast<uint8_t>(kFastBaud),
                          static_cast<uint8_t>(kFastBaud >> 8),
                          static_cast<uint8_t>(kFastBaud >> 16),
                          static_cast<uint8_t>(kFastBaud >> 24)};
    sendKernelCmd(OP_BCM_UART_BAUD, p, sizeof(p), kCommandMs, kBuFastCmd);
}

void SwitchBluetooth::finishFastSwitch(bool ok)
{
    if (buFastReturn == kBuMinidriverCmd) {
        buFastOk = ok;
        __atomic_store_n(&fwOffloadActive, false, __ATOMIC_RELAXED);
        if (patch) {
            sendKernelCmd(OP_BCM_MINIDRIVER, nullptr, 0, kRecordMs, kBuMinidriverCmd);
        } else if (baud != kFastBaud) {
            failBringUp("ROM firmware refused 3 Mbaud");
        } else {
            sendKernelCmd(OP_READ_VERSION, nullptr, 0, kCommandMs, kBuReadVerPost);
        }
    } else {
        if (!ok) {
            failBringUp("patched firmware refused 3 Mbaud");
            return;
        }
        sendKernelCmd(OP_READ_VERSION, nullptr, 0, kCommandMs, kBuReadVerPost);
    }
}

void SwitchBluetooth::startResetStep()
{
    const uint32_t rate = buResetStage == 0 ? kInitBaud : kFastBaud;
    if (baud != rate) {
        beginHostBaud(rate);
        buAfterBaud = kBuResetCmd;
        buPhase = kBuBaudSettle;
        bringUpTimer->setTimeoutMS(2);
        return;
    }
    flushRx();
    sendKernelCmd(OP_RESET, nullptr, 0, kCommandMs, kBuResetCmd);
}

void SwitchBluetooth::startPostResetStep()
{
    const uint32_t rate = (buResetStage == 0 || buResetStage == 2) ? kInitBaud : kFastBaud;
    if (baud != rate) {
        beginHostBaud(rate);
        buAfterBaud = kBuPostResetCmd;
        buPhase = kBuBaudSettle;
        bringUpTimer->setTimeoutMS(2);
        return;
    }
    flushRx();
    sendKernelCmd(OP_RESET, nullptr, 0, kCommandMs, kBuPostResetCmd);
}

void SwitchBluetooth::beginPatchDownload()
{
    const uint8_t *p = static_cast<const uint8_t *>(patch->getBytesNoCopy());
    const uint32_t size = patch->getLength();
    switch_bt_hcd_plan plan = {};
    if (switch_bt_hcd_plan_init(p, size, switch_bt_fw_begin, switch_bt_fw_end, &plan)) {
        switch_bt_hcd_iter_init_patched(&buHcdIter, p, size, &plan, switch_bt_fw_begin, switch_bt_fw_entry,
                                        switch_bt_fw_payload, static_cast<uint32_t>(sizeof(switch_bt_fw_payload)),
                                        SWITCH_LE_RULE_TYPE, SWITCH_LE_RULE_RSSI);
    } else {
        switch_bt_hcd_iter_init_raw(&buHcdIter, p, size);
    }
    sendNextPatchRecord();
}

void SwitchBluetooth::sendNextPatchRecord()
{
    uint16_t op = 0;
    uint8_t len = 0;
    uint8_t params[255];
    if (!switch_bt_hcd_iter_next(&buHcdIter, &op, params, &len)) {
        buRecords = buHcdIter.records;
        buPhase = kBuLaunchWait;
        bringUpTimer->setTimeoutMS(kLaunchMs);
        return;
    }
    buRecords = buHcdIter.records;
    sendKernelCmd(op, params, len, kRecordMs, kBuPatchRecord);
}

void SwitchBluetooth::advanceAfterProbe()
{
#if DEVELOPMENT || DEBUG
    if (startRomDumpIfRequested())
        return;
#endif
    uint8_t sleepParams[SWITCH_BT_SLEEP_PARAMS];
    switch_bt_sleep_mode_params(sleepParams, true);
    sendKernelCmd(OP_BCM_SLEEP_MODE, sleepParams, sizeof(sleepParams), kCommandMs, kBuSleepMode);
}

void SwitchBluetooth::finishBringUpSuccess()
{
    buPhase = kBuIdle;
    setMode(kIdle);
    IOLog("SwitchBluetooth: %s up at %u baud, manufacturer %#06x, LMP subversion %#06x (ROM %#06x), %s %u records, "
          "BD %02x:%02x:%02x:%02x:%02x:%02x (%s), HCI version %u\n",
          buLocalName, baud, buManufacturer, buSubversion, buRomSubversion, patch ? "patch RAM" : "ROM firmware, patch",
          buRecords, address[0], address[1], address[2], address[3], address[4], address[5],
          haveAddress ? addressFrom : "none: chip default", buHciVersion);
    if (buManufacturer != kBroadcom)
        IOLog("SwitchBluetooth: manufacturer %#06x is not Broadcom\n", buManufacturer);
    setProperty("local-name", buLocalName);
    setProperty("lmp-subversion", buSubversion, 16);
    setProperty("hci-version", buHciVersion, 8);
    setProperty("baud", baud, 32);
    unwatch();
    if (buInitialBoot && buAttempt > 0)
        IOLog("SwitchBluetooth: up at attempt %u; the one before failed: %s\n", buAttempt + 1, buLastWhy);
    state = kReady;
    chipDirty = false;
    buInitialBoot = false;
}

void SwitchBluetooth::failBringUp(const char *reason)
{
    if (reason != buWhy)
        strlcpy(buWhy, reason, sizeof(buWhy));
    if (rxFaults != buFaultsBefore) {
        char masked[80];
        snprintf(masked, sizeof(masked), ", RX masked for %s", lastFault);
        strlcat(buWhy, masked, sizeof(buWhy));
    }
    setMode(kIdle);
    power(false);
    unwatch();
    if (buInitialBoot && buAttempt < sizeof(kRetrySeconds) / sizeof(kRetrySeconds[0])) {
        strlcpy(buLastWhy, buWhy, sizeof(buLastWhy));
        const uint32_t waitMs = kRetrySeconds[buAttempt] * 1000u;
        ++buAttempt;
        buOffMs = kPowerOffAfterErrorMs;
        buPhase = kBuRetryWait;
        bringUpTimer->setTimeoutMS(waitMs);
        return;
    }
    buPhase = kBuIdle;
    if (buInitialBoot) {
        char line[400];
        describe(line, sizeof(line));
        IOLog("SwitchBluetooth: bring-up failed (%u attempts): %s [%s]\n", buAttempt + 1, buWhy, line);
        setProperty("error", buWhy);
        buInitialBoot = false;
    } else {
        static bool said;
        if (!said) {
            said = true;
            char line[400];
            describe(line, sizeof(line));
            IOLog("SwitchBluetooth: bring-up for a client failed: %s [%s]\n", buWhy, line);
        }
    }
    state = kFailed;
    chipDirty = false;
}

void SwitchBluetooth::onBringUpCmdDone(int error, const uint8_t *data, uint8_t length)
{
    switch (buPhase) {
    case kBuResetCmd:
        if (!error) {
            sendKernelCmd(OP_READ_VERSION, nullptr, 0, kCommandMs, kBuReadVerRom);
            return;
        }
        if (error != EPROTO && --buTriesLeft > 0) {
            flushRx();
            sendKernelCmd(OP_RESET, nullptr, 0, kCommandMs, kBuResetCmd);
            return;
        }
        if (error == ETIMEDOUT && buResetStage == 0) {
            buResetStage = 1;
            buTriesLeft = 2;
            startResetStep();
            return;
        }
        snprintf(buWhy, sizeof(buWhy), "no HCI Reset answer (error %d)", error);
        failBringUp(buWhy);
        return;
    case kBuReadVerRom:
        if (error || length < 9) {
            snprintf(buWhy, sizeof(buWhy), "Read Local Version failed (error %d)", error);
            failBringUp(buWhy);
            return;
        }
        buRomSubversion = le16(data + 7);
        startFastSwitch(kBuMinidriverCmd);
        return;
    case kBuFastCmd:
        if (error) {
            finishFastSwitch(false);
            return;
        }
        beginHostBaud(kFastBaud);
        buAfterBaud = kBuFastSettle;
        buPhase = kBuBaudSettle;
        bringUpTimer->setTimeoutMS(10);
        return;
    case kBuFastVerify:
        if (!error) {
            finishFastSwitch(true);
            return;
        }
        beginHostBaud(buOldBaud);
        buAfterBaud = kBuFastVerify;
        buPhase = kBuBaudSettle;
        bringUpTimer->setTimeoutMS(2);
        return;
    case kBuMinidriverCmd:
        if (error) {
            snprintf(buWhy, sizeof(buWhy), "download minidriver failed (error %d)%s", error,
                     buFastOk ? "" : " after the 3 Mbaud switch failed");
            failBringUp(buWhy);
            return;
        }
        buPhase = kBuMinidriverWait;
        bringUpTimer->setTimeoutMS(kMinidriverMs);
        return;
    case kBuPatchRecord:
        if (error) {
            snprintf(buWhy, sizeof(buWhy), "patch record %u (opcode %#06x) failed (error %d)",
                     buRecords ? buRecords - 1u : 0u, buLastOp, error);
            failBringUp(buWhy);
            return;
        }
        sendNextPatchRecord();
        return;
    case kBuPostResetCmd:
        if (!error) {
            if (buWakeHighActive) {
                setPin(PH3, GPIO_OUT, false);
                btWakeAsserted = true;
                buWakeHighActive = false;
            }
            startFastSwitch(kBuReadVerPost);
            return;
        }
        if (error != EPROTO && --buTriesLeft > 0) {
            flushRx();
            sendKernelCmd(OP_RESET, nullptr, 0, kCommandMs, kBuPostResetCmd);
            return;
        }
        if (error == ETIMEDOUT) {
            if (buResetStage == 0) {
                buResetStage = 1;
                buTriesLeft = 2;
                startPostResetStep();
                return;
            }
            if (buResetStage == 1) {
                setPin(PH3, GPIO_OUT, true);
                btWakeAsserted = false;
                buWakeHighActive = true;
                buPhase = kBuPostWakeHighWait;
                bringUpTimer->setTimeoutMS(20);
                return;
            }
            if (buResetStage == 2) {
                buResetStage = 3;
                buTriesLeft = 2;
                startPostResetStep();
                return;
            }
        }
        if (buWakeHighActive) {
            setPin(PH3, GPIO_OUT, false);
            btWakeAsserted = true;
            buWakeHighActive = false;
        }
        snprintf(buWhy, sizeof(buWhy), "no answer after the patch (%u records, error %d)", buRecords, error);
        failBringUp(buWhy);
        return;
    case kBuReadVerPost:
        if (error || length < 9) {
            snprintf(buWhy, sizeof(buWhy), "Read Local Version after the patch failed (error %d)", error);
            failBringUp(buWhy);
            return;
        }
        buManufacturer = le16(data + 5);
        buSubversion = le16(data + 7);
        buHciVersion = data[1];
        __atomic_store_n(&hciVersion, buHciVersion, __ATOMIC_RELAXED);
        sendKernelCmd(OP_READ_LOCAL_NAME, nullptr, 0, kCommandMs, kBuReadName);
        return;
    case kBuReadName:
        if (error || length < 2) {
            strlcpy(buLocalName, "unnamed", sizeof(buLocalName));
        } else {
            const size_t copy = length - 1u < sizeof(buLocalName) - 1u ? length - 1u : sizeof(buLocalName) - 1u;
            memcpy(buLocalName, data + 1, copy);
            buLocalName[copy] = '\0';
        }
        if (patch) {
            sendKernelCmd(SWITCH_BT_OP_FW_PROBE, nullptr, 0, kCommandMs, kBuProbeFw);
        } else {
            __atomic_store_n(&fwOffloadActive, false, __ATOMIC_RELAXED);
            sendKernelCmd(SWITCH_LE_OP_VENDOR_CAPS, nullptr, 0, kCommandMs, kBuVendorCaps);
        }
        return;
    case kBuProbeFw: {
        uint8_t fwFeatures = 0;
        const bool fwActive =
            (error == 0) && switch_bt_fw_probe_ok(data, length, SWITCH_LE_RULE_TYPE, SWITCH_LE_RULE_RSSI, &fwFeatures);
        __atomic_store_n(&fwOffloadActive, fwActive, __ATOMIC_RELAXED);
        if (fwActive) {
            __atomic_store_n(&leApcf, false, __ATOMIC_RELAXED);
            if (!fwOffloadLogged) {
                fwOffloadLogged = true;
                IOLog("SwitchBluetooth: firmware offloads active (v%u, features %#04x, rule type@%u rssi@%u, "
                      "island %#08x..%#08x)\n",
                      SWITCH_BT_FW_VERSION, fwFeatures, SWITCH_LE_RULE_TYPE, SWITCH_LE_RULE_RSSI, switch_bt_fw_begin,
                      switch_bt_fw_end);
            }
            advanceAfterProbe();
        } else {
            if (patch && !fwOffloadLogged) {
                fwOffloadLogged = true;
                IOLog("SwitchBluetooth: firmware offloads inactive (probe error %d, len %u): using host fallbacks\n",
                      error, length);
            }
            sendKernelCmd(SWITCH_LE_OP_VENDOR_CAPS, nullptr, 0, kCommandMs, kBuVendorCaps);
        }
        return;
    }
    case kBuVendorCaps: {
        const bool apcf = (error == 0) && switch_le_filter_capabilities(data, length);
        __atomic_store_n(&leApcf, apcf, __ATOMIC_RELAXED);
        if (!leCapsLogged) {
            leCapsLogged = true;
            IOLog("SwitchBluetooth: LE vendor capabilities (0xFD53): %s, filter support %u, %u filters: LE adverts "
                  "filter in the %s\n",
                  error ? "refused" : "answered", length > 6 ? data[6] : 0, length > 7 ? data[7] : 0,
                  apcf ? "controller" : "host");
#if (DEVELOPMENT || DEBUG) && defined(SWITCH_BT_PROBE) && SWITCH_BT_PROBE
            switch_bt_probe_capabilities(error, data, length);
#endif
        }
        advanceAfterProbe();
        return;
    }
#if DEVELOPMENT || DEBUG
    case kBuRomDump:
        onRomDumpCmdDone(error, data, length);
        return;
#endif
    case kBuSleepMode:
        lpmEnabled = error == 0;
        if (lpmEnabled)
            scheduleBtWakeRelease();
        if (__atomic_load_n(&gStagedState, __ATOMIC_ACQUIRE) != kStagedUnread) {
            (void)adoptStagedAddress();
            stagedChecked = true;
        }
        if (haveAddress) {
            const uint8_t le[6] = {address[5], address[4], address[3], address[2], address[1], address[0]};
            sendKernelCmd(OP_BCM_WRITE_BDADDR, le, sizeof(le), kCommandMs, kBuWriteBdAddr);
        } else {
            finishBringUpSuccess();
        }
        return;
    case kBuWriteBdAddr:
        if (error) {
            snprintf(buWhy, sizeof(buWhy), "Write BD_ADDR failed (error %d)", error);
            failBringUp(buWhy);
            return;
        }
        memcpy(chipAddress, address, sizeof(chipAddress));
        chipAddressSet = true;
        finishBringUpSuccess();
        return;
    case kBuReaddressCmd:
        setMode(kIdle);
        if (!error) {
            memcpy(chipAddress, address, sizeof(chipAddress));
            chipAddressSet = true;
            buPhase = kBuIdle;
            state = kReady;
            chipDirty = false;
            return;
        }
        IOLog("SwitchBluetooth: Write BD_ADDR for the staged address failed (error %d)\n", error);
        beginPowerCycle();
        return;
    default:
        break;
    }
}

void SwitchBluetooth::onBringUpTimer()
{
    if (pendingBaudSettle) {
        pendingBaudSettle = false;
        finishHostBaud();
        return;
    }
    if (asleep && sleepPhase != 0) {
        if (sleepPhase == 1 || sleepPhase == 3 || sleepPhase == 6) {
            advanceSleepOnLoop();
        } else if (sleepPhase == 2 || sleepPhase == 4) {
            cmdWaiting = false;
            if (sleepInject) {
                injectOp = 0;
                sleepInject = false;
            }
            onSleepCmdDone(ETIMEDOUT);
        } else if (sleepPhase == 5) {
            txWanted = false;
            sleepDrained = !tx.used() && !txDmaBytes;
            sleepPhase = 6;
            bringUpTimer->setTimeoutUS((kFifoBytes + 1) * 10 * 1000000 / baud + 1);
        } else if (sleepPhase == 7) {
            finishSleepOnLoop();
        }
        return;
    }
    if (cmdWaiting) {
        cmdWaiting = false;
        if (startDeliveryGrace("an HCI command", buPhase))
            return;
        onBringUpCmdDone(ETIMEDOUT, nullptr, 0);
        return;
    }
    switch (buPhase) {
    case kBuPowerOffWait:
        beginHostBaud(kInitBaud);
        power(true);
        buPhase = kBuPowerOnWait;
        bringUpTimer->setTimeoutMS(kPowerOnMs);
        break;
    case kBuPowerOnWait:
        finishHostBaud();
        buResetStage = 0;
        buTriesLeft = 6;
        startResetStep();
        break;
    case kBuBaudSettle: {
        finishHostBaud();
        const BuPhase next = buAfterBaud;
        buAfterBaud = kBuIdle;
        flushRx();
        if (next == kBuResetCmd) {
            sendKernelCmd(OP_RESET, nullptr, 0, kCommandMs, kBuResetCmd);
        } else if (next == kBuPostResetCmd) {
            sendKernelCmd(OP_RESET, nullptr, 0, kCommandMs, kBuPostResetCmd);
        } else if (next == kBuFastSettle) {
            sendKernelCmd(OP_READ_VERSION, nullptr, 0, kCommandMs, kBuFastVerify);
        } else if (next == kBuFastVerify) {
            finishFastSwitch(false);
        }
        break;
    }
    case kBuMinidriverWait:
        beginPatchDownload();
        break;
    case kBuLaunchWait:
        buResetStage = 0;
        buTriesLeft = 2;
        buWakeHighActive = false;
        startPostResetStep();
        break;
    case kBuPostWakeHighWait:
        buResetStage = 2;
        buTriesLeft = 2;
        startPostResetStep();
        break;
    case kBuRetryWait:
        beginPowerCycle();
        break;
    case kBuCheckDeliveryGrace:
        finishDeliveryGrace();
        break;
    default:
        break;
    }
}

void SwitchBluetooth::bringUpTimerFired(OSObject *owner, IOTimerEventSource *)
{
    static_cast<SwitchBluetooth *>(owner)->onBringUpTimer();
}

// ---- Work loop UART/mode helpers ---------------------------------------------------------------------------------

// Work loop: T210 cannot clear the RX FIFO in FIFO mode, so FIFO mode goes off, clears, then comes back on.
// UART interrupts are masked during the FCR sequence while CPU interrupts remain enabled across the hardware settle.
void SwitchBluetooth::resetRxFifo()
{
    IOInterruptState s = IOSimpleLockLockDisableInterrupt(hwLock);
    leaveRxDmaLocked(false);
    rxFrame.lost = true;
    switch_mmio_write32(uart, IER, 0);
    const uint32_t fcr = FCR_RX_TRIG_16 | FCR_TX_TRIG_16;
    switch_mmio_write32(uart, FCR, fcr);
    IOSimpleLockUnlockEnableInterrupt(hwLock, s);
    IODelay(60);
    s = IOSimpleLockLockDisableInterrupt(hwLock);
    switch_mmio_write32(uart, FCR, fcr | FCR_CLEAR_RX);
    switch_mmio_write32(uart, FCR, fcr | FCR_ENABLE);
    (void)switch_mmio_read32(uart, SPR);
    IOSimpleLockUnlockEnableInterrupt(hwLock, s);
    IODelay(20);
    s = IOSimpleLockLockDisableInterrupt(hwLock);
    switch_mmio_write32(uart, IER, ier);
    IOSimpleLockUnlockEnableInterrupt(hwLock, s);
}

void SwitchBluetooth::flushRx()
{
    resetRxFifo();
    const IOInterruptState s = IOSimpleLockLockDisableInterrupt(hwLock);
    __atomic_store_n(&rx.tail, __atomic_load_n(&rx.head, __ATOMIC_ACQUIRE), __ATOMIC_RELEASE);
    rxStalled = false;
    rxFault = false;
    rxFifoResetPending = false;
    rxFaultRun = 0;
    stormCleared = false;
    rxFrame = {};
    rxPacketDone = false;
    uint32_t want = chipOn ? ier | IER_RX : ier & ~IER_RX;
    if (tx.used() && !txDmaBytes)
        want |= IER_THRI;
    if (want != ier) {
        ier = want;
        switch_mmio_write32(uart, IER, ier);
    }
    enterRxDmaLocked();
    IOSimpleLockUnlockEnableInterrupt(hwLock, s);
    h4.state = 0;
}

void SwitchBluetooth::setMode(Mode m)
{
    const Mode was = mode;
    mode = m;
#if DEVELOPMENT || DEBUG
    if (was == kClient && mode != kClient)
        logStats(true);
#endif
    if (mode == kClient && was != kClient)
        statsAt = mach_absolute_time();
    if (mode == kClient)
        resetClientFraming();
    const IOInterruptState s = IOSimpleLockLockDisableInterrupt(hwLock);
    framePackets = mode == kClient;
    if (framePackets && !rx.used())
        syncFramerLocked();
    IOSimpleLockUnlockEnableInterrupt(hwLock, s);
    __atomic_store_n(&clientBlocked, false, __ATOMIC_SEQ_CST);
    deliver();
}

// ---- BD address --------------------------------------------------------------------------------------------------

void SwitchBluetooth::publishAddressProperties()
{
    publishAddressBytes(address);
}

bool SwitchBluetooth::adoptStagedAddress()
{
    const int found = __atomic_load_n(&gStagedState, __ATOMIC_ACQUIRE);
    if (found != kStagedFound)
        return false;
    uint8_t staged[6];
    memcpy(staged, gStaged, sizeof(staged));
    if (haveAddress && !memcmp(staged, address, 6))
        return false;
    IOLog("SwitchBluetooth: BD %02x:%02x:%02x:%02x:%02x:%02x from the staged Joy-Con pairing (Horizon's), was "
          "%02x:%02x:%02x:%02x:%02x:%02x (%s)\n",
          staged[0], staged[1], staged[2], staged[3], staged[4], staged[5], address[0], address[1], address[2],
          address[3], address[4], address[5], haveAddress ? addressFrom : "chip default");
    memcpy(address, staged, 6);
    haveAddress = true;
    addressFrom = "staged";
    publishAddressProperties();
    return true;
}

// ---- Kernel control ----------------------------------------------------------------------------------------------

void SwitchBluetooth::kickReaddress()
{
    onLoop([this] {
        if (state == kReady && !client && !chipDirty && !__atomic_load_n(&rxFault, __ATOMIC_RELAXED)) {
            stagedChecked = false;
            startBringUp(true, false);
        }
    });
}

errno_t SwitchBluetooth::ctlConnect(kern_ctl_ref, struct sockaddr_ctl *sac, void **unitinfo)
{
    SwitchBluetooth *self = gDriver;
    if (__atomic_load_n(&gStagedState, __ATOMIC_ACQUIRE) == kStagedUnread) {
        uint8_t staged[6];
        if (readStagedAddress(staged)) {
            memcpy(gStaged, staged, sizeof(gStaged));
            __atomic_store_n(&gStagedState, kStagedFound, __ATOMIC_RELEASE);
            publishAddressBytes(staged);
        } else {
            __atomic_store_n(&gStagedState, kStagedNone, __ATOMIC_RELEASE);
        }
    }
    errno_t error = 0;
    char line[400] = {};
    uint8_t addr[6] = {};
    bool copyAddr = false;
    self->onLoop([&] {
        if (self->asleep || self->state <= kBusy) {
            error = EAGAIN;
        } else if (self->client) {
            error = EBUSY;
        } else {
            const bool stagedPending =
                !self->stagedChecked && __atomic_load_n(&gStagedState, __ATOMIC_ACQUIRE) != kStagedNone;
            const bool readdress =
                stagedPending ||
                (self->haveAddress &&
                 (!self->chipAddressSet || (memcmp(self->chipAddress, self->address, sizeof(self->address)) != 0)));
            if (self->state == kFailed || self->chipDirty || __atomic_load_n(&self->rxFault, __ATOMIC_RELAXED)) {
                self->startBringUp(false, false);
                error = EAGAIN;
            } else if (readdress) {
                self->startBringUp(true, false);
                error = EAGAIN;
            } else {
                self->client = sac->sc_unit;
                self->clientUsed = false;
                self->flushRx();
                self->setMode(kClient);
                self->describe(line, sizeof(line));
                copyAddr = self->haveAddress;
                if (copyAddr)
                    memcpy(addr, self->address, sizeof(addr));
            }
        }
    });
    if (error)
        return error;
    *unitinfo = self;
    IOLog("SwitchBluetooth: client %u connected: %s\n", sac->sc_unit, line);
    if (copyAddr)
        switch_joycon_bluetooth_address(addr);
    return 0;
}

errno_t SwitchBluetooth::ctlDisconnect(kern_ctl_ref, u_int32_t unit, void *)
{
    SwitchBluetooth *self = gDriver;
    bool mine = false;
    bool wasStalled = false;
    char line[400] = {};
    self->onLoop([&] {
        mine = self->client == unit;
        if (!mine)
            return;
        self->client = 0;
        self->chipDirty |= self->clientUsed;
        self->pendingBaud = 0;
        if (self->pendingBaudSettle) {
            self->pendingBaudSettle = false;
            self->bringUpTimer->cancelTimeout();
            self->finishHostBaud();
        }
        wasStalled = self->rxStalled;
        self->setMode(kIdle);
        switch_wake_bt_reset();
        if (self->chipDirty)
            self->power(false);
        self->describe(line, sizeof(line));
        if (self->chipDirty && !self->asleep)
            self->startBringUp(false, false);
    });
    if (mine)
        IOLog("SwitchBluetooth: client %u gone%s: %s\n", unit, wasStalled ? " (RX was stalled)" : "", line);
    return 0;
}

errno_t SwitchBluetooth::ctlSend(kern_ctl_ref, u_int32_t unit, void *, mbuf_t m, int)
{
    return gDriver->clientSend(unit, m);
}

errno_t SwitchBluetooth::clientSend(u_int32_t unit, mbuf_t m)
{
    errno_t error = 0;
    onLoop([&] {
        if (client != unit) {
            error = ENOTCONN;
            return;
        }
        clientUsed = true;
        size_t total = 0;
        for (mbuf_t n = m; n; n = mbuf_next(n))
            total += mbuf_len(n);
        mbuf_t n = m;
        size_t base = 0;
        size_t off = 0;
        while (!error && off < total) {
            while (base + mbuf_len(n) <= off) {
                base += mbuf_len(n);
                n = mbuf_next(n);
            }
            const uint8_t *bytes = static_cast<const uint8_t *>(mbuf_data(n)) + (off - base);
            if (!txFrame.state && !framingLost && bytes[0] == H4_COMMAND && total - off >= 4) {
                uint8_t packet[4 + 255];
                if (!mbuf_copydata(m, off, 4, packet) && total - off >= 4u + packet[3] &&
                    !mbuf_copydata(m, off, 4u + packet[3], packet)) {
                    const size_t size = 4u + packet[3];
                    error = clientCommand(packet, size);
                    off += size;
                    continue;
                }
            }
            const size_t taken = noteClientTx(bytes, base + mbuf_len(n) - off);
            if (!switch_bt_tx_queue_push(&clientTx, bytes, taken, false, 0))
                error = ENOBUFS;
            off += taken;
        }
        if (!error)
            pumpTx();
    });
    mbuf_freem(m);
    return error;
}

// struct termios in, as a tty: output speed switches asynchronously once queued TX bytes leave the ring.
errno_t SwitchBluetooth::ctlSetopt(kern_ctl_ref, u_int32_t unit, void *, int opt, void *data, size_t len)
{
    SwitchBluetooth *self = gDriver;
    const uint32_t name = static_cast<uint32_t>(opt);
    if (name != TIOCSETA && name != TIOCSETAW && name != TIOCSETAF)
        return ENOPROTOOPT;
    if (!data || len < sizeof(struct termios))
        return EINVAL;
    struct termios t;
    memcpy(&t, data, sizeof(t));
    const uint32_t rate = static_cast<uint32_t>(t.c_ospeed ? t.c_ospeed : t.c_ispeed);
    if (rate && rate != 3000000 && rate != 1000000 && (rate < 9600 || rate > 921600))
        return EINVAL;
    errno_t error = 0;
    self->onLoop([&] {
        if (self->client != unit) {
            error = ENOTCONN;
            return;
        }
        if (rate && rate != self->baud) {
            self->clientUsed = true;
            self->pumpTx();
            if (!self->tx.used() && !self->txDmaBytes) {
                self->pendingBaud = 0;
                self->pendingBaudSettle = true;
                self->beginHostBaud(rate);
                self->bringUpTimer->setTimeoutMS(2);
            } else {
                self->pendingBaud = rate;
                __atomic_store_n(&self->txWanted, true, __ATOMIC_SEQ_CST);
                if (!self->tx.used() && !self->txDmaBytes) {
                    self->pendingBaud = 0;
                    self->pendingBaudSettle = true;
                    self->beginHostBaud(rate);
                    self->bringUpTimer->setTimeoutMS(2);
                }
            }
        }
        self->tio = t;
        self->tio.c_ispeed = self->tio.c_ospeed = rate ? rate : self->baud;
    });
    return error;
}

errno_t SwitchBluetooth::ctlGetopt(kern_ctl_ref, u_int32_t, void *, int opt, void *data, size_t *len)
{
    SwitchBluetooth *self = gDriver;
    if (static_cast<uint32_t>(opt) != TIOCGETA)
        return ENOPROTOOPT;
    if (!data) {
        *len = sizeof(struct termios);
        return 0;
    }
    if (*len < sizeof(struct termios))
        return EINVAL;
    struct termios snapshot = {};
    self->onLoop([&] {
        self->tio.c_ispeed = self->tio.c_ospeed = self->pendingBaud ? self->pendingBaud : self->baud;
        snapshot = self->tio;
    });
    memcpy(data, &snapshot, sizeof(snapshot));
    *len = sizeof(struct termios);
    return 0;
}

// The client read: room again in its socket for what deliver() had to leave in the ring.
void SwitchBluetooth::ctlRcvd(kern_ctl_ref, u_int32_t, void *, int)
{
    SwitchBluetooth *self = gDriver;
    if (__atomic_exchange_n(&self->clientBlocked, false, __ATOMIC_SEQ_CST))
        self->signalDeliver();
}

// ---- Start -------------------------------------------------------------------------------------------------------

void SwitchBluetooth::run()
{
    struct kern_ctl_reg reg = {};
    strlcpy(reg.ctl_name, kControlName, sizeof(reg.ctl_name));
    reg.ctl_flags = CTL_FLAG_REG_SOCK_STREAM | CTL_FLAG_REG_EXTENDED;
    reg.ctl_sendsize = 64 * 1024;
    reg.ctl_recvsize = 64 * 1024;
    reg.ctl_connect = &SwitchBluetooth::ctlConnect;
    reg.ctl_disconnect = &SwitchBluetooth::ctlDisconnect;
    reg.ctl_send = &SwitchBluetooth::ctlSend;
    reg.ctl_setopt = &SwitchBluetooth::ctlSetopt;
    reg.ctl_getopt = &SwitchBluetooth::ctlGetopt;
    reg.ctl_rcvd = &SwitchBluetooth::ctlRcvd;
    const errno_t registered = ctl_register(&reg, &control);
    if (registered)
        IOLog("SwitchBluetooth: kernel control %s not registered (%d)\n", kControlName, registered);

    if (!patch)
        IOLog("SwitchBluetooth: no /arm-io/bluetooth switch,patchram; trying the ROM firmware\n");
    onLoop([this] {
        startBringUp(false, true);
    });
}

namespace {
void startThread(void *, wait_result_t)
{
    SwitchBluetooth *driver = OSTypeAlloc(SwitchBluetooth);
    IOService *resources = IOService::getResourceService();
    if (!driver || !driver->init() || !resources || !driver->attach(resources)) {
        IOLog("SwitchBluetooth: attach failed\n");
        OSSafeReleaseNULL(driver);
        return;
    }
    if (!driver->start(resources)) {
        driver->detach(resources);
        driver->release();
        return;
    }
    gDriver = driver;
    driver->release();  // the attachment keeps it
    gDriver->run();
}
}

// ---- System sleep --------------------------------------------------------------------------------------------------

void SwitchBluetooth::setBtWake(bool assertWake)
{
    if (assertWake && lpmTimerArmed) {
        lpmTimerArmed = false;
        lpmTimer->cancelTimeout();
    }
    if (btWakeAsserted == assertWake)
        return;
    btWakeAsserted = assertWake;
    setPin(PH3, GPIO_OUT, !assertWake);
}

void SwitchBluetooth::scheduleBtWakeRelease()
{
    if (!lpmEnabled || !lpmTimer || asleep || !chipOn)
        return;
    if (btwakeCount != 0 || tx.used() || txDmaBytes)
        return;
    lpmLastActivityAbs = mach_absolute_time();
    if (lpmTimerArmed)
        return;
    lpmTimerArmed = true;
    lpmTimer->setTimeoutMS(200);
}

void SwitchBluetooth::lpmTimerFired(OSObject *owner, IOTimerEventSource *)
{
    auto *self = static_cast<SwitchBluetooth *>(owner);
    self->lpmTimerArmed = false;
    if (!self->lpmEnabled || self->asleep || !self->chipOn)
        return;
    if (self->btwakeCount != 0 || self->tx.used() || self->txDmaBytes) {
        self->scheduleBtWakeRelease();
        return;
    }
    const uint64_t now = mach_absolute_time();
    uint64_t idleAbs = 0;
    nanoseconds_to_absolutetime(200000000ULL, &idleAbs);
    if (now < self->lpmLastActivityAbs + idleAbs) {
        uint64_t remNs = 0;
        absolutetime_to_nanoseconds((self->lpmLastActivityAbs + idleAbs) - now, &remNs);
        self->lpmTimerArmed = true;
        self->lpmTimer->setTimeoutUS(static_cast<uint32_t>(remNs / 1000u));
        return;
    }
    if (!self->pin(PH5, GPIO_IN)) {
        self->scheduleBtWakeRelease();
        return;
    }
    self->setBtWake(false);
}

void SwitchBluetooth::hostWakeAction(OSObject *owner, IOInterruptEventSource *, int)
{
    auto *self = static_cast<SwitchBluetooth *>(owner);
    if (self->asleep || !self->chipOn)
        return;
    self->setBtWake(true);
    self->scheduleBtWakeRelease();
}

void SwitchBluetooth::btwakeChange(int delta)
{
    onLoop([this, delta] {
        if (delta > 0) {
            ++btwakeCount;
            if (!asleep && chipOn)
                setBtWake(true);
        } else if (delta < 0 && btwakeCount > 0) {
            if (--btwakeCount == 0)
                scheduleBtWakeRelease();
        }
    });
}

void SwitchBluetooth::startSleepOnLoop()
{
    asleep = true;
    txPaused = true;
    pendingBaud = 0;
    if (pendingBaudSettle) {
        pendingBaudSettle = false;
        finishHostBaud();
    }
    bringUpTimer->cancelTimeout();
    injectTimer->cancelTimeout();
    coexTimer->cancelTimeout();
    lpmTimer->cancelTimeout();
    lpmTimerArmed = false;
    if (hostWakeIrq)
        hostWakeIrq->disable();
    const bool up = state == kReady && chipOn;
    slept = up;
    sleepHostWake = false;
    if (!up) {
        sleepPhase = 0;
        sleepDone = true;
        return;
    }
    sleepDone = false;
    setBtWake(true);
    sleepLinksDropped = 0;
    sleepHandleCount = 0;
    sleepHandleIdx = 0;
    sleepAsked = 0;
    sleepDrained = true;
    sleepBoundary = mode != kClient || ((txFrame.state == 0u) && !framingLost);
    if (sleepBoundary) {
        sleepHandleCount = switch_wake_bt_controllers(sleepHandles, SWITCH_BT_BUTTON_LINKS);
        sleepDiscBefore = disconnects;
        if (mode == kClient && (sentCount != 0u || injectOp != 0u)) {
            sleepPhase = 1;
            bringUpTimer->setTimeoutMS(kInjectMs);
            return;
        }
        sleepPhase = 2;
    } else {
        sleepPhase = 5;
    }
    advanceSleepOnLoop();
}

void SwitchBluetooth::advanceSleepOnLoop()
{
    if (sleepPhase == 1) {
        bringUpTimer->cancelTimeout();
        if (sentCount != 0u || injectOp != 0u) {
            sleepBoundary = false;
            sleepPhase = 5;
        } else {
            sleepPhase = 2;
        }
    }
    if (sleepPhase == 2) {
        if (sleepHandleIdx < sleepHandleCount) {
            const uint16_t h = sleepHandles[sleepHandleIdx++];
            const uint8_t p[3] = {static_cast<uint8_t>(h), static_cast<uint8_t>(h >> 8), 0x15};
            if (mode == kClient) {
                if (tx.space() < 4u + sizeof(p)) {
                    onSleepCmdDone(ETIMEDOUT);
                    return;
                }
                injectOp = OP_DISCONNECT;
                sleepInject = true;
                uint32_t head = tx.head;
                tx.data[head++ & (kRingBytes - 1)] = H4_COMMAND;
                tx.data[head++ & (kRingBytes - 1)] = static_cast<uint8_t>(OP_DISCONNECT);
                tx.data[head++ & (kRingBytes - 1)] = static_cast<uint8_t>(OP_DISCONNECT >> 8);
                tx.data[head++ & (kRingBytes - 1)] = sizeof(p);
                for (uint8_t b : p)
                    tx.data[head++ & (kRingBytes - 1)] = b;
                __atomic_store_n(&tx.head, head, __ATOMIC_RELEASE);
                kickTx();
                bringUpTimer->setTimeoutMS(kInjectMs);
            } else {
                setMode(kKernel);
                sendKernelCmd(OP_DISCONNECT, p, sizeof(p), kCommandMs, kBuIdle);
            }
            return;
        }
        if (sleepAsked > 0 && disconnects - sleepDiscBefore < sleepAsked) {
            sleepPhase = 3;
            bringUpTimer->setTimeoutMS(1000);
            return;
        }
        sleepPhase = 3;
    }
    if (sleepPhase == 3) {
        bringUpTimer->cancelTimeout();
        const unsigned done = disconnects - sleepDiscBefore;
        if (sleepAsked != sleepHandleCount || done < sleepAsked)
            IOLog("SwitchBluetooth: sleep: %u of %u controllers disconnected (%u asked)\n", done, sleepHandleCount,
                  sleepAsked);
        sleepLinksDropped = done < sleepAsked ? done : sleepAsked;
        sleepPhase = 4;
    }
    if (sleepPhase == 4) {
        if (lpmEnabled) {
            sleepHostWake = true;
            sleepPhase = 5;
        } else {
            uint8_t params[SWITCH_BT_SLEEP_PARAMS];
            switch_bt_sleep_mode_params(params, true);
            if (mode == kClient) {
                if (tx.space() < 4u + sizeof(params)) {
                    onSleepCmdDone(ETIMEDOUT);
                    return;
                }
                injectOp = OP_BCM_SLEEP_MODE;
                sleepInject = true;
                uint32_t head = tx.head;
                tx.data[head++ & (kRingBytes - 1)] = H4_COMMAND;
                tx.data[head++ & (kRingBytes - 1)] = static_cast<uint8_t>(OP_BCM_SLEEP_MODE);
                tx.data[head++ & (kRingBytes - 1)] = static_cast<uint8_t>(OP_BCM_SLEEP_MODE >> 8);
                tx.data[head++ & (kRingBytes - 1)] = sizeof(params);
                for (uint8_t b : params)
                    tx.data[head++ & (kRingBytes - 1)] = b;
                __atomic_store_n(&tx.head, head, __ATOMIC_RELEASE);
                kickTx();
                bringUpTimer->setTimeoutMS(kInjectMs);
            } else {
                setMode(kKernel);
                sendKernelCmd(OP_BCM_SLEEP_MODE, params, sizeof(params), kCommandMs, kBuIdle);
            }
            return;
        }
    }
    if (sleepPhase == 5) {
        if (tx.used() || txDmaBytes) {
            __atomic_store_n(&txWanted, true, __ATOMIC_SEQ_CST);
            if (tx.used() || txDmaBytes) {
                bringUpTimer->setTimeoutMS(kWriteMs);
                return;
            }
        }
        bringUpTimer->cancelTimeout();
        txWanted = false;
        sleepDrained = true;
        sleepPhase = 6;
        bringUpTimer->setTimeoutUS((kFifoBytes + 1) * 10 * 1000000 / baud + 1);
        return;
    }
    if (sleepPhase == 6) {
        if (sleepHostWake)
            setBtWake(false);
        const IOInterruptState s = IOSimpleLockLockDisableInterrupt(hwLock);
        switch_mmio_write32(uart, MCR, MCR_CTS_EN);
        IOSimpleLockUnlockEnableInterrupt(hwLock, s);
        sleepPhase = 7;
        bringUpTimer->setTimeoutUS(2 * 10 * 1000000 / baud + 20);
        return;
    }
    if (sleepPhase == 7)
        finishSleepOnLoop();
}

void SwitchBluetooth::onSleepCmdDone(int error)
{
    bringUpTimer->cancelTimeout();
    if (sleepPhase == 2) {
        if (!error)
            ++sleepAsked;
        if (mode == kKernel && sleepHandleIdx >= sleepHandleCount)
            setMode(kIdle);
        advanceSleepOnLoop();
    } else if (sleepPhase == 4) {
        if (mode == kKernel)
            setMode(kIdle);
        sleepHostWake = error == 0;
        lpmEnabled = sleepHostWake;
        sleepPhase = 5;
        advanceSleepOnLoop();
    }
}

void SwitchBluetooth::finishSleepOnLoop()
{
    sleepPhase = 0;
    deliver();
    const IOInterruptState s = IOSimpleLockLockDisableInterrupt(hwLock);
    leaveRxDmaLocked(true);
    switch_mmio_write32(uart, IER, 0);
    IOSimpleLockUnlockEnableInterrupt(hwLock, s);
    switch_power_journal("SwitchBluetooth: sleep: %u controllers dropped, host wake %s%s%s", sleepLinksDropped,
                         sleepHostWake ? "on (PH5, PMC 52)" : "off", sleepBoundary ? "" : " (client mid-packet)",
                         sleepDrained ? "" : "; TX not drained");
    sleepDone = true;
    gate->commandWakeup(&sleepDone, true);
}

// Returns whether the controller will wake the host (PMC wake event 52).
bool SwitchBluetooth::sleep()
{
    bool hostWake = false;
    gate->runAction(
        [](OSObject *owner, void *out, void *, void *, void *) -> IOReturn {
            auto *self = static_cast<SwitchBluetooth *>(owner);
            self->startSleepOnLoop();
            while (!self->sleepDone)
                self->gate->commandSleep(&self->sleepDone, THREAD_UNINT);
            *static_cast<bool *>(out) = self->sleepHostWake;
            return kIOReturnSuccess;
        },
        &hostWake);
    return hostWake;
}

void SwitchBluetooth::wakeOnLoop()
{
    if (!asleep)
        return;
    if (slept) {
        const uint32_t rate = baud;
        setupUart(false);  // RTS stays off: what the controller holds must not come at the reset rate
        if (rate != baud)
            beginHostBaud(rate);
        flushRx();  // resetRxFifo settles >80 us, restores IER, and re-arms RX DMA
        const IOInterruptState s = IOSimpleLockLockDisableInterrupt(hwLock);
        switch_mmio_write32(uart, MCR, MCR_CTS_EN | MCR_RTS_EN | MCR_RTS);
        IOSimpleLockUnlockEnableInterrupt(hwLock, s);
        setBtWake(true);
        switch_power_journal("SwitchBluetooth: wake: UART-D at %u baud again, awake LPM %s", baud,
                             lpmEnabled ? "on" : "off");
    }
    if (hostWakeIrq)
        hostWakeIrq->enable();
    asleep = slept = false;
    txPaused = false;
    if (hciSeq.active != SWITCH_BT_INJ_NONE) {
        injectTimerSeq = hciSeq.seq;
        injectTimer->setTimeoutMS(kInjectMs);
    }
    pumpTx();
    scheduleBtWakeRelease();
}

void SwitchBluetooth::wake()
{
    onLoop([this] {
        wakeOnLoop();
    });
}

extern "C" bool switch_bluetooth_suspend(void)
{
    SwitchBluetooth *self = __atomic_load_n(&gDriver, __ATOMIC_ACQUIRE);
    return (self != nullptr) && self->sleep();
}

extern "C" void switch_bluetooth_resume(void)
{
    if (SwitchBluetooth *self = __atomic_load_n(&gDriver, __ATOMIC_ACQUIRE))
        self->wake();
}

// ---- /dev/btwake ---------------------------------------------------------------------------------------------------
//
// bluetoothd's HCI transport is H4BC (BT_HCI_TRANSPORT, set for it by kern_exec.c; J120's ADT transport-encoding 3):
// H4 framing over the same POSIX driver and kernel control, plus Apple's BT_WAKE line as a device it opens before it
// sends after an idle spell and closes 200 ms after the last packet (21H461 bluetoothd sub_1000dd9f0 / sub_1000dda74),
// and a prepare-to-terminate step the plain "H4" transport lacks: its ops table has a NULL there (+0x60), so every
// stack terminate jumped to address 0 (r8a 11-05 15:19:42: SIGSEGV when Bluetooth was turned off in Settings, then a
// crash loop, each relaunch terminating the stack again for the saved "off"). Here BT_WAKE stays asserted while the
// chip is up (sleep mode off, bring-up), so the device's open and close succeed and change nothing; without the node
// H4BC would log "Unable to turn on BT)_WAKE signal" at every wake. One line at the first open.
namespace {
uint32_t gBtwakeOpens;

int btwakeOpen(dev_t, int, int, struct proc *)
{
    if (!__atomic_fetch_add(&gBtwakeOpens, 1, __ATOMIC_RELAXED))
        os_log(OS_LOG_DEFAULT, "SwitchBluetooth: /dev/btwake opened (H4BC awake LPM active on PH3/PH5)");
    if (SwitchBluetooth *self = __atomic_load_n(&gDriver, __ATOMIC_ACQUIRE))
        self->btwakeChange(+1);
    return 0;
}

int btwakeClose(dev_t, int, int, struct proc *)
{
    if (SwitchBluetooth *self = __atomic_load_n(&gDriver, __ATOMIC_ACQUIRE))
        self->btwakeChange(-1);
    return 0;
}

const struct cdevsw kBtwake = {btwakeOpen, btwakeClose, eno_rdwrt, eno_rdwrt, eno_ioctl, eno_stop, eno_reset,
                               nullptr,    eno_select,  eno_mmap,  eno_strat, eno_getc,  eno_putc, 0};

void publishBtwake()
{
    const int major = cdevsw_add(-1, &kBtwake);
    if (major < 0 ||
        !devfs_make_node(makedev(static_cast<uint32_t>(major), 0), DEVFS_CHAR, UID_ROOT, GID_WHEEL, 0666, "btwake")) {
        IOLog("SwitchBluetooth: /dev/btwake not created (major %d); bluetoothd logs a BT_WAKE error at each wake\n",
              major);
    }
}

bool bluetoothDisabled()
{
    uint32_t off = 0;
    return (PE_parse_boot_argn("switch-no-bt", &off, sizeof(off)) != 0) && (off != 0u);
}
}  // namespace

extern "C" void switch_bluetooth_rail_link_key(const uint8_t address[6], const uint8_t key[16])
{
    IOSimpleLock *lock = __atomic_load_n(&gRailKeyLock, __ATOMIC_ACQUIRE);
    if (!lock)
        return;
    uint8_t hciAddr[6];
    switch_bt_addr_from_display(hciAddr, address);
    IOSimpleLockLock(lock);
    switch_bt_rail_key_set(&gRailKeys, hciAddr, key);
    IOSimpleLockUnlock(lock);
}

extern "C" int switch_bluetooth_start(void)
{
    if (bluetoothDisabled())
        return 0;
    static volatile bool started;
    if (__atomic_exchange_n(&started, true, __ATOMIC_ACQ_REL))
        return 0;
    __atomic_store_n(&gRailKeyLock, IOSimpleLockAlloc(), __ATOMIC_RELEASE);
    publishAddress();
    publishBtwake();
    thread_t thread = THREAD_NULL;
    if (kernel_thread_start(&startThread, nullptr, &thread) != KERN_SUCCESS) {
        IOLog("SwitchBluetooth: thread start failed\n");
        return -1;
    }
    thread_deallocate(thread);
    return 0;
}

// kern_exec.c load_init_program, through SwitchNVRAM's switch_nvram_data_mounted: Data is mounted and launchd not yet
// started. A staged address is published now, so that bluetoothd reads it as local-mac-address when it starts and
// never sees another one (see the header, "BD address"); the controller gets it at bluetoothd's first connect.
extern "C" void switch_bluetooth_data_mounted(void)
{
    if (bluetoothDisabled())
        return;
#if DEVELOPMENT || DEBUG
    const uint64_t began = mach_absolute_time();
#endif
    uint8_t staged[6];
    if (readStagedAddress(staged)) {
        memcpy(gStaged, staged, sizeof(gStaged));
        __atomic_store_n(&gStagedState, kStagedFound, __ATOMIC_RELEASE);
        publishAddressBytes(staged);
        IOLog("SwitchBluetooth: BD %02x:%02x:%02x:%02x:%02x:%02x from the staged Joy-Con pairing (Horizon's), in "
              "place before launchd\n",
              staged[0], staged[1], staged[2], staged[3], staged[4], staged[5]);
        if (SwitchBluetooth *self = __atomic_load_n(&gDriver, __ATOMIC_ACQUIRE))
            self->kickReaddress();
    } else {
        __atomic_store_n(&gStagedState, kStagedNone, __ATOMIC_RELEASE);
    }
#if DEVELOPMENT || DEBUG
    const uint64_t read = mach_absolute_time();
#endif
    announceAddressToRails();
#if DEVELOPMENT || DEBUG
    uint64_t readNs = 0, toldNs = 0;
    absolutetime_to_nanoseconds(read - began, &readNs);
    absolutetime_to_nanoseconds(mach_absolute_time() - read, &toldNs);
    IOLog("SwitchBluetooth: before launchd: staged address read in %llu ms, the Joy-Con rails told it in %llu ms\n",
          readNs / 1000000, toldNs / 1000000);
    __atomic_store_n(&gRomDataMounted, true, __ATOMIC_SEQ_CST);
    if (SwitchBluetooth *self = __atomic_load_n(&gDriver, __ATOMIC_SEQ_CST))
        self->flushRomDump();
#endif
}
