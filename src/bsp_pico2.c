/* Raspberry Pi Pico 2: the lean-bsp contract on top of pico-sdk, for both RP2350 cores.
 *
 * UART 0 is the USB serial port the RP2350 serves itself (pico_stdio_usb), so it exists only while
 * the firmware services USB, and so does the vendor reset interface picotool reaches the board
 * through. Hence the three rules this file follows:
 *  - main() waits for a host to open the port (DTR) before the application starts: nothing it
 *    prints is lost, whenever the host comes;
 *  - UART 0 enables interrupts while it moves bytes, since only the USB interrupt does;
 *  - once app_main returns, main() parks with interrupts enabled, so the board stays reachable.
 * The application runs on core 0 of the pair; core 1 is its one helper (contract 1.6), which stays
 * in the boot ROM's wait until the application first starts it. */
#include <limits.h>

#include "bsp_api.h"
#include "bsp_nvm.h"

#include "hardware/clocks.h"
#include "hardware/gpio.h"
#include "hardware/structs/io_qspi.h"
#include "hardware/structs/sio.h"
#include "hardware/structs/usb.h"
#include "hardware/sync.h"
#include "hardware/watchdog.h"
#include "hardware/xip_cache.h"
#include "pico/multicore.h"
#include "pico/stdio/driver.h"
#include "pico/stdio_usb.h"
#include "pico/stdlib.h"
#include "tusb.h"

#ifdef __arm__
#include "hardware/irq.h"
#include "hardware/structs/m33.h"
#include "hardware/structs/m33_eppb.h"
#include "hardware/structs/nvic.h"
#else
#include "hardware/irq.h"
#include "hardware/regs/rvcsr.h"
#include "hardware/riscv.h"
#endif

static const bsp_capabilities_t capabilities = {
    .board_name = "pico2",
    .n_uarts = 1,
    .n_leds = 1,
    .n_buttons = 1,
    .has_cycle_counter = true,
    .n_nvm_regions = BSP_N_NVM_REGIONS,
    .nvm_regions = bsp_nvm_regions,
};

const bsp_capabilities_t *bsp_get_capabilities(void) { return &capabilities; }

/* ---- the application hooks' defaults ---- */

__attribute__((weak)) void app_init(void) {}

/* app_tick's default is an alias, so main() can tell whether the application overrides it and
 * not run a 1 ms timer interrupt for nothing. */
void lean_bsp_default_app_tick(uint32_t tick_ms) { (void)tick_ms; }
void app_tick(uint32_t tick_ms) __attribute__((weak, alias("lean_bsp_default_app_tick")));

__attribute__((weak)) void app_on_fault(uint32_t reason, uintptr_t pc) {
    (void)reason;
    (void)pc;
}

__attribute__((weak)) void app_on_exit(int code) { (void)code; }  /* main() then parks the CPU */

__attribute__((weak)) void app_helper_main(unsigned helper, void *ctx) {  /* the helper then parks */
    (void)helper;
    (void)ctx;
}

/* ---- UART 0 after a fault ----
 * Inside isr_hardfault (above every interrupt) or isr_riscv_machine_exception (interrupts off), the
 * USB interrupt never runs, nor does pico-sdk's stdio worker, so at most the first packet of
 * app_on_fault's report would leave. Once a fault handler has set in_fault, UART 0 drives TinyUSB by
 * hand instead: it runs the USB interrupt's handler whenever the controller has something for it,
 * then tud_task, and writes through TinyUSB's CDC buffer, around pico-sdk's stdio and its mutex, which
 * the fault may have left held. It gives up after BSP_FAULT_USB_TIMEOUT_MS without progress (the host
 * not reading, or gone), for the rest of the report too, so that whatever app_on_fault does next
 * still happens. It sends nothing if the fault interrupted pico-sdk's USB code or TinyUSB, whose
 * state may then be half updated. */
#ifndef BSP_FAULT_USB_TIMEOUT_MS
#define BSP_FAULT_USB_TIMEOUT_MS 100 /* -1: wait for the host for ever */
#endif

static volatile bool in_fault;      /* set by the fault handlers */
static bool fault_usb_ok;           /* in_fault: USB may be driven, and has not timed out */
static volatile uint32_t usb_calls; /* calls into pico-sdk's USB serial code under way, any context */

#ifdef __arm__
static bool irq_active(const uint32_t active[2], unsigned irq) { return (active[irq / 32] >> (irq % 32)) & 1u; }
#endif

/* Whether the fault came while pico-sdk's USB serial code or TinyUSB was running. */
static bool usb_interrupted(void) {
    if (usb_calls) return true;
#ifdef __arm__
    /* Active, running or preempted: the controller's interrupt, or a spare one, where pico-sdk's
     * stdio runs tud_task. */
    const uint32_t active[2] = {nvic_hw->iabr[0], nvic_hw->iabr[1]};
    if (irq_active(active, USBCTRL_IRQ)) return true;
    for (unsigned irq = FIRST_USER_IRQ; irq < FIRST_USER_IRQ + NUM_USER_IRQS; irq++)
        if (irq_active(active, irq)) return true;
    return false;
#else
    /* The interrupt being handled when the exception came (meicontext): the innermost one only,
     * enough while pico-sdk's interrupts share their default priority, none preempting another. */
    const uint exception = __get_current_exception();
    if (!exception) return false;
    const uint irq = exception - VTABLE_FIRST_IRQ;
    return irq == USBCTRL_IRQ || (irq >= FIRST_USER_IRQ && irq < FIRST_USER_IRQ + NUM_USER_IRQS);
#endif
}

static void fault_usb_poll(void) {
    if (usb_hw->ints) tud_int_handler(0); /* what the USB interrupt would have done */
    tud_task();                           /* and the work it queued */
}

static bool fault_usb_timed_out(uint32_t since_us) {
    return BSP_FAULT_USB_TIMEOUT_MS >= 0 && time_us_32() - since_us > (uint32_t)BSP_FAULT_USB_TIMEOUT_MS * 1000u;
}

static void fault_usb_out(const char *buf, uint32_t len) {
    uint32_t since = time_us_32();
    while (len && fault_usb_ok) {
        fault_usb_poll();
        const uint32_t n = tud_cdc_connected() ? tud_cdc_write(buf, len) : 0;
        tud_cdc_write_flush();
        if (n) {
            buf += n;
            len -= n;
            since = time_us_32();
        } else if (!tud_cdc_connected() || fault_usb_timed_out(since)) {
            fault_usb_ok = false;
        }
    }
}

/* Until TinyUSB's buffer is empty: its last packet is then in the controller, which sends it when
 * the host asks, whatever the core does. */
static void fault_usb_drain(void) {
    uint32_t since = time_us_32(), queued = UINT32_MAX;
    while (fault_usb_ok && tud_cdc_connected()) {
        fault_usb_poll();
        tud_cdc_write_flush();
        const uint32_t now = CFG_TUD_CDC_TX_BUFSIZE - tud_cdc_write_available();
        if (now == 0) return;
        if (now != queued) {
            queued = now;
            since = time_us_32();
        } else if (fault_usb_timed_out(since)) {
            fault_usb_ok = false;
        }
    }
}

static int fault_usb_in(char *buf, int len) {
    if (!fault_usb_ok || len <= 0) return PICO_ERROR_NO_DATA;
    fault_usb_poll();
    const uint32_t n = tud_cdc_read(buf, (uint32_t)len);
    return n ? (int)n : PICO_ERROR_NO_DATA;
}

/* ---- UART 0: the RP2350's own USB serial port; stdin and stdout too ---- */

/* Bytes move only from the USB interrupt: with interrupts masked, output would wait in TinyUSB's
 * buffer, or be dropped once it is full. So interrupts are let in for the duration of the call. */
static void usb_out(const char *buf, int len) {
    if (in_fault) {
        if (len > 0) fault_usb_out(buf, (uint32_t)len);
        return;
    }
    usb_calls++;
    const uint32_t saved = save_and_disable_interrupts();
    enable_interrupts();
    stdio_usb.out_chars(buf, len);
    restore_interrupts(saved);
    usb_calls--;
}

static int usb_in(char *buf, int len) {
    if (in_fault) return fault_usb_in(buf, len);
    usb_calls++;
    const uint32_t saved = save_and_disable_interrupts();
    enable_interrupts();
    const int n = stdio_usb.in_chars(buf, len);
    restore_interrupts(saved);
    usb_calls--;
    return n;
}

/* Until the host took everything queued, or went away: bsp_reset() would otherwise cut it off. */
static void usb_drain(void) {
    if (in_fault) {
        fault_usb_drain();
        return;
    }
    usb_calls++;
    const uint32_t saved = save_and_disable_interrupts();
    enable_interrupts();
    stdio_usb.out_flush();
    while (stdio_usb_connected() && tud_cdc_write_available() < CFG_TUD_CDC_TX_BUFSIZE) tight_loop_contents();
    restore_interrupts(saved);
    usb_calls--;
}

static void lean_out_flush(void) {
    if (in_fault) {
        if (fault_usb_ok) tud_cdc_write_flush();
        return;
    }
    usb_calls++;
    stdio_usb.out_flush();
    usb_calls--;
}

/* printf and getchar go through the same path as bsp_uart_tx/rx, bytes as they are: no "\r"
 * added before "\n", as on the other boards. */
static stdio_driver_t stdio_lean = {
    .out_chars = usb_out,
    .out_flush = lean_out_flush,
    .in_chars = usb_in,
#if PICO_STDIO_ENABLE_CRLF_SUPPORT
    .crlf_enabled = false,
#endif
};

void bsp_uart_tx(unsigned port, const void *buf, size_t len) {
    if (port != 0) return;
    const char *p = buf;
    while (len) {
        const int n = len > INT_MAX ? INT_MAX : (int)len;
        usb_out(p, n);
        p += n;
        len -= (size_t)n;
    }
}

size_t bsp_uart_rx(unsigned port, void *buf, size_t len) {
    if (port != 0 || len == 0) return 0;
    const int n = usb_in(buf, len > INT_MAX ? INT_MAX : (int)len);
    return n > 0 ? (size_t)n : 0;
}

/* ---- the LED and the BOOTSEL button ---- */

void bsp_led_set(unsigned id, bool on) {
    if (id == 0) gpio_put(PICO_DEFAULT_LED_PIN, on);
}

/* BOOTSEL drives the flash chip select low: read it by releasing that pin for a moment, so with
 * flash unreachable, which is why this runs from RAM with interrupts masked (pico-examples,
 * picoboard/button). */
static bool __no_inline_not_in_flash_func(bootsel_pressed)(void) {
    const unsigned cs = 1;
    const uint32_t saved = save_and_disable_interrupts();
    hw_write_masked(&io_qspi_hw->io[cs].ctrl, GPIO_OVERRIDE_LOW << IO_QSPI_GPIO_QSPI_SS_CTRL_OEOVER_LSB,
                    IO_QSPI_GPIO_QSPI_SS_CTRL_OEOVER_BITS);
    for (volatile int i = 0; i < 1000; ++i) {
    }
    const bool pressed = !(sio_hw->gpio_hi_in & SIO_GPIO_HI_IN_QSPI_CSN_BITS);
    hw_write_masked(&io_qspi_hw->io[cs].ctrl, GPIO_OVERRIDE_NORMAL << IO_QSPI_GPIO_QSPI_SS_CTRL_OEOVER_LSB,
                    IO_QSPI_GPIO_QSPI_SS_CTRL_OEOVER_BITS);
    restore_interrupts(saved);
    return pressed;
}

bool bsp_button_get(unsigned id) { return id == 0 && bootsel_pressed(); }

/* ---- time: the core's cycle counter, at clk_sys ---- */

#ifdef __arm__
static void cycle_counter_start(void) {
    m33_hw->demcr |= M33_DEMCR_TRCENA_BITS;
    m33_hw->dwt_cyccnt = 0;
    m33_hw->dwt_ctrl |= M33_DWT_CTRL_CYCCNTENA_BITS;
}

uint32_t bsp_cycle_count(void) { return m33_hw->dwt_cyccnt; }
#else
static void cycle_counter_start(void) {
    __asm volatile("csrw mcountinhibit, zero");  /* Hazard3 boots with its counters stopped */
}

uint32_t bsp_cycle_count(void) {
    uint32_t cycles;
    __asm volatile("csrr %0, mcycle" : "=r"(cycles));
    return cycles;
}
#endif

uint32_t bsp_cpu_freq_hz(void) { return clock_get_hz(clk_sys); }

/* On the 64-bit microsecond timer: works with interrupts masked, and is bounded. */
void bsp_delay_ms(uint32_t ms) { busy_wait_ms(ms); }

void bsp_reset(void) {
    usb_drain();
    watchdog_reboot(0, 0, 0);
    for (;;) tight_loop_contents();
}

/* The XIP cache in front of the flash; the cores have no cache of their own. */
void bsp_clear_caches(void) {
    xip_cache_invalidate_all();
    __dmb();
    __dsb();
    __isb();
}

/* ---- cycle timer: the SIO's RISC-V platform timer, at the processor clock, on both cores ----
 * The platform timer belongs to the SIO, not to the RISC-V cores: the Cortex-M33 reaches it the same
 * way, its compare interrupt being SIO_IRQ_MTIMECMP there. mtime counts every clk_sys cycle
 * (FULLSPEED), the CPU clock. A start stops it, clears it and sets mtimecmp to `cycles`; the
 * interrupt follows the restart by `cycles` cycles plus a fixed latency. mtime and mtimecmp have 64
 * bits, so any 32-bit `cycles` is a one-shot delay (28.6 s at 150 MHz); 0 only counts.
 * bsp_cycle_timer_read() is mtime, since the start. mtime is shared with core 1, which never uses it
 * (a helper calls only bsp_cycle_count, its own core's counter); nothing of pico-sdk's uses it.
 * The handler is a plain function on both cores:
 *  - Cortex-M33: it is the interrupt's own handler, in pico-sdk's RAM vector table, at priority 0;
 *    LR holds EXC_RETURN and the interrupted context is stacked. While the timer runs, BASEPRI holds
 *    every other interrupt off (USB, pico-sdk's alarms, the tick): pico-sdk gives them lower
 *    priorities (0x80 by default), and BASEPRI never masks priority 0.
 *  - Hazard3: the machine timer's slot of pico-sdk's vector table enters isr_riscv_machine_timer
 *    below, which saves the registers a call may change and calls it; the interrupted pc is mepc,
 *    which the handler may read and rewrite (the return goes there). While the timer runs, mie keeps
 *    only MTIE: every other interrupt is held off.
 * These functions run from RAM, so that no flash access ever delays them. */
static bool held;

#ifdef __arm__
#define TIMER_IRQ_BIT (1u << SIO_IRQ_MTIMECMP)  /* in the first NVIC word */
#define HOLD_BASEPRI 0x10u /* masks priorities 0x10 to 0xf0 (4 priority bits): all but the timer's */
static uint32_t saved_basepri;

static void __not_in_flash_func(hold_interrupts)(void) {
    if (held) return;
    __asm volatile("mrs %0, basepri" : "=r"(saved_basepri));
    __asm volatile("msr basepri_max, %0" : : "r"(HOLD_BASEPRI) : "memory"); /* only ever raises it */
    held = true;
}

static void __not_in_flash_func(release_interrupts)(void) {
    if (!held) return;
    __asm volatile("msr basepri, %0" : : "r"(saved_basepri) : "memory");
    held = false;
}

static void timer_irq_init(bsp_cycle_timer_handler_t handler) {
    const irq_handler_t current = irq_get_exclusive_handler(SIO_IRQ_MTIMECMP);
    if (current != NULL && current != handler) irq_remove_handler(SIO_IRQ_MTIMECMP, current);
    irq_set_exclusive_handler(SIO_IRQ_MTIMECMP, handler);
    irq_set_priority(SIO_IRQ_MTIMECMP, 0);
}

static void __not_in_flash_func(timer_irq_on)(void) { m33_hw->nvic_iser[0] = TIMER_IRQ_BIT; }

/* Once mtimecmp no longer asserts it: the pending bit, which the level may have set again. */
static void __not_in_flash_func(timer_irq_off)(void) {
    m33_hw->nvic_icer[0] = TIMER_IRQ_BIT;
    m33_hw->nvic_icpr[0] = TIMER_IRQ_BIT;
}
#else
static bsp_cycle_timer_handler_t timer_handler;
static uint32_t saved_mie;

/* pico-sdk's weak symbol. In RAM, as the vector table is: its `j` cannot reach flash. */
__attribute__((interrupt)) void __not_in_flash_func(isr_riscv_machine_timer)(void) { timer_handler(); }

static void __not_in_flash_func(hold_interrupts)(void) {
    if (held) return;
    saved_mie = riscv_read_clear_csr(mie, RVCSR_MIE_MEIE_BITS | RVCSR_MIE_MSIE_BITS | RVCSR_MIE_MTIE_BITS);
    held = true;
}

static void __not_in_flash_func(release_interrupts)(void) {
    if (!held) return;
    riscv_write_csr(mie, saved_mie);
    held = false;
}

static void timer_irq_init(bsp_cycle_timer_handler_t handler) { timer_handler = handler; }

static void __not_in_flash_func(timer_irq_on)(void) { riscv_set_csr(mie, RVCSR_MIE_MTIE_BITS); }

static void __not_in_flash_func(timer_irq_off)(void) { riscv_clear_csr(mie, RVCSR_MIE_MTIE_BITS); }
#endif

/* No interrupt pending or to come; mtime goes on counting for read(). */
static void __not_in_flash_func(timer_disarm)(void) {
    sio_hw->mtimecmph = UINT32_MAX;
    timer_irq_off();
}

void bsp_cycle_timer_init(bsp_cycle_timer_handler_t handler) {
    bsp_cycle_timer_stop();
    timer_irq_init(handler);
    sio_hw->mtime_ctrl |= SIO_MTIME_CTRL_FULLSPEED_BITS | SIO_MTIME_CTRL_EN_BITS;
}

void __not_in_flash_func(bsp_cycle_timer_start)(uint32_t cycles) {
    hold_interrupts();
    timer_disarm(); /* when started again before the interrupt */
    const uint32_t ctrl = sio_hw->mtime_ctrl & ~SIO_MTIME_CTRL_EN_BITS;
    sio_hw->mtime_ctrl = ctrl; /* stopped, so that it starts from 0 at the last write below */
    sio_hw->mtime = 0;
    sio_hw->mtimeh = 0;
    sio_hw->mtimecmp = cycles;
    sio_hw->mtimecmph = cycles ? 0u : UINT32_MAX; /* 0: count only, mtime never gets there */
    if (cycles) timer_irq_on();
    sio_hw->mtime_ctrl = ctrl | SIO_MTIME_CTRL_EN_BITS;
}

void __not_in_flash_func(bsp_cycle_timer_stop)(void) {
    timer_disarm();
    release_interrupts();
}

uint32_t __not_in_flash_func(bsp_cycle_timer_read)(void) { return sio_hw->mtime; }

void __not_in_flash_func(bsp_cycle_timer_ack)(void) { bsp_cycle_timer_stop(); }

/* The heap is newlib's, grown by pico-sdk's own _sbrk; its use is counted by src/bsp_heap.c (contract
 * 1.4), pico-sdk's malloc wrappers being left out (SKIP_PICO_MALLOC, CMakeLists.txt). */

/* ---- faults: tell the application, then park the core ----
 * What app_on_fault sends on UART 0 goes out over USB, driven by hand (above), and is drained. The
 * core then parks, still serving USB, so that picotool can reboot the board through pico-sdk's reset
 * interface and load the next firmware. Not if the fault interrupted the USB code: the board is then
 * unreachable over USB until a power cycle (the hub's, through lean-hwbridge). A fault inside the
 * fault path parks the core at once, without USB. Core 0 only: a fault on core 1, the helper, parks
 * it and has core 0 report it (helper_fault, below). */
static void __attribute__((noreturn)) on_fault(uint32_t reason, uintptr_t pc) {
    bool serve_usb = false;
    if (!in_fault) {
        serve_usb = fault_usb_ok = !usb_interrupted();
        in_fault = true;
        app_on_fault(reason, pc);
        fault_usb_drain();
    }
    for (;;) {
        if (serve_usb) fault_usb_poll();
    }
}

static void __attribute__((noreturn)) helper_fault(uintptr_t pc);

#ifdef __arm__
/* A handler in C cannot find the frame the core stacked, so each fault enters here first. The frame
 * is on the main or the process stack, as bit 2 of EXC_RETURN (lr) says, and its word 6 is the
 * address of the faulting instruction (of a later one for an imprecise bus fault). MemManage,
 * BusFault and UsageFault escalate to HardFault unless an application enables them (SHCSR). */
void __attribute__((used, noreturn)) bsp_fault_stacked(const uint32_t *frame) { on_fault(APP_FAULT_HARD, frame[6]); }

/* On core 1 the stack may be what failed: its limit (MSPLIM, set by helper_entry) stopped a push, the
 * frame was not stacked and the stack pointer sits at the limit. So the helper's fault path drops the
 * limit and moves to a stack of the BSP's before any C runs. */
uint64_t bsp_helper_fault_stack[32]; /* 256 bytes */

void __attribute__((used, noreturn)) __not_in_flash_func(bsp_helper_fault_stacked)(const uint32_t *frame) {
    const bool overflow = m33_hw->cfsr & M33_CFSR_UFSR_STKOF_BITS; /* no frame: pc unknown */
    helper_fault(overflow ? 0u : frame[6]);
}

/* r0 is the frame. SIO's CPUID (0xd0000000) says which core faulted. */
void __attribute__((naked, used)) bsp_fault_dispatch(void) {
    __asm volatile("movw r1, #0x0000\n\tmovt r1, #0xd000\n\tldr r1, [r1]\n\tcbnz r1, 1f\n\t"
                   "b bsp_fault_stacked\n"
                   "1:\n\tmovs r1, #0\n\tmsr msplim, r1\n\t"
                   "movw r1, #:lower16:bsp_helper_fault_stack+256\n\t"
                   "movt r1, #:upper16:bsp_helper_fault_stack+256\n\tmov sp, r1\n\t"
                   "b bsp_helper_fault_stacked\n");
}

#define BSP_FAULT_ENTRY(handler)                                                              \
    void __attribute__((naked)) handler(void) {                                               \
        __asm volatile("tst lr, #4\n\tite eq\n\tmrseq r0, msp\n\tmrsne r0, psp\n\tb bsp_fault_dispatch\n"); \
    }
BSP_FAULT_ENTRY(isr_hardfault)
BSP_FAULT_ENTRY(isr_memmanage)
BSP_FAULT_ENTRY(isr_busfault)
BSP_FAULT_ENTRY(isr_usagefault)
#else
/* Every synchronous exception lands here, straight from the vector table, on either core: this
 * never returns, so it needs no trap frame of its own. In RAM, as the vector table is: its `j` cannot
 * reach flash. */
void __not_in_flash_func(isr_riscv_machine_exception)(void) {
    uintptr_t pc;
    __asm volatile("csrr %0, mepc" : "=r"(pc));
    if (get_core_num()) helper_fault(pc);
    on_fault(APP_FAULT_HARD, pc);
}
#endif

/* ---- helper cores (contract 1.6): core 1 is helper 1 ----
 * Until the first bsp_helper_start, core 1 stays where the boot ROM leaves it, asleep in its wait for
 * a launch. A start resets core 1 into that wait again (multicore_reset_core1) and launches it on the
 * application's stack (multicore_launch_core1_with_stack), so each start begins from the same state:
 * pico-sdk's per-core set-up then runs on core 1 (the FPU and the double coprocessor on, exclusive
 * accesses through the global monitor, so that atomics work across the cores), and helper_entry
 * below. When app_helper_main returns, core 1 parks in a WFE loop in RAM, interrupts off: it executes
 * nothing between events, and nothing from flash when one wakes it, so a parked helper costs core 0
 * nothing. A start takes the launch handshake with the boot ROM, a few microseconds.
 * A fault on core 1 parks it and rings doorbell 7 to core 0. On the Cortex-M33 that doorbell's
 * interrupt is routed to core 0's NMI (EPPB NMI_MASK0), which no masking holds off, so the report
 * comes at once, even while core 0 spins with interrupts masked. On the Hazard3, which has no such
 * routing, it is an interrupt of the highest priority, taken when core 0 lets interrupts in, and core
 * 0 also looks at its next bsp_helper_start, bsp_helper_busy or tick. */
#define HELPER_BELL (1u << 7)
#define HELPER_STACK_MIN 512u /* pico-sdk's per-core set-up runs on it before helper_entry */

static volatile bool helper_running; /* from bsp_helper_start until app_helper_main returns */
static volatile bool helper_faulted;
static volatile uintptr_t helper_fault_pc;
static void *volatile helper_stack;
static void *volatile helper_ctx;
static bool helper_ready; /* core 0's side set up, at the first start */

/* Core 1: never returns. */
static void __attribute__((noreturn)) __not_in_flash_func(helper_fault)(uintptr_t pc) {
    helper_fault_pc = pc;
    __atomic_store_n(&helper_faulted, true, __ATOMIC_SEQ_CST);
    sio_hw->doorbell_out_set = HELPER_BELL;
    for (;;) __wfe();
}

/* Core 0: report a helper's fault, unless core 0 is reporting its own. */
static void helper_fault_report(void) {
    if (in_fault || !__atomic_load_n(&helper_faulted, __ATOMIC_ACQUIRE)) return;
    (void)save_and_disable_interrupts();
    on_fault(APP_FAULT_HELPER, helper_fault_pc);
}

static void helper_fault_check(void) {
    if (get_core_num() == 0) helper_fault_report();
}

#ifdef __arm__
void isr_nmi(void) {
    if (!(sio_hw->doorbell_in_set & HELPER_BELL)) return;
    sio_hw->doorbell_in_clr = HELPER_BELL;
    helper_fault_report();
}
#else
static void helper_bell_irq(void) {
    sio_hw->doorbell_in_clr = HELPER_BELL;
    helper_fault_report();
}
#endif

static void helper_setup(void) {
    if (helper_ready) return;
    sio_hw->doorbell_in_clr = HELPER_BELL;
#ifdef __arm__
    eppb_hw->nmi_mask[0] |= 1u << SIO_IRQ_BELL;
#else
    irq_set_exclusive_handler(SIO_IRQ_BELL, helper_bell_irq);
    irq_set_priority(SIO_IRQ_BELL, PICO_HIGHEST_IRQ_PRIORITY);
    irq_set_enabled(SIO_IRQ_BELL, true);
#endif
    helper_ready = true;
}

/* Core 1, from pico-sdk's core1_wrapper once its per-core set-up ran. */
static void __attribute__((noreturn)) __not_in_flash_func(helper_entry)(void) {
    (void)save_and_disable_interrupts();
#ifdef __arm__
    __asm volatile("msr msplim, %0" : : "r"(helper_stack) : "memory"); /* an overflow faults */
#endif
    cycle_counter_start(); /* the core's own counter, for bsp_cycle_count */
    app_helper_main(1, helper_ctx);
    __atomic_store_n(&helper_running, false, __ATOMIC_SEQ_CST);
    for (;;) __wfe();
}

bool bsp_helper_start(unsigned helper, void *stack, size_t stack_bytes, void *ctx) {
    helper_fault_check();
    if (helper != 1 || stack == NULL || (((uintptr_t)stack | stack_bytes) & 15u) || stack_bytes < HELPER_STACK_MIN)
        return false;
    if (__atomic_load_n(&helper_running, __ATOMIC_ACQUIRE)) return false;
    helper_setup();
    helper_stack = stack;
    helper_ctx = ctx;
    __atomic_store_n(&helper_running, true, __ATOMIC_SEQ_CST);
    multicore_reset_core1();
    multicore_launch_core1_with_stack(helper_entry, stack, stack_bytes);
    return true;
}

bool bsp_helper_busy(unsigned helper) {
    helper_fault_check();
    return helper == 1 && __atomic_load_n(&helper_running, __ATOMIC_ACQUIRE);
}

unsigned __not_in_flash_func(bsp_core_index)(void) { return get_core_num(); }

/* ---- the firmware's entry point ---- */

static bool tick(repeating_timer_t *timer) {
    (void)timer;
    helper_fault_check();
    app_tick(to_ms_since_boot(get_absolute_time()));
    return true;
}

int main(void) {
    stdio_init_all();  /* USB: the serial port, and the reset interface picotool uses */
    stdio_set_driver_enabled(&stdio_lean, true);
    stdio_filter_driver(&stdio_lean);
    gpio_init(PICO_DEFAULT_LED_PIN);
    gpio_set_dir(PICO_DEFAULT_LED_PIN, GPIO_OUT);
    cycle_counter_start();
    bsp_heap_usage_reset();
    /* No timeout on purpose: the application's whole output goes to whoever opens the port. */
    while (!stdio_usb_connected()) tight_loop_contents();

    const uint32_t saved = save_and_disable_interrupts();
    app_init();
    restore_interrupts(saved);
    static repeating_timer_t tick_timer;
    if (app_tick != lean_bsp_default_app_tick) add_repeating_timer_ms(-1, tick, NULL, &tick_timer);

    app_on_exit(app_main());

    /* Park, with USB still serviced whatever the application left masked: picotool can then
     * reboot the board into BOOTSEL and load the next firmware. */
    usb_drain();
    enable_interrupts();
    for (;;) tight_loop_contents();
}
