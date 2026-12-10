#ifndef SYNTH_BENCH_CORTEX_M_H
#define SYNTH_BENCH_CORTEX_M_H

// The parts of the bench port (see synth_bench.h) that are the same on the
// two STM32 boards: the cycle counter, the stack high-water mark, the
// counters of the interrupt that can preempt the audio callback, the position
// of the DMA that sends the audio buffer, and the flush-to-zero mode of the
// FPU.
//
// Include main.h of the board (CMSIS and HAL) and synth_bench.h before this
// header. It defines objects, so it is included by one source file only.

#include <cstddef>
#include <cstdint>

extern "C" {

extern uint8_t _end;            // linker script: end of .bss, where the heap starts
extern uint8_t _estack;         // linker script: end of the RAM, where the stack starts

// Entries of the USB interrupt handler and the cycles spent in it. They are
// counted in stm32*_it.c.
volatile uint32_t bench_preempt_count{0};
volatile uint32_t bench_preempt_cycles{0};

}

namespace bench_cortex_m {

constexpr uint32_t stack_pattern{0xA5A5A5A5u};
constexpr uint32_t ram_start{0x20000000u};

// Fills the RAM between the end of .bss and the stack pointer with a
// pattern. It is entered in .preinit_array (below), so it runs before the
// constructors of the global objects, and the stack they use is measured as
// well. The synthesizer is such an object, and preparing the table of
// ADSR_LI in its constructor is the largest use of the stack in the firmware.
inline void paint_stack() {
    // Read through a volatile object, so that the compiler does not reason
    // about the size of _end, which is only a label.
    uint32_t* volatile first{reinterpret_cast<uint32_t*>(&_end)};
    uint32_t* word{first};
    const uint32_t* const limit{reinterpret_cast<const uint32_t*>(__get_MSP() - 64u)};
    while (word < limit)
        *word++ = stack_pattern;
}

// Bytes of stack used at most since paint_stack(). The heap starts at _end
// and grows towards the stack; the bench firmware does not use it. If it
// were used, the value returned here would be far too large.
inline uint32_t stack_high_water() {
    const uint32_t* volatile first{reinterpret_cast<const uint32_t*>(&_end)};
    const uint32_t* word{first};
    const uint32_t* const top{reinterpret_cast<const uint32_t*>(&_estack)};
    while (word < top && *word == stack_pattern)
        ++word;
    return static_cast<uint32_t>(reinterpret_cast<const uint8_t*>(top) - reinterpret_cast<const uint8_t*>(word));
}

// Starts the cycle counter of the debug unit (DWT).
inline void start_counter() {
    CoreDebug->DEMCR = CoreDebug->DEMCR | CoreDebug_DEMCR_TRCENA_Msk;
#if defined(__CORTEX_M) && __CORTEX_M == 7
    DWT->LAR = 0xC5ACCE55u;     // the Cortex-M7 locks the DWT registers
#endif
    DWT->CYCCNT = 0;
    DWT->CTRL = DWT->CTRL | DWT_CTRL_CYCCNTENA_Msk;
}

// Makes the FPU replace denormal numbers by zero, in the main program and in
// every interrupt handler (a handler starts with the default in FPDSCR).
inline void flush_to_zero() {
    FPU->FPDSCR = FPU->FPDSCR | FPU_FPDSCR_FZ_Msk;
    __set_FPSCR(__get_FPSCR() | (1u << 24));
}

struct Common {
    static constexpr const char* counter{"DWT_CYCCNT"};
    static constexpr const char* rtos{"none"};

    // ---- did the output keep up? ----
    //
    // The I2S peripheral is fed by a DMA stream in circular mode from a
    // buffer of two blocks. When the DMA has read the first block it raises
    // the half-transfer interrupt, and the callback renders that block again
    // while the DMA reads the second one; the transfer-complete interrupt
    // does the same for the second block. A block has to be rendered before
    // the DMA comes back to it, i.e., within one block period after its
    // interrupt was raised.
    //
    // lag(out) reads the position of the DMA when the block `out` has been
    // rendered: the stereo frames the DMA has read since the interrupt that
    // asked for this block. It is the delay of the interrupt plus the time
    // the callback took, measured by the audio clock itself. From BENCH_BL
    // frames on, the DMA is reading the block that was just rendered, so it
    // has read, and the DAC plays, a part of the previous content of the
    // block: 2 * BENCH_BL samples old. Such blocks are counted in misses().
    //
    // The position is known modulo the buffer: a callback that takes longer
    // than two block periods is not seen here. It is seen in over= and
    // late=, which are measured with the cycle counter.
    static constexpr const char* lag_unit{"frames"};
    static constexpr uint32_t words_per_block{2 * BENCH_BL};     // 16-bit words: left and right

    // Set by main() before the transfer is started.
    static inline DMA_HandleTypeDef* dma{nullptr};
    static inline const int16_t* buffer{nullptr};
    static inline uint32_t missed{0};

    static void attach(DMA_HandleTypeDef* stream, const int16_t* audio_buffer) {
        dma = stream;
        buffer = audio_buffer;
    }

    static uint32_t late_limit(uint32_t budget) { return budget + budget / 2; }
    static uint32_t lag_limit() { return BENCH_BL; }
    static uint32_t misses() { return missed; }

    static uint32_t lag(const int16_t* out) {
        // Words still to be read before the DMA wraps to the start of the buffer.
        const uint32_t remaining{__HAL_DMA_GET_COUNTER(dma)};
        const uint32_t position{(2 * words_per_block - remaining) % (2 * words_per_block)};
        // The interrupt for the first block is raised when the DMA enters
        // the second one, and the other way round.
        const uint32_t raised_at{out == buffer ? words_per_block : 0u};
        const uint32_t frames{((position + 2 * words_per_block - raised_at) % (2 * words_per_block)) / 2};
        missed += frames >= lag_limit() ? 1u : 0u;
        return frames;
    }

    // Stack used before main(), set at the start of main().
    static inline uint32_t stack_boot{0};

    static uint32_t cycles() { return DWT->CYCCNT; }
    static uint32_t cpu_hz() { return SystemCoreClock; }
    static void irq_mask() { __disable_irq(); }
    static void irq_unmask() { __enable_irq(); }
    static uint32_t preempt_count() { return bench_preempt_count; }
    static uint32_t preempt_cycles() { return bench_preempt_cycles; }
    static uint32_t xruns() { return 0; }

    static void describe_memory(bench::Line& line) {
        line.add("fz", (FPU->FPDSCR & FPU_FPDSCR_FZ_Msk) != 0 ? 1 : 0)
            .add("ram", static_cast<uint32_t>(reinterpret_cast<uintptr_t>(&_estack) - ram_start))
            .add("static", static_cast<uint32_t>(reinterpret_cast<uintptr_t>(&_end) - ram_start))
            .add("stack_boot", stack_boot);
    }

    static void status(bench::Line& line) { line.add("stack_run", stack_high_water()); }
};

}   // namespace bench_cortex_m

__attribute__((section(".preinit_array"), used))
static void (*const bench_preinit_entry)(){bench_cortex_m::paint_stack};

#endif
