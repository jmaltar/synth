# ESP32-S3 (ESP32-S3-DevKitC, N16R8)

Project: `esp32-s3-synth`. Below, `B` is the `bench` directory of the engine and `OUT` the output directory of `bench_build.py`.

## Connections

| Signal | Board | Other side |
|--------|-------|------------|
| DAC (PCM5102A) | GPIO4 (bit clock), GPIO5 (word clock), GPIO6 (data), 5V, GND | as in the README of the project |
| Bench UART and flashing, 115200 baud 8N1 | USB socket of the USB-to-UART bridge (UART0) | the computer |
| USB MIDI | the second USB socket (USB OTG) | the computer |

- Both USB sockets go to the computer. There is no debug probe: the board is flashed through the bridge.
- The audio task has priority 10 on core 1 with a stack of 32,768 bytes; the USB task has priority 5 on core 0. The bench prints from a task of priority 1 on core 0.
- The USB stack runs as in the normal firmware. MIDI packets are read and discarded.

## Flash and record

```
(cd $OUT/esp32-s3/<id> && python -m esptool --chip esp32s3 -p <serial port> -b 460800 --before default_reset --after hard_reset write_flash @flash_args)
python3 $B/host/bench_record.py <serial port> logs/esp32-s3/<id>.log --reset-esp32
```

- Run the flash command in a shell with the ESP-IDF environment. It is the command that `idf.py flash` runs, for the image of this build, and it is in the column `flash_command` of the manifest.
- The order is the reverse of the STM32 boards: the recorder must not have the port open while flashing. Flash first; the firmware starts and runs unrecorded. Then start the recorder with `--reset-esp32`, which resets the board through the RTS line of the bridge and records the run from its start.
- Do not use `idf.py monitor` for a run that is recorded: the recorder must be the only program on the port.
- `bench_build.py` sets up ESP-IDF itself (`--idf-path`, `--python-shim`) and uses one ESP-IDF build tree for all builds, in which only the `main` component is compiled per build. It writes its own `sdkconfig` from `sdkconfig.defaults` of the project; an `sdkconfig` in the project folder is not used.

## What a healthy run looks like

The boot messages of ESP-IDF come first; they are recorded and ignored by the parser. Then the seven header lines. For `CORE-fm-li-16`, as recorded (`...` stands for values that depend on the build):

```
SB1 H1 fw=synth-bench fmt=2 id=CORE-fm-li-16 board=esp32-s3 cpu=xtensa-lx7 f_cpu=240000000 counter=CCOUNT rtos=freertos *24
SB1 H2 engine=v2 engine_git=... engine_sha=e7cec1cfe1c3 wrapper_git=... bench_sha=... *hh
SB1 H3 cc=14.2.0 cplusplus=202002 strict=1 optimize=1 optimize_size=0 fast_math_macro=0 opt="-O2 -std=c++20" engine_std=c++20 lto=0 fastmath=off *4C
SB1 H4 flags="..." *hh
SB1 H5 voice=FM env=LI kinds=1 bl=16 slots=16 sample_t=float fx=none delay_len=0 quiet=1 zero_ad=0 fs_nominal=48000 budget=80000 late_limit=1800000 lag_unit=dma_buffers lag_limit=6 headroom_ppm=62500 sizeof_synth=3984 sizeof_fx=0 sizeof_bench=18528 *27
SB1 H6 idf=v5.4.1 tick_hz=1000 audio_core=1 audio_prio=10 audio_stack=32768 i2s_desc_num=6 i2s_frame_num=240 i2s_isr_core=0 idf_opt=perf idf_assert=1 usb=1 uart=UART0@115200 heap_free=285252 *66
SB1 H7 scenarios=sweep,burst reps=3 tc_reps=50 long_n=8 long_s=1800 audio_tones=2 audio_from=2 audio_s=10 settle_ms=250 irqmask=0 old_window=0 trace_len=256 queue=36 hist_bins=32 pilot=64 timer_ovh=1 stats_ovh=1 *42
```

- `f_cpu=240000000` and `budget=80000` cycles for a block of 16 samples (160,000 for 32, 320,000 for 64).
- `late_limit=1800000`: one and a half DMA buffers of 240 frames (7.5 ms), not one and a half blocks. `lag_unit=dma_buffers`, `lag_limit=6`.
- `idf_opt=perf` (`-O2`); `idf_opt=debug` (`-Og`) only in `V1S`, which is built as the submitted firmware was.
- `i2s_desc_num=6 i2s_frame_num=240` (3 and 64 in `OPT-i2s-3x64-fm-li-16`).
- In the `E` lines `stack_free_min` is the smallest free stack of the audio task, of 32,768 bytes: 30,872 in `CORE-fm-li-16` and 13,616 in `V1U-fm-16`, since the synthesizer is constructed in that task and the submitted engine prepares its envelope table with a large stack frame.
- In a window `per_sum / (nb - 1)` is close to 80,000 cycles on average, but single periods are not: the task renders 15 blocks one after the other and then waits for the DMA to finish the next buffer, which happens every 5 ms. One period in fifteen is therefore long, and `per_max` is about 1,100,000 cycles in every window. This is how the I2S driver works and not a fault.

## How an overload shows

It differs from the STM32 boards, because no interrupt asks for a block. The I2S driver of ESP-IDF owns a ring of 6 DMA buffers of 240 frames (30 ms). The audio task renders a block of 16 frames and calls `i2s_channel_write`, which copies it into the buffer being filled and blocks only when that buffer is full and the DMA has not yet finished another one. So:

- A single block has no deadline. A block that takes 3 ms is absorbed by the ring.
- The deadline is that of the ring: the DMA must not come round to a buffer that the task has not refilled. Then it sends that buffer again as it is, 240 frames of 30 ms before, and goes on.

| Field | Meaning on this board | Healthy |
|-------|-----------------------|---------|
| `over` | blocks whose engine call took longer than `budget` (one block period) | 0 |
| `late` | blocks that started more than 7.5 ms after the previous one | 0 |
| `lag` | largest value of: DMA buffers finished, minus buffers the driver dropped, minus buffers the task has filled, read after the engine call | 0 or 1 |
| `miss` | DMA buffers that were finished while that number was already 6: the DMA sent a buffer that had not been refilled | 0 |
| `xrun` | buffers the driver dropped from its queue of finished buffers; it follows a `miss` | 0 |
| `ovh` | largest number of cycles `Bench::block()` spent outside the timed call | far below `budget` |
| `slip` (parser) | block periods the window took minus its number of blocks; it counts only beyond the 90 blocks of the ring | 0 |

- What can be detected is every buffer of 240 frames that was sent without being refilled, with a resolution of one buffer (5 ms). What cannot: which samples of it were stale, and a preemption of the audio task as such (`pre` and `pre_cyc` are always 0 on this board; a long block shows only in `max` and `over`).
- **Printing disturbs the audio task.** While the task that prints is busy on core 0, a block on core 1 takes about a quarter longer, and its window counts blocks as `over` although `miss` and `xrun` stay 0. The numbers of this board therefore hold for a core 0 that is otherwise idle. A sweep up to the limit is built with `BENCH_EXTRA_DEFS=BENCH_PRINT_BELOW=<n>`: nothing is printed while n or more voices sound, and the finished windows wait in the queue (which may need `BENCH_QUEUE` raised). In the builds of the matrix, which print at once, the windows in which a note is added are not evaluated for this board by `boards.py`.
- Above the limit the audio task never blocks, the idle task of core 1 does not run, and ESP-IDF prints a task watchdog warning every few seconds. The warning is not a bench line and is ignored by the parser.
