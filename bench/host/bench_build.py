#!/usr/bin/env python3
"""Builds the firmware of every bench build and writes a manifest.

For every build of the matrix (see matrix() below) and every board it applies
to, this script

  1. configures and builds the firmware of the board with the bench options
     of the build, into a directory of its own, <out>/<board>/<id>/,
  2. reads the sizes of the linked program,
  3. compiles a size probe for the board (sizeof of the synthesizer, of the
     effects and of the bench object in the ABI of the board),
  4. compiles the bench for this computer from the same header and the same
     generated options (bench_host.cpp) and runs it with a fake cycle
     counter, which gives the duration of the run on the board and a
     synthetic log, <out>/<board>/<id>/host.log,
  5. compares the compiler flags that the firmware will print (H3 and H4)
     with the command lines the build system recorded for main.cpp and for
     the engine in compile_commands.json,

and then writes <out>/manifest.csv and <out>/manifest.json.

Nothing is flashed. The firmware projects are only read; they must contain
the bench patches. The engine repository is only read (git archive and git
describe, with optional locks off).

Example:
  bench_build.py --projects ~/work/synth-software --engine ~/work/synth-software/synth \\
                 --bench-dir ../shared --out ~/bench-builds
  bench_build.py ... --boards stm32f411 --only 'CORE|V1U'
  bench_build.py ... --list
  bench_build.py ... --boards stm32h723 --only '^AUDIO-fm-li-16$' \
                 --define BENCH_SLOTS=40 --define BENCH_AUDIO_FROM=36 --suffix=-s40

Python 3 standard library only.
"""

import argparse
import concurrent.futures
import csv
import hashlib
import json
import os
import re
import shlex
import shutil
import subprocess
import sys
import time
from pathlib import Path

BOARDS = ("stm32f411", "stm32h723", "esp32-s3")
PROJECT = {"stm32f411": "stm32f411-synth", "stm32h723": "stm32h723-synth", "esp32-s3": "esp32-s3-synth"}
CPU_FLAGS = {
    "stm32f411": ["-mcpu=cortex-m4", "-mfpu=fpv4-sp-d16", "-mfloat-abi=hard"],
    "stm32h723": ["-mcpu=cortex-m7", "-mfpu=fpv5-d16", "-mfloat-abi=hard"],
    "esp32-s3": ["-mlongcalls"],
}
RAM_BYTES = {"stm32f411": 128 * 1024, "stm32h723": 128 * 1024}     # the region that holds the stack
STACK_MARGIN = 1024     # bytes of stack assumed for everything but the preparation of the envelope table
FLASH_COMMAND = {
    "stm32f411": "openocd -f interface/stlink.cfg -f target/stm32f4x.cfg -c 'program {elf} verify reset exit'",
    "stm32h723": "openocd -f interface/stlink.cfg -f target/stm32h7x.cfg -c 'program {elf} verify reset exit'",
    "esp32-s3": "cd {dir} && python -m esptool --chip esp32s3 -p /dev/ttyUSB0 -b 460800 --before default_reset "
                "--after hard_reset write_flash @flash_args",
}

# Every option is passed to every build, also when it has its default value,
# so that a build directory that is used again cannot keep an old value.
DEFAULTS = {
    "BENCH_ENGINE": "2",
    "BENCH_VOICE": "FM",
    "BENCH_ENV": "LI",
    "BENCH_BL": "16",
    "BENCH_SLOTS": "16",
    "BENCH_FX": "NONE",
    "BENCH_DELAY_LEN": "12000",
    "BENCH_SCENARIOS": "default",
    "BENCH_REPS": "3",
    "BENCH_TC_REPS": "50",
    "BENCH_LONG_N": "",
    "BENCH_LONG_S": "1800",
    "BENCH_AUDIO_TONES": "2",
    "BENCH_AUDIO_FROM": "",
    "BENCH_AUDIO_S": "10",
    "BENCH_IRQMASK": "0",
    "BENCH_ZERO_AD": "0",
    "BENCH_OLD_WINDOW": "0",
    "BENCH_TRACE_LEN": "256",
    "BENCH_QUEUE": "default",
    "BENCH_EXTRA_DEFS": "",
    "BENCH_ENGINE_DEFS": "",
    # Compiler flags; used by the two STM32 projects only.
    "BENCH_OPT": "",
    "BENCH_LTO": "OFF",
    "BENCH_FASTMATH": "OFF",
    "BENCH_MIRROR_IDF_FLAGS": "OFF",
}


def matrix(envelopes):
    """The builds. Each is a dict:

    id       measurement id, printed by the firmware
    group    selects builds on the command line (--groups). required and
             plan: the main matrix, in the two parts in which it is run;
             fit: for the memory of the STM32F411 with effects; optional:
             sensitivity and control builds; audio: the builds for the
             recording of the line output
    boards   boards it is built for
    engine   v2, v1 (git tag v1-submitted) or v2-noquiet (v2 with
             effect_quiet() made the identity)
    options  bench options that differ from DEFAULTS
    board_options   per board: further CMake variables
    sdkconfig       ESP32-S3 only: file given after sdkconfig.defaults
    """
    builds = []

    def add(id, group, boards=BOARDS, engine="v2", board_options=None, sdkconfig=None, **options):
        builds.append({"id": id, "group": group, "boards": tuple(boards),
                       "engine": engine, "options": options, "board_options": board_options or {},
                       "sdkconfig": sdkconfig})

    # ---- the submitted engine ----
    # V1S: the flags of the submitted firmware of each board. Block 64 on the
    # ESP32-S3, 16 on the other two.
    add("V1S", "plan", engine="v1", BENCH_ENGINE="1", BENCH_OLD_WINDOW="1",
        board_options={
            "stm32f411": {"BENCH_OPT": "-O3", "BENCH_LTO": "ON", "BENCH_FASTMATH": "ENGINE",
                          "BENCH_EXTRA_DEFS": "BENCH_USB_IRQ_PRIO=0"},
            "stm32h723": {"BENCH_OPT": "-Os", "BENCH_FASTMATH": "ENGINE", "ENABLE_CPU_CACHES": "OFF"},
            "esp32-s3": {"BENCH_BL": "64"},
        },
        sdkconfig="sdkconfig.bench.submitted")
    # V1U: the uniform flags.
    add("V1U-fm-16", "required", engine="v1", BENCH_ENGINE="1")
    add("V1U-fm-64", "required", engine="v1", BENCH_ENGINE="1", BENCH_BL="64")

    # ---- engine v2, 16 slots ----
    # CORE-fm-li-16 is the reference build: the synthesizer is a static
    # object, and every option has its default value.
    add("CORE-fm-li-16", "required")
    add("CORE-fm-ramp-16", "required", BENCH_ENV="RAMP")
    add("CORE-fm-li-64", "required", BENCH_BL="64")
    add("CORE-fm-ramp-64", "required", BENCH_ENV="RAMP", BENCH_BL="64")
    add("CORE-fmvirt-li-16", "required", BENCH_VOICE="FM_VIRTUAL")
    add("CORE-fmvirt-li-64", "required", BENCH_VOICE="FM_VIRTUAL", BENCH_BL="64")
    add("CORE-fm-li-32", "plan", BENCH_BL="32")
    for env in ("LI", "RAMP"):
        for bl in ("16", "64"):
            add(f"CORE-simple-{env.lower()}-{bl}", "plan",
                BENCH_VOICE="SIMPLE", BENCH_ENV=env, BENCH_BL=bl)

    # ---- STM32H723: caches and placement ----
    for bl in ("16", "64"):
        add(f"CACHE-off-fm-li-{bl}", "required", boards=["stm32h723"], BENCH_BL=bl,
            board_options={"stm32h723": {"ENABLE_CPU_CACHES": "OFF"}})
    add("CACHE-ionly-fm-li-16", "optional", boards=["stm32h723"], BENCH_EXTRA_DEFS="BENCH_DCACHE=0")
    add("CACHE-donly-fm-li-16", "optional", boards=["stm32h723"], BENCH_EXTRA_DEFS="BENCH_ICACHE=0")
    add("CORE-AXI-fm-li-16", "plan", boards=["stm32h723"],
        board_options={"stm32h723": {"BENCH_DATA_AXI": "ON"}})

    # ---- engine v2, 6 slots: string voice, two voice types, effects ----
    # These builds are made for each envelope given with --envelopes.
    for env in envelopes:
        e = env.lower()
        add(f"EXT-A-fm-{e}", "required", BENCH_SLOTS="6", BENCH_ENV=env)
        add(f"EXT-A-fmks-{e}", "required", BENCH_SLOTS="6", BENCH_ENV=env,
            BENCH_VOICE="FM_KS")
        for fx in ("DELAY", "REVERB", "BOTH"):
            # Shorter trace and queue: on the STM32F411 these builds are at
            # the limit of the RAM.
            add(f"EXT-B-{fx.lower()}-{e}", "required", BENCH_SLOTS="6", BENCH_ENV=env,
                BENCH_FX=fx, BENCH_TRACE_LEN="64", BENCH_QUEUE="6")
            add(f"EXT-B-NQ-{fx.lower()}-{e}", "required", engine="v2-noquiet",
                BENCH_SLOTS="6", BENCH_ENV=env, BENCH_FX=fx, BENCH_TRACE_LEN="64", BENCH_QUEUE="6")
    add("EXT-A-ks", "required", BENCH_SLOTS="6", BENCH_VOICE="KS")

    # ---- STM32F411: does it fit? Two voice types and effects in 128 kB. ----
    fit = {"BENCH_SLOTS": "6", "BENCH_VOICE": "FM_KS", "BENCH_TRACE_LEN": "0", "BENCH_QUEUE": "2"}
    add("FIT-fmks-li-reverb", "fit", boards=["stm32f411"], **fit, BENCH_FX="REVERB")
    add("FIT-fmks-li-delay", "fit", boards=["stm32f411"], **fit, BENCH_FX="DELAY")
    add("FIT-fmks-li-both", "fit", boards=["stm32f411"], **fit, BENCH_FX="BOTH")
    add("FIT-fmks-ramp-both", "fit", boards=["stm32f411"], **fit, BENCH_FX="BOTH",
        BENCH_ENV="RAMP")
    add("FIT-fmks-ramp-both-d6000", "fit", boards=["stm32f411"], **fit, BENCH_FX="BOTH",
        BENCH_ENV="RAMP", BENCH_DELAY_LEN="6000")
    add("FIT-fm-li-both-d6000", "fit", boards=["stm32f411"], BENCH_SLOTS="6",
        BENCH_FX="BOTH", BENCH_DELAY_LEN="6000", BENCH_TRACE_LEN="0", BENCH_QUEUE="2")

    # ---- optional ----
    add("OPT-irqmask-fm-li-16", "optional", BENCH_IRQMASK="1")
    add("OPT-zeroad-fm-li-16", "optional", BENCH_ZERO_AD="1")
    add("OPT-nousb-fm-li-16", "optional", BENCH_EXTRA_DEFS="BENCH_USB=0")
    add("OPT-long-fm-li-16", "optional", BENCH_SCENARIOS="long", BENCH_LONG_N="8")
    add("OPT-fastmath-fm-li-16", "optional", boards=["stm32f411", "stm32h723"],
        BENCH_FASTMATH="ALL")
    add("OPT-O3-lto-fm-li-16", "optional", boards=["stm32f411", "stm32h723"],
        BENCH_OPT="-O3", BENCH_LTO="ON")
    add("OPT-idfflags-fm-li-16", "optional", boards=["stm32f411", "stm32h723"],
        BENCH_MIRROR_IDF_FLAGS="ON")
    for env in envelopes:
        # Without effect_quiet(), with the FPU set to flush denormal numbers
        # to zero: what the hardware alone does about a decaying tail.
        add(f"OPT-fz-both-{env.lower()}", "optional", boards=["stm32f411", "stm32h723"],
            engine="v2-noquiet", BENCH_SLOTS="6", BENCH_ENV=env, BENCH_FX="BOTH", BENCH_TRACE_LEN="64",
            BENCH_QUEUE="6", BENCH_EXTRA_DEFS="BENCH_FZ=1")
    # STM32H723: both effects with the table envelope do not leave room for
    # the start-up stack in the DTCM; with the static data in the AXI SRAM
    # they do.
    add("EXT-B-AXI-both-li", "optional", boards=["stm32h723"], BENCH_SLOTS="6",
        BENCH_ENV="LI", BENCH_FX="BOTH", BENCH_TRACE_LEN="64", BENCH_QUEUE="6",
        board_options={"stm32h723": {"BENCH_DATA_AXI": "ON"}})
    add("OPT-double-fm-li-16", "optional", BENCH_ENGINE_DEFS="SYNTH_SAMPLE_USE_DOUBLE")
    # Options of one board.
    add("OPT-noart-fm-li-16", "optional", boards=["stm32f411"], BENCH_EXTRA_DEFS="BENCH_ART=0")
    add("OPT-usbprio0-fm-li-16", "optional", boards=["stm32f411"],
        BENCH_EXTRA_DEFS="BENCH_USB_IRQ_PRIO=0")
    add("OPT-i2s-3x64-fm-li-16", "optional", boards=["esp32-s3"],
        BENCH_EXTRA_DEFS="BENCH_I2S_DESC_NUM=3;BENCH_I2S_FRAME_NUM=64")

    # ---- the largest number of voices, and the recording of the line output ----
    # The scenario audio: two sine voices at a fixed level, the other voices
    # silent but computed, the number of voices rising from step to step.
    # SYNTH_HEADROOM is a build option of the engine (constants.h); it sets
    # the level of a voice and nothing else. With 0.25 the two tones are at
    # -14 dB of full scale each, whatever the number of slots.
    # The number of slots is the largest number of voices that is tried. 16
    # is a first value; for the limit of a board it is set with
    # --define BENCH_SLOTS=... (see README.md).
    for voice in ("FM", "SIMPLE"):
        add(f"AUDIO-{voice.lower()}-li-16", "audio", BENCH_VOICE=voice,
            BENCH_SCENARIOS="audio", BENCH_ENGINE_DEFS="SYNTH_HEADROOM=0.25")
    add("AUDIO-fm-ramp-16", "audio", BENCH_ENV="RAMP",
        BENCH_SCENARIOS="audio", BENCH_ENGINE_DEFS="SYNTH_HEADROOM=0.25")
    return builds


# ---------------------------------------------------------------------------
# Helpers

def run(command, cwd=None, env=None, log=None, check=True):
    """Runs a command, appends its output to the log file and returns
    (exit status, output)."""
    process = subprocess.run(command, cwd=cwd, env=env, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                             text=True, errors="replace")
    if log is not None:
        with open(log, "a") as f:
            f.write("$ " + " ".join(str(c) for c in command) + "\n" + process.stdout + "\n")
    if check and process.returncode != 0:
        raise RuntimeError(f"command failed ({process.returncode}): {' '.join(str(c) for c in command)}\n"
                           + process.stdout[-3000:])
    return process.returncode, process.stdout


def engine_sha(directory):
    """The hash bench.cmake computes: for every .h and .cpp file, in the
    order of the names, the line "<name>:<SHA-256>\\n"; the first 12 digits
    of the SHA-256 of these lines."""
    names = sorted(p.name for p in Path(directory).iterdir() if p.suffix in (".h", ".cpp"))
    lines = "".join(f"{name}:{hashlib.sha256((Path(directory) / name).read_bytes()).hexdigest()}\n"
                    for name in names)
    return hashlib.sha256(lines.encode()).hexdigest()[:12]


def git_describe(directory):
    env = dict(os.environ, GIT_OPTIONAL_LOCKS="0")
    status, output = run(["git", "-C", str(directory), "describe", "--always", "--dirty", "--tags"],
                         env=env, check=False)
    return output.strip() if status == 0 and output.strip() else "unknown"


def prepare_engines(engine, out):
    """Returns the directories of the three engine versions and their
    descriptions. v1 is taken from the tag v1-submitted with git archive;
    v2-noquiet is a copy of v2 in which effect_quiet() returns its argument."""
    engine = Path(engine).resolve()
    description = git_describe(engine)
    engines = {"v2": (engine, description)}

    v1 = out / "engine-v1"
    if not (v1 / "synth.h").exists():
        v1.mkdir(parents=True, exist_ok=True)
        archive = subprocess.run(["git", "-C", str(engine), "archive", "v1-submitted"],
                                 env=dict(os.environ, GIT_OPTIONAL_LOCKS="0"), stdout=subprocess.PIPE, check=True)
        subprocess.run(["tar", "-x", "-C", str(v1)], input=archive.stdout, check=True)
    engines["v1"] = (v1, "v1-submitted")

    noquiet = out / "engine-v2-noquiet"
    noquiet.mkdir(parents=True, exist_ok=True)
    for source in engine.iterdir():
        if source.suffix in (".h", ".cpp"):
            target = noquiet / source.name
            text = source.read_text()
            if source.name == "effect.h":
                body = "return std::abs(x) < effect_floor ? sample_t{0} : x;"
                if text.count(body) != 1:
                    raise RuntimeError("effect.h: the body of effect_quiet() was not found exactly once")
                text = text.replace(body, "return x;    // bench: effect_quiet() made the identity")
            if not target.exists() or target.read_text() != text:
                target.write_text(text)
    engines["v2-noquiet"] = (noquiet, description + "+noquiet")
    return engines


def cmake_definitions(build, board, engines, bench_dir):
    """All -D definitions of one build on one board, as a dict."""
    options = dict(DEFAULTS)
    options.update(build["options"])
    options.update(build["board_options"].get(board, {}))
    engine_dir, engine_description = engines[build["engine"]]
    options.update({
        "SYNTH_BENCH": "ON",
        "BENCH_DIR": str(bench_dir),
        "BENCH_ID": build["id"],
        "SYNTH_DIR": str(engine_dir),
        "BENCH_ENGINE_GIT": engine_description,
    })
    if board == "stm32h723":
        options.setdefault("ENABLE_CPU_CACHES", "ON")
        options.setdefault("BENCH_DATA_AXI", "OFF")
    if board == "esp32-s3":
        for name in ("BENCH_OPT", "BENCH_LTO", "BENCH_FASTMATH", "BENCH_MIRROR_IDF_FLAGS"):
            del options[name]
    return options


def changed_definitions(build, board):
    """The definitions that differ from the defaults, for the manifest."""
    options = dict(build["options"])
    options.update(build["board_options"].get(board, {}))
    text = " ".join(f"-D{k}={v}" for k, v in sorted(options.items()))
    if build["engine"] != "v2":
        text += f" engine={build['engine']}"
    if board == "esp32-s3" and build["sdkconfig"]:
        text += f" SDKCONFIG_DEFAULTS+={build['sdkconfig']}"
    return text.strip()


def check_flags(compile_commands, generated):
    """Compares what the firmware will print about its compiler flags with
    the command lines of main.cpp and of an engine source (voice.cpp) in
    compile_commands.json. Returns "yes", or "no: " and what differs.

    Checked: every flag of BENCH_FLAGS is on the command line of main.cpp;
    the optimization level and the language standard that count on that
    command line (the last -O and -std) are the ones in BENCH_OPT_FLAGS; the
    standard of the engine source is BENCH_ENGINE_STD; -ffast-math and -flto
    are on the two command lines exactly as BENCH_FASTMATH and BENCH_LTO say."""
    header = (Path(generated) / "bench_build.h").read_text()

    def define(name):
        match = re.search(rf'^#define {name} "?(.*?)"?$', header, re.M)
        return match.group(1) if match else ""

    commands = {}
    for entry in json.loads(Path(compile_commands).read_text()):
        tokens = shlex.split(entry["command"]) if "command" in entry else entry["arguments"]
        name = Path(entry["file"]).name
        if name in ("main.cpp", "voice.cpp"):
            commands[name] = tokens
    if set(commands) != {"main.cpp", "voice.cpp"}:
        return "no: main.cpp or voice.cpp is not in compile_commands.json"

    def last(tokens, prefix):
        found = [t for t in tokens if t.startswith(prefix)]
        return found[-1] if found else ""

    differences = []
    main, engine = commands["main.cpp"], commands["voice.cpp"]
    reported = define("BENCH_FLAGS").split()
    # CMake writes a quoted argument of the flags (the linker script is not
    # among them) as it is; a flag that the firmware reports must be there.
    missing = [f for f in reported if f not in main]
    if missing:
        differences.append(f"reported but not passed to main.cpp: {' '.join(missing)}")
    opt = define("BENCH_OPT_FLAGS").split()
    for prefix in ("-O", "-std="):
        if last(opt, prefix) != last(main, prefix):
            differences.append(f"main.cpp is compiled with {last(main, prefix)}, reported is {last(opt, prefix)}")
    if last(engine, "-O") != last(main, "-O"):
        differences.append(f"the engine is compiled with {last(engine, '-O')}, main.cpp with {last(main, '-O')}")
    if last(engine, "-std=") != "-std=" + define("BENCH_ENGINE_STD"):
        differences.append(f"the engine is compiled with {last(engine, '-std=')}, reported is {define('BENCH_ENGINE_STD')}")
    fastmath = define("BENCH_FASTMATH")
    expected = {"off": (False, False), "engine": (False, True), "all": (True, True)}.get(fastmath)
    actual = ("-ffast-math" in main, "-ffast-math" in engine)
    if expected != actual:
        differences.append(f"-ffast-math on main.cpp/engine is {actual}, reported is fastmath={fastmath}")
    if ("-flto" in main) != (define("BENCH_LTO") == "1"):
        differences.append(f"-flto on main.cpp is {'-flto' in main}, reported is lto={define('BENCH_LTO')}")
    return "yes" if not differences else "no: " + "; ".join(differences)


def size_sections(output):
    """Section sizes from the output of `size -A`, as a dict
    name -> (size, address)."""
    sections = {}
    for line in output.splitlines():
        parts = line.split()
        if len(parts) == 3 and parts[1].isdigit():
            sections[parts[0]] = (int(parts[1]), int(parts[2]))
    return sections


def count_indirect_calls(objdump, elf, board):
    """Indirect calls in the functions of the synthesizer and in
    Bench::block, from the disassembly: a virtual call that the compiler
    did not resolve is one of them. Returns (count, functions looked at)."""
    _, output = run([objdump, "-d", "-C", str(elf)])
    pattern = re.compile(r"\bblx\s+r\d+|\bbx\s+r(?!14)\d+" if board != "esp32-s3" else r"\bcallx\d+\b")
    wanted = re.compile(r"Synth<.*>::(render|operator\(\))|Bench<.*>::block|Voice.*::(render|operator\(\))")
    count, functions, inside = 0, 0, False
    for line in output.splitlines():
        header = re.match(r"^[0-9a-f]+ <(.*)>:$", line)
        if header:
            inside = bool(wanted.search(header.group(1)))
            functions += 1 if inside else 0
        elif inside and pattern.search(line):
            count += 1
    return count, functions


def stack_usage(directory, linked_symbols):
    """Largest stack frames of the functions that prepare the envelope
    table, from the .su files, if the function is in the linked program."""
    result = {}
    for su in Path(directory).rglob("*.su"):
        for line in su.read_text(errors="replace").splitlines():
            parts = line.split("\t")
            if len(parts) < 2 or not parts[1].isdigit():
                continue
            name = parts[0]
            # With link-time optimization the .su files have the plain name.
            if re.search(r"ADSR_LI_Shape::prepare|evaluate_array|adsr\.cpp:\d+:\d+:prepare(\.|$)", name):
                result["prepare"] = max(result.get("prepare", 0), int(parts[1]))
    if not any(re.search(r"ADSR_LI_Shape7prepare|evaluate_array", s) for s in linked_symbols):
        result["prepare"] = 0
    return result


# ---------------------------------------------------------------------------
# Building

class Builder:
    def __init__(self, args):
        self.args = args
        self.out = Path(args.out).resolve()
        self.out.mkdir(parents=True, exist_ok=True)
        self.projects = Path(args.projects).resolve()
        self.bench_dir = Path(args.bench_dir).resolve()
        self.engines = prepare_engines(args.engine, self.out)
        self.idf_prefix = self.idf_environment()
        self.host_cache = {}

    def idf_environment(self):
        """Shell text that sets up ESP-IDF. export.sh needs the Python
        version that ESP-IDF was installed with; --python-shim is a directory
        with `python` and `python3` of that version, put first on the PATH."""
        shim = Path(self.args.python_shim).expanduser()
        prefix = f'export PATH="{shim}:$PATH"; ' if shim.is_dir() else ""
        return prefix + f'. "{Path(self.args.idf_path).expanduser()}/export.sh" > /dev/null 2>&1; '

    def tool(self, board, name):
        return f"xtensa-esp32s3-elf-{name}" if board == "esp32-s3" else f"arm-none-eabi-{name}"

    def run_tool(self, board, command, **kwargs):
        if board == "esp32-s3":
            text = self.idf_prefix + " ".join(f"'{c}'" for c in command)
            return run(["bash", "-c", text], **kwargs)
        return run(command, **kwargs)

    # ---- firmware ----

    def build_stm32(self, build, board, directory, log):
        project = self.projects / PROJECT[board]
        definitions = cmake_definitions(build, board, self.engines, self.bench_dir)
        command = ["cmake", "-S", str(project), "-B", str(directory), "-G", "Ninja",
                   f"-DCMAKE_TOOLCHAIN_FILE={project}/cmake/gcc-arm-none-eabi.cmake", "-DCMAKE_BUILD_TYPE=Release"]
        command += [f"-D{k}={v}" for k, v in definitions.items()]
        run(command, log=log)
        run(["cmake", "--build", str(directory)], log=log)
        elf = directory / f"{PROJECT[board]}.elf"
        generated = directory / "bench_generated"
        return elf, generated, directory

    def build_esp32(self, build, directory, log):
        """ESP-IDF compiles about a thousand files that do not depend on the
        bench options. They are compiled once per sdkconfig, in a tree that is
        shared by all the builds with that sdkconfig; what a build needs to
        be flashed and identified is copied to its own directory."""
        project = self.projects / PROJECT["esp32-s3"]
        definitions = cmake_definitions(build, "esp32-s3", self.engines, self.bench_dir)
        variant = build["sdkconfig"] or "default"
        tree = directory if self.args.esp_separate else self.out / "esp32-s3" / f"_tree-{variant}"
        tree.mkdir(parents=True, exist_ok=True)
        # The target is given here: without it idf.py takes it from the
        # sdkconfig in the project directory, and builds for the ESP32 if
        # that file does not exist.
        command = ["idf.py", "-C", str(project), "-B", str(tree), "-D", "IDF_TARGET=esp32s3",
                   "-D", f"SDKCONFIG={tree}/sdkconfig"]
        if build["sdkconfig"]:
            command += ["-D", f"SDKCONFIG_DEFAULTS={project}/sdkconfig.defaults;{project}/{build['sdkconfig']}"]
        else:
            command += ["-D", f"SDKCONFIG_DEFAULTS={project}/sdkconfig.defaults"]
        for k, v in definitions.items():
            command += ["-D", f"{k}={v}"]
        command += ["build"]
        self.run_tool("esp32-s3", command, log=log)

        name = PROJECT["esp32-s3"]
        if tree != directory:
            for relative in (f"{name}.elf", f"{name}.bin", f"{name}.map", "flash_args", "sdkconfig",
                             "bootloader/bootloader.bin", "partition_table/partition-table.bin",
                             "esp-idf/main/bench_generated/bench_build.h", "compile_commands.json"):
                source = tree / relative
                target = directory / relative
                target.parent.mkdir(parents=True, exist_ok=True)
                shutil.copy2(source, target)
        return directory / f"{name}.elf", directory / "esp-idf" / "main" / "bench_generated", tree

    # ---- size probe ----

    def probe(self, build, board, generated, directory, log):
        """sizeof of the synthesizer, the effects and the bench object in the
        ABI of the board: a file that defines three arrays of these lengths
        is compiled for the board, not linked, and read with nm."""
        engine_dir = self.engines[build["engine"]][0]
        slots = dict(DEFAULTS, **build["options"])["BENCH_SLOTS"]
        engine_defs = dict(DEFAULTS, **build["options"])["BENCH_ENGINE_DEFS"]
        source = directory / "size_probe.cpp"
        source.write_text(
            '#include "synth_bench.h"\n'
            "struct ProbePort {\n"
            '    static constexpr const char* board{""}; static constexpr const char* cpu{""};\n'
            '    static constexpr const char* counter{""}; static constexpr const char* rtos{""};\n'
            "    static uint32_t cycles(); static uint32_t cpu_hz();\n"
            "    static void write(const char*, std::size_t); static void irq_mask(); static void irq_unmask();\n"
            "    static uint32_t preempt_count(); static uint32_t preempt_cycles(); static uint32_t xruns();\n"
            '    static constexpr const char* lag_unit{""}; static uint32_t late_limit(uint32_t);\n'
            "    static uint32_t lag(const int16_t*); static uint32_t lag_limit(); static uint32_t misses();\n"
            "    static void describe(bench::Line&); static void status(bench::Line&);\n"
            "};\n"
            "char probe_synth[bench::Instrument::size_of_synth];\n"
            "char probe_fx[bench::Instrument::size_of_fx + 1];\n"
            "char probe_bench[sizeof(bench::Bench<ProbePort>)];\n")
        standard = "-std=gnu++20" if build["engine"] == "v1" else "-std=c++20"
        command = [self.tool(board, "g++"), *CPU_FLAGS[board], standard, "-O2", "-fno-rtti", "-fno-exceptions",
                   f"-DSYNTH_N_VOICES={slots}", *[f"-D{d}" for d in engine_defs.split(";") if d],
                   "-I", str(engine_dir), "-I", str(self.bench_dir), "-I", str(generated),
                   "-c", str(source), "-o", str(directory / "size_probe.o")]
        self.run_tool(board, command, log=log)
        _, output = self.run_tool(board, [self.tool(board, "nm"), "-S", str(directory / "size_probe.o")])
        sizes = {}
        for line in output.splitlines():
            parts = line.split()
            if len(parts) == 4 and parts[3].startswith("probe_"):
                sizes[parts[3][6:]] = int(parts[1], 16)
        sizes["fx"] = sizes.get("fx", 1) - 1
        return sizes

    # ---- the bench on this computer ----

    def host_run(self, build, board, generated, directory, log):
        """Compiles bench_host.cpp with the options of the firmware and runs
        it with the fake counter. Returns (seconds of the run on the board,
        lines of the log)."""
        engine_dir = self.engines[build["engine"]][0]
        options = dict(DEFAULTS, **build["options"])
        options.update({k: v for k, v in build["board_options"].get(board, {}).items() if k in DEFAULTS})
        key = (build["id"], build["engine"], tuple(sorted(options.items())))
        if key not in self.host_cache:
            binary = directory / "bench_host"
            standard = "-std=gnu++17" if build["engine"] == "v1" else "-std=c++20"
            sources = [engine_dir / n for n in ("adsr.cpp", "oscillator.cpp", "voice.cpp")]
            command = ["g++", standard, "-O2", f"-DSYNTH_N_VOICES={options['BENCH_SLOTS']}",
                       *[f"-D{d}" for d in options["BENCH_ENGINE_DEFS"].split(";") if d],
                       "-I", str(engine_dir), "-I", str(self.bench_dir), "-I", str(generated),
                       str(self.bench_dir / "bench_host.cpp"), *[str(s) for s in sources], "-o", str(binary)]
            run(command, log=log)
            with open(directory / "host.log", "w") as f:
                subprocess.run([str(binary), "fake"], stdout=f, check=True)
            binary.unlink()
            text = (directory / "host.log").read_text()
            blocks = [int(m.group(1)) for m in re.finditer(r"^SB1 D .*\bblocks=(\d+)", text, re.M)]
            block_length = int(options["BENCH_BL"])
            seconds = blocks[0] * block_length / 48000 if blocks else 0
            self.host_cache[key] = (seconds, text.count("\n"), text)
        seconds, lines, text = self.host_cache[key]
        if not (directory / "host.log").exists():
            (directory / "host.log").write_text(text)
        return seconds, lines

    # ---- one build ----

    def build(self, build, board):
        directory = self.out / board / build["id"]
        if directory.exists() and not self.args.keep:
            shutil.rmtree(directory)
        directory.mkdir(parents=True, exist_ok=True)
        log = directory / "build.log"
        log.write_text("")
        row = {"id": build["id"], "board": board, "group": build["group"],
               "engine": build["engine"],
               "engine_git": self.engines[build["engine"]][1],
               "engine_sha": engine_sha(self.engines[build["engine"]][0]),
               "definitions": changed_definitions(build, board), "status": "failed", "elf": ""}
        try:
            if board == "esp32-s3":
                elf, generated, tree = self.build_esp32(build, directory, log)
            else:
                elf, generated, tree = self.build_stm32(build, board, directory, log)

            _, size_output = self.run_tool(board, [self.tool(board, "size"), "-A", str(elf)])
            sections = size_sections(size_output)
            row["elf"] = str(elf)
            row["elf_bytes"] = elf.stat().st_size
            row["elf_sha256"] = hashlib.sha256(elf.read_bytes()).hexdigest()[:16]
            if board == "esp32-s3":
                ram = [n for n in sections if n in (".dram0.data", ".dram0.bss", ".noinit")]
                flash = [n for n in sections if n.startswith((".flash", ".iram0.text", ".iram0.vectors",
                                                              ".dram0.data"))]
                row["ram_data"] = sections.get(".dram0.data", (0, 0))[0]
                row["ram_bss"] = sections.get(".dram0.bss", (0, 0))[0]
                row["ram_static"] = sum(sections[n][0] for n in ram)
                row["flash"] = sum(sections[n][0] for n in flash)
            else:
                data, bss = sections[".data"][0], sections[".bss"][0]
                dma = sections.get(".dma_buffers", (0, 0))[0]
                row["ram_data"], row["ram_bss"] = data, bss
                row["ram_static"] = data + bss + sections.get(".tdata", (0, 0))[0] + sections.get(".tbss", (0, 0))[0]
                row["ram_dma"] = dma
                row["ram_reserve"] = sections.get("._user_heap_stack", (0, 0))[0]
                row["flash"] = sum(sections[n][0] for n in sections
                                   if 0x08000000 <= sections[n][1] < 0x10000000) + data
                # RAM that is left for the stack, in the region that holds
                # it. With BENCH_DATA_AXI the static data are elsewhere.
                in_stack_region = row["ram_static"] if sections[".bss"][1] < 0x24000000 else 0
                row["ram_free"] = RAM_BYTES[board] - in_stack_region

            _, symbols = self.run_tool(board, [self.tool(board, "nm"), str(elf)])
            usage = stack_usage(tree if board != "esp32-s3" else directory, symbols.splitlines())
            if board != "esp32-s3":
                row["su_prepare"] = usage.get("prepare", 0)
                # The table of ADSR_LI is prepared in the constructor of the
                # synthesizer, before main(). Its frame, from the .su file,
                # plus a margin for the frames of its callers and for the
                # interrupts, is the stack the firmware needs. It is an
                # estimate; the firmware reports the measured value
                # (stack_boot, stack_run).
                row["stack_need"] = row["su_prepare"] + STACK_MARGIN
                row["fits"] = "yes" if row["ram_free"] >= row["stack_need"] else "NO"
                for su in Path(tree).rglob("*.su"):
                    if su.name in ("main.cpp.su", "adsr.cpp.su"):
                        shutil.copy2(su, directory / su.name)

            calls, functions = count_indirect_calls(self.tool(board, "objdump"), elf, board) \
                if board != "esp32-s3" else self.esp_indirect_calls(elf)
            row["indirect_calls"], row["functions_checked"] = calls, functions

            sizes = self.probe(build, board, generated, directory, log)
            row["sizeof_synth"], row["sizeof_fx"], row["sizeof_bench"] = sizes["synth"], sizes["fx"], sizes["bench"]

            seconds, lines = self.host_run(build, board, generated, directory, log)
            row["run_s"], row["host_lines"] = round(seconds, 1), lines

            row["flags_check"] = check_flags(directory / "compile_commands.json", generated)
            if row["flags_check"] != "yes":
                raise RuntimeError("the flags the firmware reports are not the flags of the build: "
                                   + row["flags_check"])

            row["flash_command"] = FLASH_COMMAND[board].format(elf=elf, dir=directory)
            row["status"] = "ok"

            if board != "esp32-s3" and not self.args.keep_objects:
                for obj in list(directory.rglob("*.obj")) + list(directory.rglob("*.o")):
                    obj.unlink()
        except Exception as error:      # the manifest records the failure and the script goes on
            row["error"] = str(error).splitlines()[0][:300]
            # A program that is too large for the RAM does not link; the
            # linker says by how much.
            overflow = re.search(r"region `(\w+)' overflowed by (\d+) bytes", str(error) + log.read_text())
            if overflow:
                row["error"] = f"does not link: region {overflow.group(1)} overflowed by {overflow.group(2)} bytes"
            with open(log, "a") as f:
                f.write(f"\nFAILED: {error}\n")
        return row

    def esp_indirect_calls(self, elf):
        _, output = self.run_tool("esp32-s3", [self.tool("esp32-s3", "objdump"), "-d", "-C", str(elf)])
        wanted = re.compile(r"Synth<.*>::(render|operator\(\))|Bench<.*>::block|Voice.*::(render|operator\(\))")
        count, functions, inside = 0, 0, False
        for line in output.splitlines():
            header = re.match(r"^[0-9a-f]+ <(.*)>:$", line)
            if header:
                inside = bool(wanted.search(header.group(1)))
                functions += 1 if inside else 0
            elif inside and re.search(r"\bcallx\d+\b", line):
                count += 1
        return count, functions


COLUMNS = ["id", "board", "group", "engine", "engine_git", "engine_sha", "definitions",
           "status", "ram_static", "ram_data", "ram_bss", "ram_dma", "ram_reserve", "ram_free", "su_prepare",
           "stack_need", "fits", "flash", "sizeof_synth", "sizeof_fx", "sizeof_bench",
           "indirect_calls", "functions_checked", "flags_check", "run_s", "host_lines", "elf_bytes", "elf_sha256",
           "elf",
           "flash_command", "error"]


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--projects", help="directory that contains the three firmware projects, with the bench patches")
    parser.add_argument("--engine", help="directory of the engine (a git working tree with the tag v1-submitted)")
    parser.add_argument("--bench-dir", default=str(Path(__file__).resolve().parent.parent / "shared"),
                        help="directory of synth_bench.h, bench.cmake and bench_host.cpp")
    parser.add_argument("--out", help="output directory")
    parser.add_argument("--boards", default=",".join(BOARDS), help="boards, separated by commas")
    parser.add_argument("--groups", default="required,plan,fit,optional,audio", help="groups, separated by commas")
    parser.add_argument("--only", default="", help="regular expression; only the build ids that match")
    parser.add_argument("--envelopes", default="LI,RAMP",
                        help="envelopes for which the EXT builds are made")
    parser.add_argument("--idf-path", default="~/.espressif/esp-idf")
    parser.add_argument("--python-shim", default="~/.espressif/pyshim",
                        help="directory with python and python3 of the version ESP-IDF needs; put first on the PATH")
    parser.add_argument("--esp-separate", action="store_true",
                        help="ESP32-S3: a complete ESP-IDF build tree per build (slow, 135 MB each)")
    parser.add_argument("--jobs", type=int, default=2, help="STM32 builds that run at the same time")
    parser.add_argument("--keep", action="store_true", help="do not delete an existing build directory first")
    parser.add_argument("--keep-objects", action="store_true", help="STM32: keep the object files")
    parser.add_argument("--list", action="store_true", help="print the matrix and exit")
    parser.add_argument("--define", action="append", default=[], metavar="NAME=VALUE",
                        help="a bench option for the selected builds, instead of the value of the matrix; "
                             "may be given several times. Give --suffix with it, so that the id says so.")
    parser.add_argument("--suffix", default="",
                        help="text appended to the id of the selected builds; write it as --suffix=-s40 if it "
                             "starts with a minus sign")
    args = parser.parse_args()

    boards = [b for b in args.boards.split(",") if b]
    groups = args.groups.split(",")
    builds = [b for b in matrix([e for e in args.envelopes.split(",") if e])
              if b["group"] in groups and re.search(args.only, b["id"])]
    overrides = dict(d.split("=", 1) for d in args.define)
    if overrides and not args.suffix:
        parser.error("--define changes what a build is; give --suffix as well")
    for build in builds:
        build["options"].update(overrides)
        build["id"] += args.suffix
    jobs = [(b, board) for b in builds for board in b["boards"] if board in boards]

    if args.list:
        for build, board in jobs:
            print(f"{board:10} {build['id']:28} {build['group']:9} {changed_definitions(build, board)}")
        print(f"{len(jobs)} builds")
        return 0
    if not (args.projects and args.engine and args.out):
        parser.error("--projects, --engine and --out are needed")

    builder = Builder(args)
    started = time.time()
    rows = []

    def report(row):
        rows.append(row)
        print(f"[{len(rows):3}/{len(jobs)}] {row['board']:10} {row['id']:28} {row['status']:6} "
              f"ram={row.get('ram_static', '-'):>7} flash={row.get('flash', '-'):>7} "
              f"run={row.get('run_s', '-')} s {row.get('error', '')}", flush=True)

    stm32 = [(b, board) for b, board in jobs if board != "esp32-s3"]
    esp32 = [(b, board) for b, board in jobs if board == "esp32-s3"]
    with concurrent.futures.ThreadPoolExecutor(max_workers=max(1, args.jobs)) as pool:
        for row in pool.map(lambda job: builder.build(*job), stm32):
            report(row)
    # The ESP32-S3 builds share a tree, so they run one after the other.
    for build, board in esp32:
        report(builder.build(build, board))

    # Rows of an existing manifest for builds that were not built again are
    # kept, so that a single build can be added or repeated later.
    rebuilt = {(r["board"], r["id"]) for r in rows}
    if (builder.out / "manifest.csv").exists():
        with open(builder.out / "manifest.csv", newline="") as f:
            rows = [r for r in csv.DictReader(f) if (r["board"], r["id"]) not in rebuilt] + rows
    order = {b: i for i, b in enumerate(BOARDS)}
    ids = [b["id"] for b in matrix(["LI", "RAMP"])]
    rows.sort(key=lambda r: (order[r["board"]], ids.index(r["id"]) if r["id"] in ids else len(ids), r["id"]))
    # Written to a second file and renamed, so that a program that reads the
    # manifest at this moment (a measurement run) sees the old or the new one.
    with open(builder.out / "manifest.csv.new", "w", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=COLUMNS, extrasaction="ignore")
        writer.writeheader()
        writer.writerows(rows)
    os.replace(builder.out / "manifest.csv.new", builder.out / "manifest.csv")
    with open(builder.out / "manifest.json", "w") as f:
        json.dump({"written": time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime()),
                   "engine": {k: {"dir": str(v[0]), "git": v[1], "sha": engine_sha(v[0])}
                              for k, v in builder.engines.items()},
                   "bench_header_sha": hashlib.sha256((builder.bench_dir / "synth_bench.h").read_bytes()).hexdigest()[:12],
                   "builds": rows}, f, indent=1)
    failed = [r for r in rows if r["status"] != "ok" and (r["board"], r["id"]) in rebuilt]
    print(f"{len(rebuilt) - len(failed)} of {len(rebuilt)} builds succeeded in {time.time() - started:.0f} s; "
          f"manifest ({len(rows)} rows): {builder.out / 'manifest.csv'}")
    return 1 if failed else 0


if __name__ == "__main__":
    sys.exit(main())
