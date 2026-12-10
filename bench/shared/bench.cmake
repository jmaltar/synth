# Build side of the bench firmware, shared by the three firmware projects, so
# that an option has the same name and the same meaning on every board.
#
# A project includes this file when it is configured with -DSYNTH_BENCH=ON and
# -DBENCH_DIR=<directory of this file>, and then calls
#
#   synth_bench_flags()             STM32 projects only, right after project():
#                                   the optional changes of the compiler flags
#   synth_bench_target(<target> <main source>)
#                                   writes bench_build.h, which carries the
#                                   options to synth_bench.h, and sets what
#                                   the engine sources need
#
# The project sets BENCH_FLAGS_STRING to its compiler flags before the second
# call (the STM32 projects with synth_bench_cxx_flags()), and uses BENCH_SLOTS
# for SYNTH_N_VOICES.
#
# The options. Without any of them the build is the default one: engine
# v2, FMVoice with ADSR_LI, block of 16, the flags of the project.

set(BENCH_ID "unnamed" CACHE STRING "Measurement id, printed by the firmware")
set(BENCH_ENGINE 2 CACHE STRING "2: engine v2; 1: the submitted engine (SYNTH_DIR must then be a checkout of v1-submitted)")
set(BENCH_VOICE FM CACHE STRING "FM, SIMPLE, KS, FM_KS or FM_VIRTUAL")
set(BENCH_ENV LI CACHE STRING "LI or RAMP")
set(BENCH_BL 16 CACHE STRING "Mono samples per block")
set(BENCH_SLOTS 16 CACHE STRING "Slots of the synthesizer (SYNTH_N_VOICES)")
set(BENCH_FX NONE CACHE STRING "NONE, DELAY, REVERB or BOTH")
set(BENCH_DELAY_LEN 12000 CACHE STRING "Length of the delay line in samples")
set(BENCH_SCENARIOS default CACHE STRING "default, or a list of: sweep burst together together_alt typechange tail long audio")
set(BENCH_REPS 3 CACHE STRING "Repetitions of every scenario")
set(BENCH_TC_REPS 50 CACHE STRING "Repetitions of the scenario typechange")
set(BENCH_LONG_N "" CACHE STRING "Notes held in the scenario long (default: half of the slots)")
set(BENCH_LONG_S 1800 CACHE STRING "Duration of the scenario long in seconds")
set(BENCH_AUDIO_TONES 2 CACHE STRING "Scenario audio: audible sine voices (1 to 3)")
set(BENCH_AUDIO_FROM "" CACHE STRING "Scenario audio: sounding voices in its first step (default: BENCH_AUDIO_TONES)")
set(BENCH_AUDIO_S 10 CACHE STRING "Scenario audio: seconds for which every number of voices is held")
set(BENCH_IRQMASK 0 CACHE STRING "1: interrupts are masked during the timed call")
set(BENCH_ZERO_AD 0 CACHE STRING "1: envelopes with no attack and no decay")
set(BENCH_OLD_WINDOW 0 CACHE STRING "1: also report the free-running 3 s window of the submitted firmware")
set(BENCH_TRACE_LEN 256 CACHE STRING "Blocks of one raw trace; 0: none")
set(BENCH_QUEUE default CACHE STRING "Finished windows that can wait to be printed; default: 2 * BENCH_SLOTS + 4, at most 36")
set(BENCH_ENGINE_GIT "" CACHE STRING "Description of the engine version; default: git describe in SYNTH_DIR")
set(BENCH_EXTRA_DEFS "" CACHE STRING "List of NAME=VALUE for options of one board, e.g. BENCH_USB=0")
set(BENCH_ENGINE_DEFS "" CACHE STRING "List of compile definitions for the engine, e.g. SYNTH_SAMPLE_USE_DOUBLE")

# Changes of the compiler flags (STM32 projects; on the ESP32-S3 the flags
# come from the sdkconfig).
set(BENCH_OPT "" CACHE STRING "Optimization level instead of the one of the project, e.g. -O3")
option(BENCH_LTO "Link-time optimization" OFF)
set(BENCH_FASTMATH OFF CACHE STRING "OFF, ENGINE (-ffast-math on the engine .cpp files, as submitted) or ALL")
option(BENCH_MIRROR_IDF_FLAGS "Add the two flags that ESP-IDF always passes: -fno-jump-tables -fno-tree-switch-conversion" OFF)

macro(synth_bench_flags)
    if(BENCH_OPT)
        set(CMAKE_C_FLAGS_RELEASE "${BENCH_OPT} -g0")
        set(CMAKE_CXX_FLAGS_RELEASE "${BENCH_OPT} -g0")
    endif()
    if(BENCH_LTO)
        string(APPEND CMAKE_C_FLAGS_RELEASE " -flto")
        string(APPEND CMAKE_CXX_FLAGS_RELEASE " -flto")
        string(APPEND CMAKE_EXE_LINKER_FLAGS " -flto")
    endif()
    if(BENCH_FASTMATH STREQUAL "ALL")
        string(APPEND CMAKE_C_FLAGS_RELEASE " -ffast-math")
        string(APPEND CMAKE_CXX_FLAGS_RELEASE " -ffast-math")
    endif()
    if(BENCH_MIRROR_IDF_FLAGS)
        string(APPEND CMAKE_C_FLAGS_RELEASE " -fno-jump-tables -fno-tree-switch-conversion")
        string(APPEND CMAKE_CXX_FLAGS_RELEASE " -fno-jump-tables -fno-tree-switch-conversion")
    endif()
endmacro()

# The flags CMake passes to every C++ file of the project: the general ones,
# the ones of the build type that is configured, and the option for the
# language standard that CMake derives from CMAKE_CXX_STANDARD and
# CMAKE_CXX_EXTENSIONS. host/bench_build.py compares the result with the
# command line in compile_commands.json.
function(synth_bench_cxx_flags out)
    string(TOUPPER "${CMAKE_BUILD_TYPE}" build_type)
    set(flags "${CMAKE_CXX_FLAGS} ${CMAKE_CXX_FLAGS_${build_type}}")
    if(CMAKE_CXX_STANDARD)
        if(CMAKE_CXX_EXTENSIONS)
            string(APPEND flags " ${CMAKE_CXX${CMAKE_CXX_STANDARD}_EXTENSION_COMPILE_OPTION}")
        else()
            string(APPEND flags " ${CMAKE_CXX${CMAKE_CXX_STANDARD}_STANDARD_COMPILE_OPTION}")
        endif()
    endif()
    set(${out} "${flags}" PARENT_SCOPE)
endfunction()

# Output of a read-only git command in a directory, or "unknown".
function(synth_bench_git_describe dir out)
    execute_process(
        COMMAND ${CMAKE_COMMAND} -E env GIT_OPTIONAL_LOCKS=0 git -C ${dir} describe --always --dirty --tags
        OUTPUT_VARIABLE description OUTPUT_STRIP_TRAILING_WHITESPACE
        ERROR_QUIET RESULT_VARIABLE result)
    if(NOT result EQUAL 0 OR description STREQUAL "")
        set(description "unknown")
    endif()
    set(${out} "${description}" PARENT_SCOPE)
endfunction()

# Hash of the engine sources: for every .h and .cpp file of SYNTH_DIR, in the
# order of the names, the line "<name>:<SHA-256 of the file>\n"; the first 12
# digits of the SHA-256 of these lines. host/bench_build.py computes the same.
function(synth_bench_engine_sha dir out)
    file(GLOB files RELATIVE ${dir} ${dir}/*.h ${dir}/*.cpp)
    list(SORT files)
    set(lines "")
    foreach(name ${files})
        file(SHA256 ${dir}/${name} digest)
        string(APPEND lines "${name}:${digest}\n")
    endforeach()
    string(SHA256 digest "${lines}")
    string(SUBSTRING ${digest} 0 12 digest)
    set(${out} ${digest} PARENT_SCOPE)
endfunction()

function(synth_bench_target target main_source)
    if(NOT BENCH_ENGINE EQUAL 1 AND NOT BENCH_ENGINE EQUAL 2)
        message(FATAL_ERROR "BENCH_ENGINE must be 1 or 2")
    endif()

    # ---- what is built ----
    set(engine_git "${BENCH_ENGINE_GIT}")
    if(engine_git STREQUAL "")
        synth_bench_git_describe(${SYNTH_DIR} engine_git)
    endif()
    synth_bench_git_describe(${CMAKE_SOURCE_DIR} wrapper_git)
    synth_bench_engine_sha(${SYNTH_DIR} engine_sha)
    file(SHA256 ${BENCH_DIR}/synth_bench.h header_sha)
    string(SUBSTRING ${header_sha} 0 12 header_sha)

    # ---- the flags, for the header the firmware prints ----
    string(REGEX REPLACE "[ \t\r\n]+" " " flags "${BENCH_FLAGS_STRING}")
    string(STRIP "${flags}" flags)
    string(REPLACE "\"" "'" flags "${flags}")
    string(REPLACE "\\" "/" flags "${flags}")
    if(BENCH_ENGINE EQUAL 1)
        # With the submitted engine the main source is compiled as GNU C++20
        # (see "the engine sources" below); the option is the last one on its
        # command line.
        string(APPEND flags " -std=gnu++20")
    endif()
    # The optimization level, the debug level and the language standard that
    # count: of each, the last one on the command line.
    set(opt_level "")
    set(debug_level "")
    set(standard "")
    string(REPLACE " " ";" flag_list "${flags}")
    foreach(flag ${flag_list})
        if(flag MATCHES "^-O")
            set(opt_level "${flag}")
        elseif(flag MATCHES "^-g[0-9]?$")
            set(debug_level "${flag}")
        elseif(flag MATCHES "^-std=")
            set(standard "${flag}")
        endif()
    endforeach()
    string(STRIP "${opt_level} ${debug_level} ${standard}" opt_flags)
    string(REGEX REPLACE "  +" " " opt_flags "${opt_flags}")
    # The language standard of the engine sources. The submitted engine is
    # compiled as GNU C++17 whatever the flags of the project say (see "the
    # engine sources" below); otherwise it is the one of the main source.
    set(engine_std "unknown")
    if(standard MATCHES "^-std=(.*)$")
        set(engine_std "${CMAKE_MATCH_1}")
    endif()
    if(BENCH_ENGINE EQUAL 1)
        set(engine_std "gnu++17")
    endif()
    if(BENCH_LTO)
        set(lto 1)
    else()
        set(lto 0)
    endif()
    string(TOLOWER "${BENCH_FASTMATH}" fastmath)

    # ---- the scenarios ----
    set(scenario_names sweep burst together together_alt typechange tail long audio)
    set(scenario_define "")
    if(NOT BENCH_SCENARIOS STREQUAL "default")
        string(REPLACE "," ";" wanted "${BENCH_SCENARIOS}")
        set(mask 0)
        foreach(name ${wanted})
            list(FIND scenario_names ${name} index)
            if(index EQUAL -1)
                message(FATAL_ERROR "BENCH_SCENARIOS: unknown scenario '${name}'")
            endif()
            math(EXPR mask "${mask} | (1 << ${index})")
        endforeach()
        set(scenario_define "#define BENCH_SCENARIOS ${mask}\n")
    endif()

    set(long_n_define "")
    if(NOT BENCH_LONG_N STREQUAL "")
        set(long_n_define "#define BENCH_LONG_N ${BENCH_LONG_N}\n")
    endif()

    set(audio_from_define "")
    if(NOT BENCH_AUDIO_FROM STREQUAL "")
        set(audio_from_define "#define BENCH_AUDIO_FROM ${BENCH_AUDIO_FROM}\n")
    endif()

    set(extra_defines "")
    foreach(definition ${BENCH_EXTRA_DEFS})
        string(REPLACE "=" " " definition "${definition}")
        string(APPEND extra_defines "#define ${definition}\n")
    endforeach()

    set(generated_dir ${CMAKE_CURRENT_BINARY_DIR}/bench_generated)
    # The queue of finished windows. On the STM32 boards nothing is printed while
    # the audio interrupt takes all the time, so by default a whole repetition
    # of the sweep fits (2 windows per slot and 3 more), up to 36 windows.
    if(BENCH_QUEUE STREQUAL "default")
        math(EXPR bench_queue "2 * ${BENCH_SLOTS} + 4")
        if(bench_queue GREATER 36)
            set(bench_queue 36)
        endif()
    else()
        set(bench_queue ${BENCH_QUEUE})
    endif()
    file(WRITE ${generated_dir}/bench_build.h.new
"// Written by bench.cmake when the project is configured. Do not edit.
#define BENCH_ID \"${BENCH_ID}\"
#define BENCH_ENGINE ${BENCH_ENGINE}
#define BENCH_VOICE BENCH_${BENCH_VOICE}
#define BENCH_ENV BENCH_${BENCH_ENV}
#define BENCH_BL ${BENCH_BL}
#define BENCH_FX BENCH_${BENCH_FX}
#define BENCH_DELAY_LEN ${BENCH_DELAY_LEN}
#define BENCH_REPS ${BENCH_REPS}
#define BENCH_TC_REPS ${BENCH_TC_REPS}
#define BENCH_LONG_S ${BENCH_LONG_S}
#define BENCH_AUDIO_TONES ${BENCH_AUDIO_TONES}
#define BENCH_AUDIO_S ${BENCH_AUDIO_S}
#define BENCH_IRQMASK ${BENCH_IRQMASK}
#define BENCH_ZERO_AD ${BENCH_ZERO_AD}
#define BENCH_OLD_WINDOW ${BENCH_OLD_WINDOW}
#define BENCH_TRACE_LEN ${BENCH_TRACE_LEN}
#define BENCH_QUEUE ${bench_queue}
#define BENCH_ENGINE_GIT \"${engine_git}\"
#define BENCH_ENGINE_SHA \"${engine_sha}\"
#define BENCH_WRAPPER_GIT \"${wrapper_git}\"
#define BENCH_HEADER_SHA \"${header_sha}\"
#define BENCH_FLAGS \"${flags}\"
#define BENCH_OPT_FLAGS \"${opt_flags}\"
#define BENCH_ENGINE_STD \"${engine_std}\"
#define BENCH_LTO ${lto}
#define BENCH_FASTMATH \"${fastmath}\"
${scenario_define}${long_n_define}${audio_from_define}${extra_defines}")
    configure_file(${generated_dir}/bench_build.h.new ${generated_dir}/bench_build.h COPYONLY)

    target_include_directories(${target} PRIVATE ${BENCH_DIR} ${generated_dir})
    target_compile_definitions(${target} PRIVATE SYNTH_BENCH=1 ${BENCH_ENGINE_DEFS})

    # ---- the engine sources ----
    set(engine_sources ${SYNTH_DIR}/adsr.cpp ${SYNTH_DIR}/oscillator.cpp ${SYNTH_DIR}/voice.cpp)
    set(engine_options "")
    if(BENCH_ENGINE EQUAL 1)
        # The submitted engine: its sources are C++17 with GNU extensions (it
        # uses M_PI), and it has one more source file. The main source
        # includes its headers and may itself need C++20, so it is compiled
        # as GNU C++20. An option given for one source file comes after the
        # options of the target on the command line, so it is the one that
        # counts.
        target_sources(${target} PRIVATE ${SYNTH_DIR}/synth.cpp)
        list(APPEND engine_sources ${SYNTH_DIR}/synth.cpp)
        list(APPEND engine_options -std=gnu++17)
        set_source_files_properties(${main_source} PROPERTIES COMPILE_OPTIONS "-std=gnu++20")
    endif()
    if(BENCH_FASTMATH STREQUAL "ENGINE")
        list(APPEND engine_options -ffast-math -fno-math-errno -ffp-contract=fast)
    endif()
    if(engine_options)
        set_source_files_properties(${engine_sources} PROPERTIES COMPILE_OPTIONS "${engine_options}")
    endif()

    message(STATUS "Bench build '${BENCH_ID}': engine ${BENCH_ENGINE} (${engine_git}, ${engine_sha}), "
                   "${BENCH_VOICE}/${BENCH_ENV}, block ${BENCH_BL}, ${BENCH_SLOTS} slots, effects ${BENCH_FX}")
endfunction()
