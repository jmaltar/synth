#!/usr/bin/env bash
# The tests of the engine. Every check builds small programs against the engine,
# runs them and prints what it found; README.md says what each check verifies
# and what output to expect.
#
#   ENGINE  directory of the engine (default: the parent of this directory)
#   WORK    scratch directory for binaries and renders (default: build/ here);
#           it is deleted and created again by every run
#
# Needs g++ (C++20), git and python3 with numpy. The checks that look at the
# code for the target processors need arm-none-eabi-g++ and, for the ESP32-S3,
# xtensa-esp32s3-elf-g++; they are skipped if the compiler is not found. The
# checks that compare with the submitted engine need the git tag v1-submitted
# and are skipped without it.
set -euo pipefail
HERE=$(cd "$(dirname "$0")" && pwd)
ENGINE=${ENGINE:-$(cd "$HERE/.." && pwd)}
WORK=${WORK:-$HERE/build}

rm -rf "$WORK"; mkdir -p "$WORK/v1" "$WORK/v2delay" "$WORK/v2uniform" "$WORK/v2nofloor" "$WORK/out" "$WORK/out_nofloor"

# The submitted engine, from the tag.
if git -C "$ENGINE" rev-parse -q --verify 'refs/tags/v1-submitted^{commit}' >/dev/null 2>&1; then
    HAVE_V1=yes
    git -C "$ENGINE" archive v1-submitted | tar -x -C "$WORK/v1"
else
    HAVE_V1=no
    echo "No git tag v1-submitted in $ENGINE: the comparisons with the submitted engine are skipped."
    echo
fi

# A copy of the engine in which a slot that is taken from a sounding voice
# starts its new note one block later, as the submitted engine did; used only
# for check 2.
cp "$ENGINE"/*.h "$ENGINE"/*.cpp "$WORK/v2delay/"
python3 - "$WORK/v2delay/synth.h" <<'PY'
import sys, pathlib
p = pathlib.Path(sys.argv[1]); s = p.read_text()
old = """            fade(slot, voice_buffer.data());
            finished = finished || slot.fade_left == 0;"""
new = """            const bool was_over{slot.fade_left == 0};
            fade(slot, voice_buffer.data());
            finished = finished || was_over;"""
assert old in s
p.write_text(s.replace(old, new))
PY

# A copy of the plucked-string voice with uniform noise as the excitation, as
# it was first written; used only for the last line of check 7.
cp "$ENGINE"/*.h "$WORK/v2uniform/"
python3 - "$WORK/v2uniform/karplus_strong.h" <<'PY'
import sys, pathlib, re
p = pathlib.Path(sys.argv[1]); s = p.read_text()
new = "x = gain * static_cast<sample_t>(static_cast<int32_t>(noise)) * sample_t(1.0 / 2147483648.0);\n                "
s, n = re.subn(r"// Uniform in \[0, excite_left\).*?(?=--excite_left;)", new, s, flags=re.S)
assert n == 1
p.write_text(s)
PY

# A copy of the effects in which small values in the delay lines are not
# replaced by zero; used only for the comparison in check 10.
cp "$ENGINE"/*.h "$WORK/v2nofloor/"
python3 - "$WORK/v2nofloor/effect.h" <<'PY'
import sys, pathlib
p = pathlib.Path(sys.argv[1]); s = p.read_text()
old = "return std::abs(x) < effect_floor ? sample_t{0} : x;"
assert s.count(old) == 1
p.write_text(s.replace(old, "return x;"))
PY

# The three source files of the engine, of the submitted engine and of the copy for check 2.
SRC=("$ENGINE/adsr.cpp" "$ENGINE/oscillator.cpp" "$ENGINE/voice.cpp")
SRC_V1=(v1/adsr.cpp v1/oscillator.cpp v1/voice.cpp)
SRC_DELAY=(v2delay/adsr.cpp v2delay/oscillator.cpp v2delay/voice.cpp)
cd "$WORK"
for V in FMVoice SimpleVoice; do
    if [ $HAVE_V1 = yes ]; then
        g++ -std=c++17 -O2 -w -DV1 -DVOICE=$V -DSYNTH_N_VOICES=4 -Iv1 "$HERE/render.cpp" "${SRC_V1[@]}" -o render_v1_$V
        g++ -std=c++20 -O2 -DVOICE=$V -DSYNTH_N_VOICES=4 -Iv2delay "$HERE/render.cpp" "${SRC_DELAY[@]}" -o render_v2delay_$V
    fi
    for ENV in ADSR_LI ADSR_Ramp; do
        g++ -std=c++20 -O2 -DVOICE=$V -DENV=$ENV -DSYNTH_N_VOICES=4 -I"$ENGINE" "$HERE/render.cpp" "${SRC[@]}" -o render_v2_${V}_$ENV
    done
    for W in sine square triangle; do
        for SC in plain steal retrigger drop; do
            [ $HAVE_V1 = yes ] && ./render_v1_$V $SC $W out/v1_${V}_${SC}_$W.f32
            for ENV in ADSR_LI ADSR_Ramp; do ./render_v2_${V}_$ENV $SC $W out/v2_${ENV}_${V}_${SC}_$W.f32; done
        done
        [ $HAVE_V1 = yes ] && ./render_v2delay_$V steal $W out/v2delay_${V}_steal_$W.f32
    done
done

# Checks 1 to 4.
g++ -std=c++20 -O2 -I"$ENGINE" "$HERE/envelope_curve.cpp" "$ENGINE/adsr.cpp" -o envelope_curve
(cd out && ../envelope_curve)
python3 "$HERE/compare.py" "$WORK/out"

echo
echo "== 5. Cost of the two envelopes while the curve is moving (this computer, not the microcontrollers) =="
g++ -std=c++20 -O2 -fno-tree-vectorize -I"$ENGINE" "$HERE/envelope_cost.cpp" "$ENGINE/adsr.cpp" -o envelope_cost
./envelope_cost

echo
echo "== 6. Code generated for the target processors (-O2) =="
FLAGS="-O2 -fno-rtti -fno-exceptions -fno-threadsafe-statics -DSYNTH_N_VOICES=6 -w"
report() {  # prefix of the binutils, label, object file
    echo "  $2: vtables $("$1-nm" -C $3 | grep -c 'vtable for' || true), indirect calls $("$1-objdump" -d $3 | grep -cE '\s(blx\s+r[0-9]+|callx[0-9]+)' || true), double-precision library calls $("$1-nm" -u $3 | grep -cE '__aeabi_d|__(add|sub|mul|div)df3|__extendsfdf2|__truncdfsf2' || true), synth object $("$1-nm" -S $3 | awk '$4 == "synth" { print strtonum("0x" $2) }') bytes"
}
M4=(arm-none-eabi-g++ $FLAGS -mcpu=cortex-m4 -mfpu=fpv4-sp-d16 -mfloat-abi=hard -mthumb)
M7=(arm-none-eabi-g++ $FLAGS -mcpu=cortex-m7 -mfpu=fpv5-d16 -mfloat-abi=hard -mthumb)
if command -v arm-none-eabi-g++ >/dev/null; then HAVE_ARM=yes; else HAVE_ARM=no; fi
if [ $HAVE_ARM = yes ]; then
    # Largest stack frame of one function, from -fstack-usage, over the files of
    # the engine and the translation unit with the FM voice.
    frame() {  # dialect, include directory, main file, directory of the engine sources, name
        mkdir -p su_$5; rm -f su_$5/*.su
        for F in "$3" "$4/adsr.cpp" "$4/oscillator.cpp" "$4/voice.cpp"; do "${M4[@]}" -std=$1 -I"$2" -fstack-usage -c "$F" -o su_$5/$(basename "$F").o; done
        cat su_$5/*.su | awk -F'\t' '{ if ($2 + 0 > m) m = $2 + 0 } END { print m }'
    }
    if [ $HAVE_V1 = yes ]; then
        # The submitted engine uses M_PI, which is not ISO C++: it does not compile
        # with -std=c++17 for this target, only with the GNU dialect.
        if "${M4[@]}" -std=c++17 -Iv1 -c "$HERE/target_v1.cpp" -o /dev/null 2>/dev/null; then
            echo "  v1 compiles with -std=c++17 (strict ISO): yes"
        else
            echo "  v1 compiles with -std=c++17 (strict ISO): no"
        fi
        "${M4[@]}" -std=gnu++17 -Iv1 -c "$HERE/target_v1.cpp" -o target_v1.o
    fi
    "${M4[@]}" -std=c++20 -I"$ENGINE" -c "$HERE/target_v2.cpp" -o target_v2.o
    "${M7[@]}" -std=c++20 -I"$ENGINE" -c "$HERE/target_v2.cpp" -o target_v2_m7.o
    "${M4[@]}" -std=c++20 -I"$ENGINE" -c "$HERE/target_string.cpp" -o target_string_m4.o
    "${M7[@]}" -std=c++20 -I"$ENGINE" -c "$HERE/target_string.cpp" -o target_string_m7.o
    "${M4[@]}" -std=c++20 -I"$ENGINE" -c "$HERE/target_mixed.cpp" -o target_mixed_m4.o
    "${M7[@]}" -std=c++20 -I"$ENGINE" -c "$HERE/target_mixed.cpp" -o target_mixed_m7.o
    if [ $HAVE_V1 = yes ]; then
        echo "  Cortex-M4, largest stack frame of a function, bytes: v1 $(frame gnu++17 v1 "$HERE/target_v1.cpp" v1 v1), v2 $(frame c++20 "$ENGINE" "$HERE/target_v2.cpp" "$ENGINE" v2)"
        report arm-none-eabi "Cortex-M4, v1, FM voice           " target_v1.o
    else
        echo "  Cortex-M4, largest stack frame of a function, bytes: v2 $(frame c++20 "$ENGINE" "$HERE/target_v2.cpp" "$ENGINE" v2)"
    fi
    report arm-none-eabi "Cortex-M4, v2, FM voice           " target_v2.o
    report arm-none-eabi "Cortex-M7, v2, FM voice           " target_v2_m7.o
    report arm-none-eabi "Cortex-M4, v2, plucked-string voice" target_string_m4.o
    report arm-none-eabi "Cortex-M7, v2, plucked-string voice" target_string_m7.o
    report arm-none-eabi "Cortex-M4, v2, both in one Synth   " target_mixed_m4.o
    report arm-none-eabi "Cortex-M7, v2, both in one Synth   " target_mixed_m7.o
else
    echo "  arm-none-eabi-g++ not found, skipped"
fi
# The compiler for the ESP32-S3: on the PATH, or where ESP-IDF installs it.
XT=$(command -v xtensa-esp32s3-elf-g++ || ls "$HOME"/.espressif/tools/xtensa-esp-elf/*/xtensa-esp-elf/bin/xtensa-esp32s3-elf-g++ 2>/dev/null | tail -n 1 || true)
if [ -n "$XT" ]; then
    "$XT" $FLAGS -std=c++20 -I"$ENGINE" -c "$HERE/target_v2.cpp" -o target_v2_s3.o
    report "${XT%-g++}" "ESP32-S3,  v2, FM voice           " target_v2_s3.o
    "$XT" $FLAGS -std=c++20 -I"$ENGINE" -c "$HERE/target_string.cpp" -o target_string_s3.o
    report "${XT%-g++}" "ESP32-S3,  v2, plucked-string voice" target_string_s3.o
    "$XT" $FLAGS -std=c++20 -I"$ENGINE" -c "$HERE/target_mixed.cpp" -o target_mixed_s3.o
    report "${XT%-g++}" "ESP32-S3,  v2, both in one Synth   " target_mixed_s3.o
else
    echo "  xtensa-esp32s3-elf-g++ not found, skipped"
fi

# Checks 7 and 8.
echo
g++ -std=c++20 -O2 -DSYNTH_N_VOICES=1 -I"$ENGINE" "$HERE/string_voice.cpp" "${SRC[@]}" -o string_voice
g++ -std=c++20 -O2 -DSYNTH_N_VOICES=1 -Iv2uniform "$HERE/string_voice.cpp" "${SRC[@]}" -o string_voice_uniform
g++ -std=c++20 -O2 -DSTRING -DSYNTH_N_VOICES=4 -I"$ENGINE" "$HERE/render.cpp" "${SRC[@]}" -o render_string
for NOTE in 24 33 45 57 69 81 93 105 117; do
    ./string_voice note $NOTE 10 10 out/string_$NOTE.f32 > out/string_$NOTE.txt
done
./string_voice note 57 1.0 3 out/string_released_57.f32 > out/string_released_57.txt
./string_voice note 105 0.05 2 out/string_released_105.f32 > out/string_released_105.txt
./string_voice_uniform note 105 10 10 out/string_uniform_105.f32 > out/string_uniform_105.txt
./string_voice steal 64 out/string_steal.f32 > out/string_steal.txt
./string_voice steal 0 out/string_steal_ref.f32 > out/string_steal_ref.txt
for SC in plain retrigger drop held; do ./render_string $SC sine out/string_$SC.f32; done
python3 "$HERE/string_voice.py" "$WORK/out"

WARN="-Wall -Wextra -Wpedantic -Wconversion -Wdouble-promotion -Wshadow"
echo "  compiler warnings in karplus_strong.h ($WARN): $(g++ -std=c++20 -fsyntax-only $WARN -I"$ENGINE" "$HERE/string_voice.cpp" 2>&1 | grep -c 'karplus_strong\.h.*warning' || true)"
if [ $HAVE_V1 = yes ]; then
    echo "  files of the engine that differ from the submitted version or are new:"
    for N in $(cd "$ENGINE" && ls *.md *.cpp *.h | LC_ALL=C sort); do
        if [ ! -e "v1/$N" ]; then echo "    new      $N"; elif ! cmp -s "$ENGINE/$N" "v1/$N"; then echo "    changed  $N"; fi
    done
fi
echo "  lines in karplus_strong.h: $(wc -l < "$ENGINE/karplus_strong.h") in total, $(grep -cvE '^\s*(//.*)?$' "$ENGINE/karplus_strong.h") without comments and empty lines"

echo
echo "== 9. Two voice types in one Synth =="
for N in 4 1; do
    g++ -std=c++20 -O2 -DSYNTH_N_VOICES=$N -I"$ENGINE" "$HERE/mixed.cpp" "${SRC[@]}" -o mixed_$N
done
./mixed_4 out > out/mixed_4.txt
./mixed_1 out
python3 "$HERE/mixed.py" "$WORK/out"
sed 's/^/  /' out/mixed_4.txt
echo "  compiler warnings in synth.h ($WARN): $(g++ -std=c++20 -fsyntax-only $WARN -I"$ENGINE" "$HERE/target_mixed.cpp" 2>&1 | grep -c 'synth\.h:[0-9]*:[0-9]*: warning' || true)"

# Check 10.
echo
g++ -std=c++20 -O2 -DSYNTH_N_VOICES=4 -I"$ENGINE" "$HERE/effects.cpp" "${SRC[@]}" -o effects
g++ -std=c++20 -O2 -DSYNTH_N_VOICES=4 -Iv2nofloor "$HERE/effects.cpp" "${SRC[@]}" -o effects_nofloor
./effects render out;                 ./effects time > out/effects_time.txt
./effects_nofloor render out_nofloor; ./effects_nofloor time > out_nofloor/effects_time.txt
for I in 1 2 3 4 5 6 7 8; do ./effects tail >> out/effects_tail.txt; ./effects_nofloor tail >> out_nofloor/effects_tail.txt; done
python3 "$HERE/effects.py" "$WORK/out" "$WORK/out_nofloor"
size_of() {  # prefix of the binutils, object file, name of the object
    "$1-nm" -S $2 | awk -v name=$3 '$4 == name { print strtonum("0x" $2) }'
}
report_effects() {  # prefix of the binutils, label, object file
    echo "  $2: vtables $("$1-nm" -C $3 | grep -c 'vtable for' || true), indirect calls $("$1-objdump" -d $3 | grep -cE '\s(blx\s+r[0-9]+|callx[0-9]+)' || true), double-precision library calls $("$1-nm" -u $3 | grep -cE '__aeabi_d|__(add|sub|mul|div)df3|__extendsfdf2|__truncdfsf2' || true), bytes: synth $(size_of "$1" $3 synth), delay $(size_of "$1" $3 delay), reverb $(size_of "$1" $3 reverb)"
}
if [ $HAVE_ARM = yes ]; then
    "${M4[@]}" -std=c++20 -I"$ENGINE" -c "$HERE/target_effects.cpp" -o target_effects_m4.o
    "${M7[@]}" -std=c++20 -I"$ENGINE" -c "$HERE/target_effects.cpp" -o target_effects_m7.o
    report_effects arm-none-eabi "Cortex-M4, FM voice, delay and reverberator" target_effects_m4.o
    report_effects arm-none-eabi "Cortex-M7, FM voice, delay and reverberator" target_effects_m7.o
else
    echo "  arm-none-eabi-g++ not found, skipped"
fi
if [ -n "$XT" ]; then
    "$XT" $FLAGS -std=c++20 -I"$ENGINE" -c "$HERE/target_effects.cpp" -o target_effects_s3.o
    report_effects "${XT%-g++}" "ESP32-S3,  FM voice, delay and reverberator" target_effects_s3.o
else
    echo "  xtensa-esp32s3-elf-g++ not found, skipped"
fi
echo "  compiler warnings in effect.h and synth.h ($WARN): $(g++ -std=c++20 -fsyntax-only $WARN -DSYNTH_N_VOICES=4 -I"$ENGINE" "$HERE/effects.cpp" 2>&1 | grep -cE '(effect|synth)\.h:[0-9]*:[0-9]*: warning' || true)"
echo "  lines in effect.h: $(wc -l < "$ENGINE/effect.h") in total, $(grep -cvE '^\s*(//.*)?$' "$ENGINE/effect.h") without comments and empty lines"

echo
echo "== 11. The examples of the engine README =="
mkdir -p readme
LISTINGS=$(python3 "$HERE/readme.py" extract "$ENGINE/README.md" readme)
N=0; OK=0; OK_M4=0; WARNINGS=0
for L in $LISTINGS; do
    N=$((N + 1))
    if g++ -std=c++20 -O2 -Wall -Wextra -I"$ENGINE" -c readme/readme_$L.cpp -o readme/readme_$L.o 2> readme/readme_$L.log; then OK=$((OK + 1)); fi
    WARNINGS=$((WARNINGS + $(grep -c 'warning' readme/readme_$L.log || true)))
    if [ $HAVE_ARM = yes ] && "${M4[@]}" -std=c++20 -I"$ENGINE" -c readme/readme_$L.cpp -o readme/readme_${L}_m4.o 2>/dev/null; then OK_M4=$((OK_M4 + 1)); fi
done
if [ $HAVE_ARM = yes ]; then FOR_M4="$OK_M4 for the Cortex-M4"; else FOR_M4="Cortex-M4 skipped"; fi
echo "  C++ listings in the README: $N; compiled alone without errors: $OK for this computer (warnings with -Wall -Wextra: $WARNINGS), $FOR_M4"
: > out/readme_run.txt
for X in voice envelope effect; do
    g++ -std=c++20 -O2 -DSYNTH_N_VOICES=1 -DEXAMPLE_$(echo $X | tr a-z A-Z) -I"$ENGINE" -DLISTING="\"$WORK/readme/readme_$X.cpp\"" "$HERE/readme_run.cpp" "${SRC[@]}" -o readme_run_$X
    ./readme_run_$X out >> out/readme_run.txt
done
python3 "$HERE/readme.py" report "$WORK/out"
echo "  lines of the three examples without comments and empty lines: voice $(grep -cvE '^\s*(//.*)?$' readme/readme_voice.cpp), envelope $(grep -cvE '^\s*(//.*)?$' readme/readme_envelope.cpp), effect $(grep -cvE '^\s*(//.*)?$' readme/readme_effect.cpp)"
if [ $HAVE_ARM = yes ]; then
    "${M4[@]}" -std=c++20 -I"$ENGINE" -c "$ENGINE/oscillator.cpp" -o oscillator_m4.o
    "${M4[@]}" -std=c++20 -I"$ENGINE" -c "$ENGINE/adsr.cpp" -o adsr_m4.o
    total() { arm-none-eabi-nm -S -C $1 | awk -v pattern="$2" '$4 ~ pattern { n += strtonum("0x" $2) } END { print n }'; }
    echo "  static data on the Cortex-M4, bytes: tables of the oscillator $(total oscillator_m4.o '_table$'), tables for the envelope curves $(total adsr_m4.o '^exp_decay'), one shape of ADSR_LI $(arm-none-eabi-nm -S -C target_v2.o | awk '/carrier_shape/ { print strtonum("0x" $2) }')"
fi
echo "  an envelope that satisfies the Envelope concept, with a Shape of two values, in SimpleVoice: $(g++ -std=c++20 -fsyntax-only -I"$ENGINE" "$HERE/envelope_other_shape.cpp" 2>&1 | python3 "$HERE/readme.py" diagnose)"

echo
echo "== 12. What the compiler reports when a requirement is not met (g++ $(g++ -dumpversion)) =="
diag() {
    local out; out=$(g++ -std=c++20 -fsyntax-only -I"$ENGINE" "$HERE/diagnostics/$1.cpp" 2>&1 || true)
    local first; first=$(echo "$out" | grep -m1 'error' | sed -E "s#^.*/([a-z_]+\.(h|cpp)):([0-9]+):[0-9]+: error: #\1:\3: #" | cut -c1-110)
    local expr; expr=$(echo "$out" | grep -m1 'the required expression' | sed -E "s#^.*/([a-z_]+\.h):([0-9]+):[0-9]+: note: #\1:\2: #" || true)
    echo "  $2: ${first}${expr:+; $expr}"
}
diag no_level    "a voice without level()                          "
diag two_blocks  "a second voice type with another block length    "
diag other_block "an effect with another block length              "
diag no_process  "a type without process() passed as an effect     "
diag no_default  "a voice that needs an argument to be constructed "
diag no_level_second    "a voice without level() as the second voice type  "
echo "  the missing expression is named for it: $(g++ -std=c++20 -fsyntax-only -I"$ENGINE" "$HERE/diagnostics/no_level_second.cpp" 2>&1 | grep -c 'the required expression' || true) times"
diag block_not_constant "a voice whose block length is not a constant      "
# The alternative without the concept: a copy of the engine headers in which the voice types of Synth are plain template parameters.
mkdir -p noconcept && cp "$ENGINE"/*.h noconcept/ && sed -i -E 's/template <Voice V, Voice\.\.\. More>/template <typename V, typename... More>/' noconcept/synth.h
sed 's/int main() {}/int main() { synth.note_on(60, 100); }/' "$HERE/diagnostics/no_level.cpp" > noconcept/no_level_used.cpp
echo "  without the concept ($(grep -c 'template <typename V, typename... More>' noconcept/synth.h) declarations of synth.h changed in a copy), the voice without level(): $(g++ -std=c++20 -fsyntax-only -Inoconcept "$HERE/diagnostics/no_level.cpp" 2>&1 | grep -c 'error' || true) errors as long as note_on() is not used; with note_on() used: $(g++ -std=c++20 -fsyntax-only -Inoconcept noconcept/no_level_used.cpp 2>&1 | grep -m1 'error' | sed -E "s#^.*/([a-z_]+\.(h|cpp)):([0-9]+):[0-9]+: error: #\1:\3: #" | cut -c1-110)"
echo "  the missing expression is named for the type without process(): $(g++ -std=c++20 -fsyntax-only -I"$ENGINE" "$HERE/diagnostics/no_process.cpp" 2>&1 | grep -c 'the required expression' || true) times"

echo
echo "== 13. The C++ listings of the paper against the engine and its README =="
python3 "$HERE/paper_listings.py" "$HERE/paper_listings" "$ENGINE" "$HERE/paper_usage.cpp"
echo "  the usage file compiles: $(g++ -std=c++20 -fsyntax-only -I"$ENGINE" "$HERE/paper_usage.cpp" 2>&1 | grep -c 'error' | sed 's/^0$/yes/' || true) (for the Cortex-M4: $([ $HAVE_ARM = yes ] && (arm-none-eabi-g++ -std=c++20 -mcpu=cortex-m4 -mthumb -fsyntax-only -I"$ENGINE" "$HERE/paper_usage.cpp" 2>&1 | grep -c 'error' | sed 's/^0$/yes/' || true) || echo skipped))"

echo
echo "== 14. FM voice: pitch of a note of 440 Hz for a modulation index above 1 (ratio 1, default envelopes, modulator sustain 0.7) =="
RENDERS=()
if [ $HAVE_V1 = yes ]; then
    g++ -std=c++17 -O2 -w -DV1 -DSYNTH_N_VOICES=4 -Iv1 "$HERE/fm_pitch.cpp" "${SRC_V1[@]}" -o fm_pitch_v1
    for INDEX in 1 2 3; do
        ./fm_pitch_v1 $INDEX out/fm_pitch_submitted_$INDEX.f32; RENDERS+=(out/fm_pitch_submitted_$INDEX.f32)
    done
else
    echo "  submitted engine: no tag v1-submitted in this repository, skipped"
fi
g++ -std=c++20 -O2 -DSYNTH_N_VOICES=4 -I"$ENGINE" "$HERE/fm_pitch.cpp" "${SRC[@]}" -o fm_pitch_v2
for INDEX in 1 2 3; do
    ./fm_pitch_v2 $INDEX out/fm_pitch_present_$INDEX.f32; RENDERS+=(out/fm_pitch_present_$INDEX.f32)
done
python3 "$HERE/fm_pitch.py" "${RENDERS[@]}"
