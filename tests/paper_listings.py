#!/usr/bin/env python3
"""Compares the C++ listings of the paper with the sources.

  paper_listings.py <directory of the listings> <engine> <usage.cpp>

The directory holds one file per listing, as it is printed in the paper. Every
listing is cut into pieces at its empty lines. A piece counts as found if,
after comments and all white space are removed, it occurs in the headers of the
engine, in a C++ listing of its README, or in <usage.cpp>, which is compiled by
run.sh. Line breaks and comments of a listing may therefore differ from the
source, its code may not.
"""
import os
import re
import sys

listings, engine, usage = sys.argv[1:4]

# The listings in the order of the paper; a file that is not named here comes after them.
ORDER = ["envelope", "ramp", "voice", "mixed", "effect", "fmvoice", "lowpass"]

def squeeze(code):
    code = re.sub(r"//[^\n]*", "", code)
    return re.sub(r"\s+", "", code)

headers = "".join(open(f"{engine}/{h}").read() for h in
                  ("constants.h", "utils.h", "oscillator.h", "adsr.h", "voice.h", "karplus_strong.h", "effect.h", "synth.h"))
readme = "".join(re.findall(r"```cpp\n(.*?)```", open(f"{engine}/README.md").read(), flags=re.S))
sources = {"engine": squeeze(headers), "README": squeeze(readme), "usage file": squeeze(open(usage).read())}

names = sorted((f[:-4] for f in os.listdir(listings) if f.endswith(".cpp")),
               key=lambda n: (ORDER.index(n) if n in ORDER else len(ORDER), n))
total = missing = 0
for name in names:
    code = open(f"{listings}/{name}.cpp").read()
    pieces = [p for p in re.split(r"\n\s*\n", code) if squeeze(p)]
    where = {}
    for p in pieces:
        hit = next((k for k, v in sources.items() if squeeze(p) in v), None)
        where[hit] = where.get(hit, 0) + 1
        if hit is None:
            print(f"    NOT FOUND in {name}: {p.strip().splitlines()[0]}")
    total += len(pieces); missing += where.get(None, 0)
    found = ", ".join(f"{n} in the {k}" for k, n in where.items() if k)
    print(f"  {name + '.cpp':14s} {len(code.splitlines()):3d} lines, {len(pieces):2d} pieces: {found}")
print(f"  pieces not found in any source: {missing} of {total}")

def lines_of(struct):
    s = open(f"{engine}/voice.h").read()
    i = s.index(f"struct {struct} "); j = s.index("\n};", i); h = s.rfind("template", 0, i)
    return sum(1 for l in s[h:j + 3].split("\n") if l.strip() and not l.strip().startswith("//"))
print(f"  lines in voice.h without comments and empty lines: FMVoice {lines_of('FMVoice')}, SimpleVoice {lines_of('SimpleVoice')}")
