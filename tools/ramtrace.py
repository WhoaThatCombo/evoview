"""Name the call stacks of a `--features ram-trace` run (perf.rs ramtrace).

    python tools/ramtrace.py <bench log> <evoview.exe | map> [stamp] [--min MB]

Groups the RAMTRACE lines of one stamp (default "frame 100") by call stack
and prints each group's size with its frames named from the executable's
own symbols (nm; build with cargo build --release --features ram-trace).
"""
import bisect, re, sys

def load_map(path):
    """Symbols by address: `nm -n` over the executable (GNU toolchain), or a
    GNU ld map / nm listing saved to a file."""
    if path.lower().endswith(".exe"):
        import subprocess
        text = subprocess.run(["nm", "-n", "--defined-only", path], capture_output=True, text=True).stdout
    else:
        text = open(path, errors="replace").read()
    syms = []
    for line in text.splitlines():
        m = re.match(r"\s*(?:0x)?([0-9a-f]{16})\s+(?:[A-Za-z]\s+)?(\S+)\s*$", line)
        if m:
            syms.append((int(m.group(1), 16), m.group(2)))
    syms.sort()
    return syms, 0

def demangle(s):
    s = re.sub(r"^_ZN", "", s)
    out, i = [], 0
    while i < len(s) and s[i].isdigit():
        j = i
        while s[j].isdigit():
            j += 1
        n = int(s[i:j])
        out.append(s[j:j + n])
        i = j + n
    name = "::".join(out) if out else s
    name = re.sub(r"::h[0-9a-f]{16}$", "", name)
    for a, b in (("$LT$", "<"), ("$GT$", ">"), ("$u20$", " "), ("$C$", ","), ("..", "::"), ("$RF$", "&"), ("$LP$", "("), ("$RP$", ")"), ("$u7b$", "{"), ("$u7d$", "}")):
        name = name.replace(a, b)
    return name

def short(x):
    """A v0-mangled Rust name as its path identifiers."""
    if not x.startswith("_R"):
        return x
    ids = re.findall(r"(?<![0-9A-Za-z])(\d+)([A-Za-z_][A-Za-z_0-9]*)", x)
    out = []
    for n, w in ids:
        w = w[:int(n)]
        if w not in ("evoview", "std", "core", "alloc") and len(w) > 1:
            out.append(w)
    return "::".join(out[:4]) or x[:60]

def main():
    args = [a for a in sys.argv[1:] if not a.startswith("--")]
    log, mp = args[0], args[1]
    stamp = args[2] if len(args) > 2 else "frame 100"
    min_mb = float(sys.argv[sys.argv.index("--min") + 1]) if "--min" in sys.argv else 8
    syms, image = load_map(mp)
    addrs = [a for a, _ in syms]
    # the map's addresses include the preferred image base
    pref = 0x140000000
    def name(rva):
        i = bisect.bisect_right(addrs, pref + rva) - 1
        return demangle(syms[i][1]) if i >= 0 else hex(rva)
    groups, on = {}, False
    for line in open(log, errors="replace"):
        if line.startswith("RAMTRACE " + stamp + ":"):
            on, groups = True, {}
            print(line.strip())
            continue
        if on and line.startswith("RAMTRACE "):
            p = line.split()
            if not p[1].isdigit():
                on = False
                continue
            g = groups.setdefault(tuple(p[3:]), [0, 0])
            g[0] += int(p[1])
            g[1] += 1
        elif on and not line.startswith("RAMTRACE"):
            on = False
    skip = ("alloc::", "core::", "std::", "__rust", "__rdl", "__rg_", "hashbrown::", "_ZN5alloc", "RtlUserThreadStart", "BaseThreadInitThunk")
    for frames, (size, n) in sorted(groups.items(), key=lambda g: -g[1][0]):
        if size < min_mb * 1048576:
            continue
        names = [name(int(f, 16)) for f in frames]
        shown = [short(x) for x in names if not x.startswith(skip) and "5alloc" not in x[:60] and "hashbrown" not in x[:60]][:6]
        print(f"{size / 1048576:9.1f} MB x{n:<4} " + "  <  ".join(shown))

main()
