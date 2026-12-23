"""Names for the addresses EVOVIEW_STALL_STACK prints: stall_names.py <exe> <log>
(needs `nm` on the path; the exe must be the one that ran)."""
import bisect, os, re, subprocess, sys

exe, log = sys.argv[1:3]
syms = []
for l in subprocess.run(["nm", "-n", "-C", exe], capture_output=True, text=True, errors="replace").stdout.splitlines():
    p = l.split(" ", 2)
    if len(p) == 3 and p[1] in "tT" and p[0]:
        syms.append((int(p[0], 16), p[2]))
base = next((a for a, n in syms if n == "__ImageBase"), 0x140000000)
at = [a for a, _ in syms]
name = os.path.basename(exe).lower()

def named(m):
    if m[1].lower() != name:
        return m[0]
    a = base + int(m[2], 16)
    i = bisect.bisect_right(at, a) - 1
    return "%s" % re.sub(r"::h[0-9a-f]{16}$", "", syms[i][1]) if i >= 0 else m[0]

for l in open(log, errors="replace"):
    if l.startswith(("stall:", "hitch:")):
        head, _, rest = l.partition(" rsp ")
        out = re.sub(r"(\S+)\+([0-9a-f]+)", named, head)
        if rest:
            names = []
            for w in rest.split(": ", 1)[1].split():
                m = re.fullmatch(r"(\S+)\+([0-9a-f]+)", w)
                n = named(m) if m else w
                if not names or names[-1] != n:
                    names.append(n)
            out += ": " + " < ".join(names)
        print(out.rstrip()[:3000])
