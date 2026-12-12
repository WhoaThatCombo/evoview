"""Physics parity audit: which fields of a car's game data evoview ignores.

    python tools/parity.py dump  <exe> <content.kspkg> <car> <workdir>
    python tools/parity.py list  <workdir>
    python tools/parity.py run   <exe> <content.kspkg> <car> <workdir> [max]
    python tools/parity.py report <workdir>

dump: one headless pad test (EVOVIEW_RIG_PAD) with EVOVIEW_READ_DUMP, so the
workdir holds every file the car load read. list: each dumped file is decoded
against the game's schemas (I:/Projects/acevo_reverse/schemas, the message
picked by how well it fits the bytes) and every numeric leaf is listed with
its byte offset. run: each leaf is nudged in turn (EVOVIEW_PERTURB, load.rs)
and the pad test re-run; a field whose nudge changes no PAD number is one
evoview does not use (or not in anything the pad test exercises). report:
the result grouped by message, with the values.
"""
import json, os, re, subprocess, sys, struct

SCHEMAS = os.environ.get("PARITY_SCHEMAS", "I:/Projects/acevo_reverse/schemas")
SCALAR = {"float": 5, "double": 1, "int32": 0, "int64": 0, "uint32": 0, "uint64": 0, "sint32": 0,
          "sint64": 0, "bool": 0, "fixed32": 5, "fixed64": 1, "sfixed32": 5, "sfixed64": 1}


def parse_schemas():
    msgs, enums = {}, set()
    for fn in os.listdir(SCHEMAS):
        if not fn.endswith(".proto"):
            continue
        cur = None
        for line in open(os.path.join(SCHEMAS, fn), encoding="utf-8", errors="replace"):
            m = re.match(r"^message (\w+) \{", line)
            if m:
                cur = m.group(1)
                msgs.setdefault(cur, {})
                continue
            if line.startswith("}"):
                cur = None
                continue
            m = re.match(r"^\s+enum (\w+) \{", line)
            if m and cur:
                enums.add(cur + "." + m.group(1))
                enums.add(m.group(1))
                continue
            m = re.match(r"^enum (\w+) \{", line)
            if m:
                enums.add(m.group(1))
                continue
            m = re.match(r"^\s+(repeated\s+|optional\s+)?([\w.]+)\s+(\w+)\s*=\s*(\d+);", line)
            if m and cur:
                msgs[cur][int(m.group(4))] = ((m.group(1) or "").strip(), m.group(2), m.group(3))
    return msgs, enums


def varint(d, i):
    r = s = 0
    while True:
        if i >= len(d):
            raise ValueError("eof")
        b = d[i]
        i += 1
        r |= (b & 0x7F) << s
        if not b & 0x80:
            return r, i
        s += 7
        if s > 63:
            raise ValueError("long varint")


def walk(d, a, b):
    """(field, wiretype, value start, value end, varint value)"""
    i = a
    while i < b:
        k, i = varint(d, i)
        f, wt = k >> 3, k & 7
        if f == 0:
            raise ValueError("field 0")
        if wt == 0:
            s = i
            v, i = varint(d, i)
            yield f, 0, s, i, v
        elif wt == 1:
            yield f, 1, i, i + 8, None
            i += 8
        elif wt == 5:
            yield f, 5, i, i + 4, None
            i += 4
        elif wt == 2:
            n, i = varint(d, i)
            if i + n > b:
                raise ValueError("len")
            yield f, 2, i, i + n, None
            i += n
        else:
            raise ValueError("wt %d" % wt)
    if i != b:
        raise ValueError("overrun")


def resolve(t, owner, msgs, enums):
    if t in SCALAR:
        return "scalar"
    if t in enums or (owner + "." + t) in enums or t.split(".")[-1] in enums and t not in msgs:
        return "enum"
    if t == "string" or t == "bytes":
        return "string"
    if t in msgs:
        return "msg"
    if t.split(".")[-1] in msgs:
        return "msg"
    return "unknown"


def fit(d, a, b, name, msgs, enums, depth=0):
    """How well d[a:b] parses as message `name`: (matched, total)."""
    if depth > 6:
        return (0, 0)
    try:
        items = list(walk(d, a, b))
    except ValueError:
        return (0, 1)
    ok = tot = 0
    sch = msgs.get(name, {})
    for f, wt, s, e, v in items:
        tot += 1
        if f not in sch:
            continue
        lab, t, _ = sch[f]
        kind = resolve(t, name, msgs, enums)
        if kind == "scalar":
            want = SCALAR[t]
            if wt == want or (lab == "repeated" and wt == 2):
                ok += 1
        elif kind == "enum":
            ok += wt == 0 or (lab == "repeated" and wt == 2)
        elif kind == "string":
            ok += wt == 2
        elif kind == "msg" and wt == 2:
            sub = fit(d, s, e, t.split(".")[-1] if t not in msgs else t, msgs, enums, depth + 1)
            ok += 1 if sub[1] == 0 or sub[0] >= 0.8 * sub[1] else 0
    return (ok, tot)


def leaves(d, a, b, name, msgs, enums, path, out, depth=0):
    sch = msgs.get(name, {})
    for f, wt, s, e, v in walk(d, a, b):
        lab, t, fname = sch.get(f, ("", "?", "f%d" % f))
        p = "%s.%s" % (path, fname)
        kind = resolve(t, name, msgs, enums) if t != "?" else "unknown"
        if kind == "msg" and wt == 2 and depth < 8:
            sub = t if t in msgs else t.split(".")[-1]
            try:
                leaves(d, s, e, sub, msgs, enums, p, out, depth + 1)
            except ValueError:
                pass
        elif wt == 5 and kind in ("scalar", "unknown"):
            out.append((p, s, "f32", struct.unpack("<f", d[s:s + 4])[0]))
        elif wt == 1 and kind in ("scalar", "unknown"):
            out.append((p, s, "f64", struct.unpack("<d", d[s:s + 8])[0]))
        elif wt == 0 and e - s == 1 and kind in ("scalar", "enum", "unknown"):
            out.append((p, s, "varint", v))
        elif wt == 2 and kind == "scalar" and t == "float" and lab == "repeated":
            # packed floats (a curve inline): its first value stands for it
            if e - s >= 4:
                out.append((p + "[0]", s, "f32", struct.unpack("<f", d[s:s + 4])[0]))


def pad_cmd(exe, pkg, car, extra_env, timeout=240):
    env = {k: v for k, v in os.environ.items() if not k.startswith("EVOVIEW_")}
    env.update({"EVOVIEW_RIGCAR": "1", "EVOVIEW_RIG_PAD": "1"})
    env.update(extra_env)
    r = subprocess.run([exe, pkg, "--track", "imola", "--drive-car", car, "--drive-test", "1", "--no-sound"],
                       env=env, capture_output=True, text=True, errors="replace", timeout=timeout,
                       creationflags=0x00004000)  # BELOW_NORMAL_PRIORITY_CLASS
    lines = [l for l in r.stdout.splitlines() if l.startswith("PAD")]
    return lines, r.stderr


def numbers(lines):
    return [float(x) for l in lines for x in re.findall(r"-?\d+\.?\d*(?:e-?\d+)?", l)]


def main():
    cmd = sys.argv[1]
    if cmd == "dump":
        exe, pkg, car, wd = sys.argv[2:6]
        dd = os.path.join(wd, "dump")
        os.makedirs(dd, exist_ok=True)
        lines, _ = pad_cmd(exe, pkg, car, {"EVOVIEW_READ_DUMP": dd})
        open(os.path.join(wd, "base.txt"), "w").write("\n".join(lines))
        print("\n".join(lines))
        print(len(os.listdir(dd)), "files dumped")
    elif cmd == "list":
        wd = sys.argv[2]
        msgs, enums = parse_schemas()
        dd = os.path.join(wd, "dump")
        out = []
        for fn in sorted(os.listdir(dd)):
            low = fn.lower()
            if any(low.endswith(x) for x in (".texture", ".texturemips", ".mesh", ".png", ".dds", ".bank", ".scene", ".actor")):
                continue
            d = open(os.path.join(dd, fn), "rb").read()
            if len(d) < 4 or len(d) > 2_000_000:
                continue
            best = None
            for name in msgs:
                ok, tot = fit(d, 0, len(d), name, msgs, enums)
                if tot and ok >= 0.9 * tot:
                    sc = (ok, -len(msgs[name]))
                    if best is None or sc > best[0]:
                        best = (sc, name)
            if not best:
                continue
            name = best[1]
            ls = []
            try:
                leaves(d, 0, len(d), name, msgs, enums, name, ls)
            except ValueError:
                pass
            key = fn.replace("#", "\\")
            for p, off, kind, val in ls:
                out.append({"file": key, "msg": name, "path": p, "off": off, "kind": kind, "val": val})
            print("%-70s %-28s %d leaves" % (key[-70:], name, len(ls)))
        json.dump(out, open(os.path.join(wd, "fields.json"), "w"), indent=0)
        print(len(out), "fields")
    elif cmd == "run":
        exe, pkg, car, wd = sys.argv[2:6]
        mx = int(sys.argv[6]) if len(sys.argv) > 6 else 10 ** 9
        fields = json.load(open(os.path.join(wd, "fields.json")))
        resp = os.path.join(wd, "results.jsonl")
        done = set()
        if os.path.exists(resp):
            for l in open(resp):
                r = json.loads(l)
                done.add((r["file"], r["off"]))
        base, _ = pad_cmd(exe, pkg, car, {})
        base2, _ = pad_cmd(exe, pkg, car, {})
        if numbers(base) != numbers(base2):
            print("NOT DETERMINISTIC - comparisons would be noise")
            for a, b in zip(base, base2):
                if a != b:
                    print(" ", a, "\n ", b)
            return
        bn = numbers(base)
        n = 0
        with open(resp, "a") as f:
            for fld in fields:
                if (fld["file"], fld["off"]) in done:
                    continue
                if n >= mx:
                    break
                n += 1
                spec = "%s@%d:%s" % (fld["file"], fld["off"], fld["kind"])
                try:
                    lines, err = pad_cmd(exe, pkg, car, {"EVOVIEW_PERTURB": spec})
                except subprocess.TimeoutExpired:
                    lines, err = [], "timeout"
                hit = "perturb:" in err
                nn = numbers(lines)
                changed = (nn != bn)
                delta = ""
                if changed and len(nn) == len(bn):
                    diffs = [(i, a, b) for i, (a, b) in enumerate(zip(bn, nn)) if a != b]
                    delta = "%d numbers, e.g. %s" % (len(diffs), diffs[:3])
                elif changed:
                    delta = "output shape changed (%d lines)" % len(lines)
                r = dict(fld, applied=hit, changed=changed, delta=delta)
                f.write(json.dumps(r) + "\n")
                f.flush()
                print("%s %-60s %s" % ("USED  " if changed else ("unused" if hit else "notapp"), fld["path"][-60:], delta[:80]))
    elif cmd == "report":
        wd = sys.argv[2]
        rs = [json.loads(l) for l in open(os.path.join(wd, "results.jsonl"))]
        by = {}
        for r in rs:
            by.setdefault(r["msg"], []).append(r)
        for m, lst in sorted(by.items()):
            used = sum(r["changed"] for r in lst)
            print("\n== %s (%s): %d/%d fields change the pad test" % (m, lst[0]["file"].split("\\")[-1], used, len(lst)))
            for r in lst:
                if not r["changed"]:
                    tag = "unused" if r["applied"] else "NOT APPLIED"
                    print("   %-11s %-64s = %s" % (tag, r["path"], r["val"]))


if __name__ == "__main__":
    main()
