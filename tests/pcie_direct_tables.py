#!/usr/bin/env python3
"""pcie_direct_run.py has copies of three C++ tables: the RTL8822CE's power-off
sequence (src/jaguar3/HalJaguar3.cpp) and the ring registers (src/PcieDma88xx.cpp).
Fails if a copy is not what the C++ says. Needs no card and no root."""
import ast
import os
import re
import sys

HERE = os.path.dirname(os.path.abspath(__file__))


def source(path):
    with open(os.path.join(HERE, "..", "src", path), encoding="utf-8") as f:
        return re.sub(r"/\*.*?\*/|//[^\n]*", "", f.read(), flags=re.S)


def number(text):
    """A mask or value: 0x.., decimal, B(n), or B(n)s with |, cast or not."""
    whole = text
    text = re.sub(r"static_cast<uint8_t>\((.*)\)$", r"\1", text.strip())
    out = 0
    for part in text.split("|"):
        bit = re.fullmatch(r"B\((\d+)\)", part.strip())
        try:
            out |= 1 << int(bit[1]) if bit else int(part, 0)
        except ValueError:
            sys.exit(f"FAIL: {whole!r} is not written as this test reads it")
    return out


def power_off():
    body = re.search(r"kPwrOff8822cPcie\[\] = \{(.*?)\n\};", source("jaguar3/HalJaguar3.cpp"), re.S)[1]
    rows = re.findall(r"\{(\w+), PC_(\w+), (.+?), ([^,]+?)\}", body)
    if len(rows) != body.count("PC_") or rows[-1][1] != "END":
        sys.exit("FAIL: kPwrOff8822cPcie is not written as this test reads it")
    out = []
    for reg, cmd, mask, val in rows[:-1]:
        val = number(val)
        if cmd == "POLL" and val:
            sys.exit("FAIL: a poll for ones, which the script cannot do")
        out.append((int(reg, 0), number(mask), None if cmd == "POLL" else val))
    return tuple(out)


def rings():
    """The base and length registers of every ring, as kQ has them, and RX's."""
    text = source("PcieDma88xx.cpp")
    at = {n: int(v, 16) for n, v in re.findall(r"\b(RTK_PCI_\w+)\s*=\s*(0x\w+);", text)}
    body = re.search(r"kQ\[PcieDma88xx::Q_MAX\] = \{(.*?)\n\};", text, re.S)[1]
    rows = [r.split(",") for r in re.findall(r"\{([^{}]+)\}", body)]
    names = {n for n in at if re.search(r"XBD_(DESA|NUM)_", n)}
    used = {f.strip() for r in rows for f in r[1:3]} - {"0"} | {n for n in names if "_RXBD_" in n}
    if any(len(r) != 4 for r in rows) or used != names:
        sys.exit("FAIL: the ring registers are not written as this test reads them")
    return [{at[n] for n in used if kind in n} for kind in ("_DESA_", "_NUM_")]


def script():
    """The script's constants, read without running it."""
    with open(os.path.join(HERE, "pcie_direct_run.py"), encoding="utf-8") as f:
        return {n.targets[0].id: ast.literal_eval(n.value) for n in ast.parse(f.read()).body
                if isinstance(n, ast.Assign) and getattr(n.targets[0], "id", None) in
                ("POWER_OFF", "RING_BASES", "RING_LENGTHS")}


run = script()
bases, lengths = rings()
bad = 0
for name, want, got in (("POWER_OFF", power_off(), run["POWER_OFF"]),
                        ("RING_BASES", bases, set(run["RING_BASES"])),
                        ("RING_LENGTHS", lengths, set(run["RING_LENGTHS"]))):
    if not want or want != got:
        bad = 1
        print(f"FAIL {name}: C++ {want}, the script {got}")
print("FAILED" if bad else "ok")
sys.exit(bad)
