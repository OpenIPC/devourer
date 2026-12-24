#!/usr/bin/env python3
"""Run a devourer program on an RTL8822CE without an IOMMU.

    sudo pcie_direct_run.py run     0000:03:00.0 --out DIR -- PROGRAM ARGS...
    sudo pcie_direct_run.py restore 0000:03:00.0
    pcie_direct_run.py check 0000:03:00.0              # changes nothing

Nothing confines the chip's DMA in this mode (PcieTransport.h, Config::direct),
so the order here matters: the memory page first, then the kernel driver off,
bus mastering off and the card switched off, the program; afterwards the card
stopped and switched off again, the kernel driver bound, and only when that has
set its own rings the page given back, if nothing wrote to it since. A bus reset
is the last resort: it can leave this card off the bus until the machine
restarts. `run` puts itself in a systemd unit with a time limit, whose
ExecStopPost is `restore`: a crash, a kill, a hang or a lost ssh session ends
the same way. If the reset fails too or bus mastering cannot be seen to be off,
the page is kept and the driver left off: restart the machine. systemd does not
let the machine sleep during a run. A desktop that tries to may hang until the run ends
(Steam's did): turn its automatic sleep off for long ones. Needs systemd and
cgroup v2. PROGRAM runs in /, so give its files as full paths. DIR gets
out.ndjson and err.txt, the program's output.
"""
import argparse, ctypes, fcntl, hashlib, json, mmap, os, signal, struct, subprocess, sys, time

PCI = "/sys/bus/pci/devices/"
HUGE = 2 << 20
PAGE_DIR = "/dev/hugepages/"
PAGE = PAGE_DIR + "devourer-dma"
POOL = "/proc/sys/vm/nr_hugepages"
STATE = "/run/devourer-direct.json"
UNIT = "devourer-direct"
CGROUP = f"/sys/fs/cgroup/system.slice/{UNIT}.service"
IDS = {("0x10ec", "0xc822")}


def rd(p):
    with open(p) as f:
        return f.read().strip()


def wr(p, v):
    with open(p, "w") as f:
        f.write(v)


def log(*a):
    try:
        print(time.strftime("%H:%M:%S"), *a, flush=True)
    except OSError:  # the terminal is gone: restoring goes on
        pass


def save(st):
    """STATE in one step: a kill leaves the old or the new one."""
    with open(STATE + ".new", "w") as f:
        json.dump(st, f)
        f.flush()
        os.fsync(f.fileno())
    os.rename(STATE + ".new", STATE)


def bus_reset(d):
    """A bus reset, not whichever method the kernel would try first. The last
    resort: on one Steam Deck it left the card off the bus until a restart twice
    in 1685 resets, while 10000 of the same rounds without one passed."""
    wr(d + "/reset_method", "bus")
    wr(d + "/reset", "1")


# rtw88's switch-off sequence for PCIe (HalJaguar3.cpp, kPwrOff8822cPcie):
# register, mask, value; None waits for the bit to clear
POWER_OFF = ((0x0093, 0x08, 0), (0x001F, 0xFF, 0), (0x00EF, 0xFF, 0), (0x1045, 0x10, 0),
             (0x0049, 0x02, 0), (0x0006, 0x01, 1), (0x0002, 0x02, 0), (0x0005, 0x02, 2),
             (0x0005, 0x02, None), (0x0067, 0x20, 0), (0x0081, 0xC0, 0), (0x0090, 0x02, 0),
             (0x0092, 0xFF, 0x20), (0x0093, 0xFF, 0x04), (0x0005, 0x04, 4))
RING_BASES = (0x308, 0x310, 0x318, 0x320, 0x328, 0x330, 0x338, 0x340, 0x1320)
RING_LENGTHS = (0x380, 0x382, 0x384, 0x386, 0x388, 0x38A, 0x38C, 0x1328)


def quiesce(d, wipe=False):
    """Stop the card and switch it off over its registers, bus mastering first.
    Its ring addresses survive that. wipe=True clears them, for a card that no
    kernel driver gets next; before one they stay in the page, since zero is
    somebody's memory. Returns what is wrong, or None once the MAC is seen to
    have no power."""
    def wait(ok, secs=0.1):
        end = time.monotonic() + secs
        while not ok():
            if time.monotonic() > end:
                return False
            time.sleep(0.0001)
        return True

    fd = os.open(d + "/config", os.O_RDWR)
    try:  # memory decoding on, INTx allowed again
        cmd = struct.unpack("<H", os.pread(fd, 2, 4))[0]
        if cmd == 0xFFFF:
            return "the card does not answer"
        os.pwrite(fd, struct.pack("<H", cmd & ~0x400 | 2), 4)
    finally:
        os.close(fd)
    fd = os.open(d + "/resource2", os.O_RDWR | os.O_SYNC)
    try:
        m = mmap.mmap(fd, 65536)
    finally:
        os.close(fd)
    r8 = (ctypes.c_uint8 * 65536).from_buffer(m)
    r16 = (ctypes.c_uint16 * 32768).from_buffer(m)
    r32 = (ctypes.c_uint32 * 16384).from_buffer(m)
    try:
        if r32[0xF0 >> 2] == 0xFFFFFFFF:
            return "the card does not answer"
        if r8[0x100] != 0xEA:  # its MAC has power
            r32[0x608 >> 2] = 0  # RCR: no more frames
            # pause the RX DMA while it can still finish: after a kill bus
            # mastering is on, and CR=0 during a write took the link down
            r32[0x284 >> 2] |= 1 << 18
            wait(lambda: r32[0x284 >> 2] & 1 << 17, 0.01)
        if master(d, off=True):
            return "bus mastering is not known to be off"
        if r8[0x100] != 0xEA:
            r16[0x100 >> 1] = 0  # CR
        for reg, mask, val in POWER_OFF:
            if val is None:
                wait(lambda: not r8[reg] & mask)
            else:
                r8[reg] = r8[reg] & ~mask & 0xFF | val
        if not wait(lambda: r8[0x100] == 0xEA):
            return f"it is still on, CR 0x{r8[0x100]:02x}"
        if not wipe:
            return None
        for reg in RING_LENGTHS:
            r16[reg >> 1] = 0
        for reg in RING_BASES:
            r32[reg >> 2] = 0
            r32[(reg >> 2) + 1] = 0
        left = [hex(x) for x in RING_BASES if r32[x >> 2] or r32[(x >> 2) + 1]]
        left += [hex(x) for x in RING_LENGTHS if r16[x >> 1] & 0xFFF]
        return "not wiped: " + " ".join(left) if left else None
    finally:
        del r8, r16, r32
        m.close()


def page_sum():
    with open(PAGE, "rb") as f, mmap.mmap(f.fileno(), HUGE, prot=mmap.PROT_READ) as m:
        return hashlib.sha256(m).hexdigest()


def driver(d):
    return os.path.basename(os.path.realpath(d + "/driver")) if os.path.exists(d + "/driver") else None


def master(d, off=False):
    """The bus master bit; off=True clears it first."""
    try:
        fd = os.open(d + "/config", os.O_RDWR if off else os.O_RDONLY)
        try:
            cmd = struct.unpack("<H", os.pread(fd, 2, 4))[0]
            if off and cmd != 0xFFFF:
                os.pwrite(fd, struct.pack("<H", cmd & ~4), 4)
                cmd = struct.unpack("<H", os.pread(fd, 2, 4))[0]
            return cmd == 0xFFFF or bool(cmd & 4)
        finally:
            os.close(fd)
    except (OSError, struct.error):
        return True  # gone = not known to be off


def aspm(d, put=None):
    """The link's power saving bits (LNKCTL[1:0]), which the transport clears."""
    fd = os.open(d + "/config", os.O_RDWR if put is not None else os.O_RDONLY)
    try:
        cap = os.pread(fd, 1, 0x34)[0]
        for _ in range(48):
            if cap < 0x40:
                return None
            ident, nxt = os.pread(fd, 2, cap)
            if ident == 0x10:
                v = struct.unpack("<H", os.pread(fd, 2, cap + 0x10))[0]
                if put is not None:
                    os.pwrite(fd, struct.pack("<H", v & ~3 | put), cap + 0x10)
                return v & 3
            cap = nxt
    finally:
        os.close(fd)


def phys(addr):
    with open("/proc/self/pagemap", "rb", 0) as f:
        f.seek(addr // 4096 * 8)
        e = struct.unpack("<Q", f.read(8))[0]
    return (e & ((1 << 55) - 1)) * 4096 if e >> 63 else 0


def find_page(limit_mb):
    """One huge page below 4 GiB, as the file PAGE. Pages above are held until
    one turns up, then given back."""
    before = int(rd(POOL))
    held, found = [], None
    try:
        for i in range(limit_mb // 2):
            free = next(int(l.split()[1]) for l in open("/proc/meminfo") if l.startswith("MemFree"))
            if free < 1 << 19:
                log("less than 512 MiB free, stopping the search")
                break
            wr(POOL, str(int(rd(POOL)) + 1))
            name = f"{PAGE_DIR}devourer-try.{i}"
            fd = os.open(name, os.O_CREAT | os.O_EXCL | os.O_RDWR, 0o600)
            held.append(name)
            try:
                os.ftruncate(fd, HUGE)
                m = mmap.mmap(fd, HUGE)  # fails if the pool did not grow
            except OSError as e:
                log("no more huge pages:", e)
                break
            finally:
                os.close(fd)
            m[0] = 0
            c = ctypes.c_char.from_buffer(m)
            pa = phys(ctypes.addressof(c))
            del c
            m.close()
            if pa and pa + HUGE <= 1 << 32:
                found = name
                break
        if found:
            os.rename(found, PAGE)
            held.remove(found)
            log(f"huge page at 0x{pa:x} after {len(held) + 1}")
    finally:
        for n in held:
            os.unlink(n)
        wr(POOL, str(before + (1 if found else 0)))
    if not found:
        sys.exit("no huge page below 4 GiB found")
    return


def check(d, need_net=True):
    ok = True
    ids = (rd(d + "/vendor"), rd(d + "/device"))
    nets = os.listdir(d + "/net") if os.path.isdir(d + "/net") else []
    log("device", ids, "driver", driver(d), "net", nets)
    if ids not in IDS:
        log("NOT an RTL8822CE")
        ok = False
    if "bus" not in rd(d + "/reset_method"):
        log("no bus reset")
        ok = False
    if os.path.exists(d + "/iommu_group"):
        log("there is an IOMMU: use vfio-pci (tests/pcie_vfio_bind.sh)")
        ok = False
    if not os.path.exists("/sys/fs/cgroup/cgroup.controllers"):
        log("no cgroup v2: the end of the program could not be seen")
        ok = False
    # where a physical address is not what the card has to be given
    if os.path.exists("/sys/hypervisor/type") and rd("/sys/hypervisor/type") == "xen":
        log("Xen: not possible here")
        ok = False
    # Linux drops the flag `sme` where encryption is off (PcieTransport.cpp,
    # plain_memory)
    flags = next((l.split() for l in rd("/proc/cpuinfo").split("\n") if l.startswith("flags")), [])
    if not flags or any(x in ("sme", "tdx_guest", "hypervisor") for x in flags):
        log("memory encryption may be active, or this is a virtual machine: not possible here")
        ok = False
    # every function on this bus goes through the reset with it
    bus = os.path.basename(d).rsplit(":", 1)[0]
    same = [x for x in os.listdir(PCI) if x.startswith(bus + ":")]
    if len(same) != 1:
        log("shares its bus with", same)
        ok = False
    routes = json.loads(subprocess.run(["ip", "-j", "route", "show", "default"], capture_output=True, text=True).stdout or "[]")
    other = [r["dev"] for r in routes if r["dev"] not in nets]
    log("other default routes:", other or "NONE")
    if need_net and not other:
        log("the only network is this card: plug in the ethernet first")
        ok = False
    return ok, nets


def program_gone(own_unit):
    """True once nothing of the run is left but this process. On a stop systemd
    starts ExecStopPost when the unit's first process has ended, while the
    program may still be shutting the card down."""
    for i in range(100):
        try:
            with open(CGROUP + "/cgroup.procs") as f:
                pids = {int(x) for x in f.read().split()}
        except FileNotFoundError:
            pids = set()
        if own_unit and os.getpid() not in pids:
            log("this is not the cgroup of", UNIT)
            return False
        pids.discard(os.getpid())
        if not pids:
            return True
        if i >= 50:  # it had 5 s
            for pid in pids:
                try:
                    os.kill(pid, signal.SIGKILL)
                except ProcessLookupError:
                    pass
        time.sleep(0.1)
    log("still running:", *sorted(pids))
    return False


def restore(bdf):
    with open("/run/devourer-direct.lock", "w") as f:
        fcntl.flock(f, fcntl.LOCK_EX)  # one at a time
        return restore_locked(bdf)


def restore_locked(bdf):
    d = PCI + bdf
    st = json.load(open(STATE)) if os.path.exists(STATE) else {}
    if not st:
        log("nothing to restore")
        return 0
    if st["bdf"] != bdf:
        log("the run to restore was on", st["bdf"], "- nothing done")
        return 1
    # systemd sets SERVICE_RESULT for ExecStopPost. By hand, only once the unit
    # has ended
    post = "SERVICE_RESULT" in os.environ
    if not post:
        p = subprocess.run(["systemctl", "show", "-p", "ActiveState", "--value", UNIT], capture_output=True, text=True)
        if p.returncode or p.stdout.strip() not in ("inactive", "failed"):
            log("the run has not ended:", p.stdout.strip() or p.stderr.strip(), "- systemctl stop", UNIT)
            return 1
    if not program_gone(post):
        log("page kept, driver not bound. Try restore again, or restart the machine.")
        return 1
    for n in os.listdir(PAGE_DIR):  # a search that was cut off
        if n.startswith("devourer-try."):
            os.unlink(PAGE_DIR + n)
    if st.get("late"):
        log("the card wrote to the page after it was stopped: page kept. Restart the machine.")
        return 1
    if "aspm" not in st:  # the card was not touched yet
        if os.path.exists(PAGE):
            os.unlink(PAGE)
        wr(POOL, str(st["pool"]))
        os.unlink(STATE)
        log("the card was not touched, memory given back")
        return 0
    drv = driver(d)
    if drv is not None and drv != st["driver"]:
        log("the card has the driver", drv, "and not", st["driver"], "- page kept, nothing done. Restart the machine.")
        return 1
    if drv is None:
        try:  # an earlier restore may have let the port sleep again
            wr(d + "/power/control", "on")
            wr(d + "/d3cold_allowed", "0")
            why = quiesce(d, wipe=st["driver"] is None)
        except (OSError, ValueError, struct.error) as e:
            why = e
        master(d, off=True)
        time.sleep(0.01)  # for what was on its way
        if why and not st.get("started"):
            log("the card was not used, no reset, though:", why)
        elif why and st.get("reset"):
            log("the card does not switch off:", why, "- and a bus reset was tried already. Page kept, driver not bound. Restart the machine.")
            return 1
        elif why:
            log("switching the card off did not work:", why, "- trying a bus reset, once")
            st["reset"] = True
            save(st)
            try:
                bus_reset(d)
            except OSError as e:
                # its rings may still point into the page, and the kernel driver
                # turns bus mastering on before it sets its own
                log("RESET FAILED:", e, "- page kept, driver not bound. Restart the machine.")
                return 1
        on = master(d, off=True)
        if on:
            log("THE CARD IS GONE, OR ITS BUS MASTERING STAYS ON: page kept, driver not bound. Restart the machine.")
            return 1
        log("bus mastering off, card", "switched off" if not why else "reset" if st.get("started") else "not used")
        if st["aspm"] is not None:
            aspm(d, st["aspm"])
        try:
            wr(d + "/enable", "0")
        except OSError as e:
            log("enable 0:", e)
        wr(d + "/power/control", st["power"])
        wr(d + "/d3cold_allowed", st["d3cold"])
        wr(d + "/reset_method", st["reset_method"])
        if "sum" not in st and os.path.exists(PAGE):  # a second restore compares with the first one's
            st["sum"] = page_sum()
            save(st)

    def written():
        if "sum" not in st or not os.path.exists(PAGE) or page_sum() == st["sum"]:
            return False
        save(st | {"late": True})
        log("THE CARD WROTE TO THE PAGE AFTER IT WAS STOPPED: page kept. Restart the machine.")
        return True

    def free_page():
        if os.path.exists(PAGE):
            os.unlink(PAGE)
        wr(POOL, str(st["pool"]))

    wr(d + "/driver_override", "\n")
    if drv is None and st["driver"] is None:
        log("the card had no driver before either")
        free_page()
        os.unlink(STATE)
        return 0
    if drv is None:
        wr("/sys/bus/pci/drivers_probe", bdf)
    for _ in range(100):
        if driver(d) and (not st["nets"] or os.path.isdir(d + "/net") and os.listdir(d + "/net")):
            break
        time.sleep(0.1)
    log("driver", driver(d), "net", os.listdir(d + "/net") if os.path.isdir(d + "/net") else None)
    if driver(d) is None or st["nets"] and not (os.path.isdir(d + "/net") and os.listdir(d + "/net")):
        if not written():
            log("the kernel driver or its network did not come back. Page kept.", "Restart the machine." if st.get("reset") else "Try restore again, or restart the machine.")
        return 1
    if written():  # the kernel driver has set its own rings by now
        return 1
    free_page()
    os.unlink(STATE)
    return 0


def inner(a):
    d = PCI + a.bdf
    ok, nets = check(d, not a.offline)
    if not ok:
        return 1
    if os.path.exists(STATE):
        log("an earlier run was not restored")
        return 1
    if os.path.exists(PAGE):  # before STATE is written: restore would free it
        log(PAGE, "exists and nothing says whose it is, the card may still write to it: restart the machine")
        return 1
    if not os.path.ismount(PAGE_DIR):
        log("no hugetlbfs at", PAGE_DIR)
        return 1
    st = {"bdf": a.bdf, "pool": int(rd(POOL))}
    save(st)  # before the search: a kill in it leaves pages behind
    find_page(a.search_mb)
    st |= {"driver": driver(d), "reset_method": rd(d + "/reset_method"), "power": rd(d + "/power/control"), "d3cold": rd(d + "/d3cold_allowed"), "nets": nets, "aspm": aspm(d)}
    save(st)
    wr(d + "/driver_override", "devourer-direct")  # nothing else binds meanwhile
    if driver(d):
        wr(d + "/driver/unbind", a.bdf)
    wr(d + "/power/control", "on")
    wr(d + "/d3cold_allowed", "0")
    wr(d + "/enable", "1")
    why = quiesce(d, wipe=True)
    if why:
        log("not starting:", why)
        return 1
    log("kernel driver off, card switched off, starting", " ".join(a.cmd))
    env = dict(os.environ, DEVOURER_PCIE_DIRECT="1", DEVOURER_PCIE_BDF=a.bdf)
    st["started"] = True
    save(st)
    with open(a.out + "/out.ndjson", "a") as o, open(a.out + "/err.txt", "ab") as e:
        p = subprocess.run(["timeout", "-k", "3", str(a.secs)] + a.cmd, env=env, stdout=o,
                           stderr=e, stdin=subprocess.DEVNULL)
    log("exit", p.returncode, "(124 = its time was up)")
    return 0 if p.returncode in (0, 124) else p.returncode


def main():
    p = argparse.ArgumentParser()
    p.add_argument("what", choices=["check", "run", "inner", "restore"])
    p.add_argument("bdf", nargs="?")
    p.add_argument("--out", default=".")
    p.add_argument("--secs", type=int, default=20)
    # the kernel hands out the memory above 4 GiB first: after a fresh start all of
    # that may have to be held for a second before a low page comes
    p.add_argument("--search-mb", type=int, default=65536)
    p.add_argument("--offline", action="store_true", help="this card may be the only network")
    argv, cmd = sys.argv[1:], []
    if "--" in argv:
        i = argv.index("--")
        argv, cmd = argv[:i], argv[i + 1:]
    a = p.parse_args(argv)
    a.cmd = cmd
    if a.what == "check":
        return 0 if check(PCI + a.bdf)[0] else 1
    if os.geteuid() != 0:
        sys.exit("run as root")
    if a.what == "restore":
        return restore(a.bdf)
    if a.what == "inner":
        return inner(a)
    if not a.cmd:
        sys.exit("no program given: -- PROGRAM ARGS")
    if "/" in a.cmd[0]:  # the unit starts in /
        a.cmd[0] = os.path.abspath(a.cmd[0])
    me, a.out = os.path.realpath(__file__), os.path.realpath(a.out)
    if any(c in me for c in '%"\\$'):
        sys.exit(f"systemd would misread the path {me}")
    os.makedirs(a.out, exist_ok=True)
    envs = [f"--setenv={k}={v}" for k, v in os.environ.items() if k.startswith("DEVOURER_")]
    argv = ["systemd-run", "--unit=" + UNIT, "--collect", "--wait", "--pipe", "--quiet",
            "-p", f"RuntimeMaxSec={a.secs + 60}", "-p", "TimeoutStopSec=300", "-p", "KillMode=control-group",
            "-p", f'ExecStopPost=/usr/bin/python3 -B "{me}" restore {a.bdf}', *envs,
            "systemd-inhibit", "--what=sleep:idle:handle-lid-switch:handle-power-key:handle-suspend-key", "--who=devourer", "--why=PCIe experiment",
            "/usr/bin/python3", "-B", me, "inner", a.bdf, "--out", a.out, "--secs", str(a.secs),
            "--search-mb", str(a.search_mb)] + (["--offline"] if a.offline else []) + ["--"] + a.cmd
    i = argv.index("systemd-inhibit")
    argv = argv[:i] + [x.replace("$", "$$") for x in argv[i:]]  # systemd expands variables in these
    try:
        rc = subprocess.run(argv).returncode
    except KeyboardInterrupt:
        log("stopping")
        subprocess.run(["systemctl", "stop", UNIT])
        rc = 130
    if os.path.exists(STATE):
        log("NOT RESTORED, see above")
        return 1
    log("restored")
    return rc


sys.exit(main())
