"""Speed of fixed-point against software floating point on Cortex-M cores without FPU.

Measurement behind the "Measured comparison" section of gnss-coordinate-handling.md. It compiles
mcu_speed_bench.c with the Arm GNU toolchain for Cortex-M0 and Cortex-M3 (soft-float ABI,
newlib-nano), runs every kernel in the Unicorn emulator and reports executed instructions,
modelled cycles and flash size.

Requirements: an Arm GNU toolchain (arm-none-eabi-gcc), `pip install unicorn capstone`.
Usage: `python mcu_speed_bench.py --toolchain <folder containing the toolchain> [--build <dir>]`

Cycles are modelled, not measured on silicon: each executed instruction is charged the cost given
in the Arm technical reference manuals, with these assumptions:
  - Cortex-M0: single-cycle multiplier; taken branch 3, BL 4, load/store 2, PUSH/POP 1+N.
  - Cortex-M3: pipeline refill of 2 cycles on a taken branch; UMULL/SMULL 4 (documented 3-5);
    UDIV/SDIV 7 (documented 2-12); load/store 2.
Flash wait states, interrupts and memory effects are not modelled.
"""

import argparse
import math
import random
import shutil
import struct
import subprocess
import tempfile
from pathlib import Path

from capstone import CS_ARCH_ARM, CS_MODE_MCLASS, CS_MODE_THUMB, Cs
from unicorn import UC_ARCH_ARM, UC_HOOK_CODE, UC_MODE_MCLASS, UC_MODE_THUMB, Uc
from unicorn import arm_const as ac

SRC = Path(__file__).resolve().parent / "mcu_speed_bench.c"
LOW_SIZE = 0x100000
RAM, RAM_SIZE = 0x20000000, 0x10000
ARGS, STACK, STOP = RAM + 0x1000, RAM + 0xE000, RAM + 0xF000
REGS = (ac.UC_ARM_REG_R0, ac.UC_ARM_REG_R1, ac.UC_ARM_REG_R2, ac.UC_ARM_REG_R3)
M32 = 0xFFFFFFFF

# WGS84 and the Q formats of mcu_speed_bench.c
A = 6378137.0
F = 1 / 298.257223563
E2 = F * (2 - F)
UR = 1e-7 * math.pi / 180
S0, S1N, S1E, S2E = 23, 35, 29, 30
LAT0, LON0 = 456200000, 92800000

CC = {"eq", "ne", "cs", "hs", "cc", "lo", "mi", "pl", "vs", "vc", "hi", "ls", "ge", "lt", "gt", "le"}


def nregs(op):
    return op[op.find("{") + 1 : op.find("}")].count(",") + 1


def model_m0(mn, op):
    """(cycles, extra cycles if the branch is taken) for a Cortex-M0 instruction."""
    if mn == "b":
        return 3, 0
    if mn[0] == "b" and mn[1:] in CC:
        return 1, 2
    if mn == "bl":
        return 4, 0
    if mn in ("bx", "blx"):
        return 3, 0
    if mn == "push":
        return 1 + nregs(op), 0
    if mn == "pop":
        return 1 + nregs(op) + (3 if "pc" in op else 0), 0
    if mn.startswith(("ldm", "stm")):
        return 1 + nregs(op), 0
    if mn.startswith(("ldr", "str")):
        return 2, 0
    if mn in ("mov", "add") and op.startswith("pc"):
        return 3, 0
    return 1, 0


def model_m3(mn, op, refill=2):
    """(cycles, extra cycles if the branch is taken) for a Cortex-M3 instruction."""
    if mn == "b" or mn in ("bl", "bx", "blx"):
        return 1 + refill, 0
    if (mn[0] == "b" and mn[1:] in CC) or mn in ("cbz", "cbnz"):
        return 1, refill
    if mn in ("tbb", "tbh"):
        return 2 + refill, 0
    if mn in ("push", "pop") or mn.startswith(("ldm", "stm")):
        return 1 + nregs(op) + (refill if "pc" in op and not mn.startswith(("push", "stm")) else 0), 0
    if mn.startswith(("ldrd", "strd")):
        return 3, 0
    if mn.startswith(("ldr", "str")):
        return 2, 0
    if mn.startswith(("umull", "smull")):
        return 4, 0
    if mn.startswith(("umlal", "smlal")):
        return 5, 0
    if mn.startswith(("udiv", "sdiv")):
        return 7, 0
    if mn.startswith(("mla", "mls")):
        return 2, 0
    return 1, 0


class Target:
    """An ELF image loaded in an emulated Cortex-M, with instruction and cycle counting."""

    def __init__(self, elf, symbols, cpu):
        m0 = cpu == "cortex-m0"
        self.model = model_m0 if m0 else model_m3
        self.sym = symbols
        self.cs = Cs(CS_ARCH_ARM, CS_MODE_THUMB | CS_MODE_MCLASS)
        self.cache = {}
        self.uc = Uc(UC_ARCH_ARM, UC_MODE_THUMB | UC_MODE_MCLASS)
        self.uc.ctl_set_cpu_model(ac.UC_CPU_ARM_CORTEX_M0 if m0 else ac.UC_CPU_ARM_CORTEX_M3)
        self.uc.mem_map(0, LOW_SIZE)
        self.uc.mem_map(RAM, RAM_SIZE)
        data = Path(elf).read_bytes()
        phoff = struct.unpack_from("<I", data, 28)[0]
        phentsize, phnum = struct.unpack_from("<HH", data, 42)
        for i in range(phnum):
            p_type, offset, vaddr, _, filesz, _ = struct.unpack_from("<6I", data, phoff + i * phentsize)
            if p_type == 1 and filesz:
                assert vaddr + filesz <= LOW_SIZE, "segment outside the mapped region"
                self.uc.mem_write(vaddr, data[offset : offset + filesz])
        self.uc.hook_add(UC_HOOK_CODE, self._hook)
        self.instr = self.cycles = 0
        self.pending = None

    def _hook(self, uc, address, size, _user):
        if self.pending is not None and address != self.pending[0]:
            self.cycles += self.pending[1]
        info = self.cache.get(address)
        if info is None:
            insn = next(self.cs.disasm(bytes(uc.mem_read(address, size)), address), None)
            info = self.model(insn.mnemonic.split(".")[0], insn.op_str) if insn else (1, 0)
            self.cache[address] = info
        self.instr += 1
        self.cycles += info[0]
        self.pending = (address + size, info[1]) if info[1] else None

    def write(self, address, data):
        self.uc.mem_write(address, data)

    def call(self, name, regs=(), stack=b""):
        """Run a function; return (r0, r1, instructions, cycles)."""
        sp = STACK - ((len(stack) + 7) & ~7)
        if stack:
            self.uc.mem_write(sp, stack)
        for reg, value in zip(REGS, regs):
            self.uc.reg_write(reg, value & M32)
        self.uc.reg_write(ac.UC_ARM_REG_SP, sp)
        self.uc.reg_write(ac.UC_ARM_REG_LR, STOP | 1)
        self.instr = self.cycles = 0
        self.pending = None
        self.uc.emu_start(self.sym[name] | 1, STOP, count=1000000)
        assert self.uc.reg_read(ac.UC_ARM_REG_PC) & ~1 == STOP, f"{name} did not return"
        return self.uc.reg_read(REGS[0]), self.uc.reg_read(REGS[1]), self.instr, self.cycles


class Toolchain:
    def __init__(self, folder):
        exe = None
        if folder:
            hits = sorted(Path(folder).rglob("arm-none-eabi-gcc*"))
            exe = next((str(h) for h in hits if h.stem == "arm-none-eabi-gcc"), None)
        exe = exe or shutil.which("arm-none-eabi-gcc")
        if not exe:
            raise SystemExit("arm-none-eabi-gcc not found: pass --toolchain")
        self.gcc = exe
        self.prefix = exe[: exe.rindex("gcc")]

    def tool(self, name):
        return self.prefix + name + (".exe" if self.gcc.endswith(".exe") else "")

    def version(self):
        return subprocess.run([self.gcc, "--version"], capture_output=True, text=True, check=True).stdout.splitlines()[0]

    def build(self, out, cpu, opt, entry, gc):
        cmd = [self.gcc, f"-mcpu={cpu}", "-mthumb", "-mfloat-abi=soft", opt, "-std=c11", "-ffunction-sections",
               "-fdata-sections", "-nostartfiles", "--specs=nano.specs", "--specs=nosys.specs",
               f"-Wl,--entry={entry}", str(SRC), "-lm", "-o", str(out)]  # fmt: skip
        if gc:
            cmd.insert(-4, "-Wl,--gc-sections")
        subprocess.run(cmd, check=True, capture_output=True, text=True)

    def symbols(self, elf):
        out = subprocess.run([self.tool("nm"), str(elf)], capture_output=True, text=True, check=True).stdout
        return {parts[2]: int(parts[0], 16) for parts in (line.split() for line in out.splitlines()) if len(parts) == 3}

    def flash_size(self, elf):
        out = subprocess.run([self.tool("size"), str(elf)], capture_output=True, text=True, check=True).stdout
        text, data = out.splitlines()[1].split()[:2]
        return int(text) + int(data)


def coefficients(out_per_metre):
    """Scale factors and Taylor terms at the origin latitude, in output units per 1e-7 degree."""
    phi = LAT0 * UR
    s, c = math.sin(phi), math.cos(phi)
    w2 = 1 - E2 * s * s
    m, n = A * (1 - E2) / w2**1.5, A / math.sqrt(w2)
    m1 = 3 * A * (1 - E2) * E2 * s * c / w2**2.5
    k = out_per_metre
    return m * UR * k, m1 * UR * UR * k, n * c * UR * k, -m * s * UR * UR * k, -0.5 * (m1 * s + m * c) * UR**3 * k


def reference_mm(a, b):
    kn0, kn1, ke0, ke1, ke2 = coefficients(1000.0)
    d = ((a[0] - LAT0) + (b[0] - LAT0)) >> 1
    return math.hypot((b[0] - a[0]) * (kn0 + kn1 * d), (b[1] - a[1]) * (ke0 + (ke1 + ke2 * d) * d))


def f2u(x):
    return struct.unpack("<I", struct.pack("<f", x))[0]


def u2f(x):
    return struct.unpack("<f", struct.pack("<I", x & M32))[0]


def d2u(x):
    lo, hi = struct.unpack("<II", struct.pack("<d", x))
    return lo, hi


def u2d(lo, hi):
    return struct.unpack("<d", struct.pack("<II", lo & M32, hi & M32))[0]


def s64(lo, hi):
    v = (hi << 32) | lo
    return v - (1 << 64) if v >> 63 else v


def split64(v):
    return v & M32, (v >> 32) & M32


class Stat:
    def __init__(self):
        self.cycles, self.instr = [], []

    def add(self, result):
        self.instr.append(result[2])
        self.cycles.append(result[3])

    def cells(self):
        n = len(self.cycles)
        return f"{sum(self.cycles) / n:.0f} | {max(self.cycles)} | {sum(self.instr) / n:.0f}"


def measure(t):
    """Run every kernel on the target; return {row label: Stat}."""
    rng = random.Random(5)
    kn0, kn1, ke0, ke1, ke2 = coefficients(16000.0)
    fx = [round(kn0 * 2**S0), round(kn1 * 2 ** (S0 + S1N)), round(ke0 * 2**S0), round(ke1 * 2 ** (S0 + S1E)),
          round(ke2 * 2 ** (S0 + S1E + S2E))]  # fmt: skip
    assert all(-(2**31) <= v < 2**31 for v in fx), "fixed-point constant does not fit int32"
    fl = coefficients(1000.0)
    f_fx, f_f32, f_f64, pa, pb, g_fx, g_f32 = (ARGS + o for o in (0, 0x40, 0x80, 0x100, 0x110, 0x140, 0x160))
    t.write(f_fx, struct.pack("<6i", LAT0, *fx))
    t.write(f_f32, struct.pack("<i5f", LAT0, *fl))
    t.write(f_f64, struct.pack("<i4x5d", LAT0, *fl))

    def point():
        return LAT0 + rng.randint(-225000, 225000), LON0 + rng.randint(-320000, 320000)

    sets = {"5 km": [(point(), point()) for _ in range(150)], "5 m": []}
    for _ in range(150):
        p, theta = point(), rng.uniform(0, 2 * math.pi)
        sets["5 m"].append((p, (p[0] + round(450 * math.cos(theta)), p[1] + round(643 * math.sin(theta)))))

    rows = {}
    for label, pairs in sets.items():
        stats = {k: Stat() for k in ("dist_fx", "dist_fx_bitwise", "dist_f32", "dist_f64", "dist2_fx", "dist2_f32")}
        for a, b in pairs:
            t.write(pa, struct.pack("<2i", *a))
            t.write(pb, struct.pack("<2i", *b))
            ref = reference_mm(a, b)
            r = t.call("dist_fx", (f_fx, pa, pb))
            assert abs(r[0] / 16 - ref) < 0.2, ("dist_fx", r[0] / 16, ref)
            stats["dist_fx"].add(r)
            r2 = t.call("dist_fx_bitwise", (f_fx, pa, pb))
            assert r2[0] == r[0], "the two integer square roots disagree"
            stats["dist_fx_bitwise"].add(r2)
            r = t.call("dist_f32", (f_f32, pa, pb))
            assert abs(u2f(r[0]) - ref) < 1e-5 * ref + 0.01, ("dist_f32", u2f(r[0]), ref)
            stats["dist_f32"].add(r)
            r = t.call("dist_f64", (f_f64, pa, pb))
            assert abs(u2d(r[0], r[1]) - ref) < 1e-9 * ref + 1e-6, ("dist_f64", u2d(r[0], r[1]), ref)
            stats["dist_f64"].add(r)
            stats["dist2_fx"].add(t.call("dist2_fx", (f_fx, pa, pb)))
            stats["dist2_f32"].add(t.call("dist2_f32", (f_f32, pa, pb)))
        names = {"dist_fx": "Distance, fixed-point, split square root", "dist_fx_bitwise": "Distance, fixed-point, bit-by-bit square root",
                 "dist_f32": "Distance, float", "dist_f64": "Distance, double",
                 "dist2_fx": "Squared distance, fixed-point", "dist2_f32": "Squared distance, float"}  # fmt: skip
        for key, stat in stats.items():
            rows[f"{names[key]} ({label})"] = stat

    # Gate: side of a fix
    ga, gd = (LAT0 + 100, LON0 + 200), (1200, -900)
    t.write(g_fx, struct.pack("<4i", *ga, *gd))
    t.write(g_f32, struct.pack("<2i2f", *ga, *gd))
    s_fx, s_f32 = Stat(), Stat()
    for _ in range(150):
        p = (ga[0] + 600 + rng.randint(-1000, 1000), ga[1] - 450 + rng.randint(-1000, 1000))
        t.write(pa, struct.pack("<2i", *p))
        exact = gd[1] * (p[0] - ga[0]) - gd[0] * (p[1] - ga[1])
        r = t.call("side_fx", (g_fx, pa))
        assert s64(r[0], r[1]) == exact, "side_fx is not exact"
        s_fx.add(r)
        r = t.call("side_f32", (g_f32, pa))
        assert abs(u2f(r[0]) - exact) <= 1e-5 * abs(exact) + 1.0, ("side_f32", u2f(r[0]), exact)
        s_f32.add(r)
    rows["Gate side test, fixed-point"] = s_fx
    rows["Gate side test, float"] = s_f32

    # Gate: crossing time
    c_fx, c_f32 = Stat(), Stat()
    for _ in range(150):
        o1, o2, dt = rng.randint(1, 2000000), -rng.randint(1, 2000000), 100000
        r = t.call("cross_time_fx", (*split64(o1), *split64(o2)), struct.pack("<i", dt))
        assert r[0] == (o1 * dt) // (o1 - o2), "cross_time_fx"
        c_fx.add(r)
        r = t.call("cross_time_f32", (f2u(float(o1)), f2u(float(o2)), f2u(float(dt))))
        assert abs(u2f(r[0]) - o1 * dt / (o1 - o2)) < 1.0, "cross_time_f32"
        c_f32.add(r)
    rows["Crossing time, fixed-point (64-bit divide)"] = c_fx
    rows["Crossing time, float"] = c_f32

    # Integer square roots and library primitives
    prim = {k: Stat() for k in ("isqrt64_split", "isqrt64_bitwise", "lmul", "fmul", "fadd", "fdiv", "fsqrt", "dmul", "dadd")}
    edge = [0, 1, 2, 3, 4, 2**32 - 1, 2**32, 2**32 + 1, 2**62 - 1, 2**62, 2**64 - 1, (2**32 - 1) ** 2, (2**32 - 1) ** 2 - 1]
    for x in edge + [rng.getrandbits(rng.randint(1, 64)) for _ in range(400)]:
        for name in ("isqrt64_split", "isqrt64_bitwise"):
            r = t.call(name, split64(x))
            assert r[0] == math.isqrt(x), (name, x, r[0])
            prim[name].add(r)
    for _ in range(150):
        a, b = rng.uniform(-1e4, 1e4), rng.uniform(-1e4, 1e4)
        prim["fmul"].add(t.call("prim_fmul", (f2u(a), f2u(b))))
        prim["fadd"].add(t.call("prim_fadd", (f2u(a), f2u(b))))
        prim["fdiv"].add(t.call("prim_fdiv", (f2u(a), f2u(b))))
        prim["fsqrt"].add(t.call("prim_fsqrt", (f2u(abs(a)),)))
        prim["dmul"].add(t.call("prim_dmul", (*d2u(a), *d2u(b))))
        prim["dadd"].add(t.call("prim_dadd", (*d2u(a), *d2u(b))))
        prim["lmul"].add(t.call("prim_lmul", (rng.randint(-(2**31), 2**31 - 1), rng.randint(-(2**31), 2**31 - 1))))
    names = {"isqrt64_split": "64-bit integer square root, split", "isqrt64_bitwise": "64-bit integer square root, bit-by-bit",
             "lmul": "32 x 32 -> 64 multiply", "fmul": "float multiply", "fadd": "float add", "fdiv": "float divide",
             "fsqrt": "float square root (sqrtf)", "dmul": "double multiply", "dadd": "double add"}  # fmt: skip
    for key, stat in prim.items():
        rows[names[key]] = stat
    return rows


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--toolchain", help="folder containing arm-none-eabi-gcc (default: PATH)")
    parser.add_argument("--build", help="folder for build outputs (default: a temporary folder)")
    args = parser.parse_args()
    tc = Toolchain(args.toolchain)
    build = Path(args.build) if args.build else Path(tempfile.mkdtemp(prefix="mcu_speed_bench_"))
    build.mkdir(parents=True, exist_ok=True)
    print(f"Toolchain: {tc.version()}\n")

    for cpu in ("cortex-m0", "cortex-m3"):
        for opt in ("-O2", "-Os"):
            elf = build / f"bench_{cpu}_{opt[1:]}.elf"
            tc.build(elf, cpu, opt, "dist_fx", gc=False)
            rows = measure(Target(elf, tc.symbols(elf), cpu))
            print(f"\n## {cpu}, {opt}: modelled cycles and executed instructions per call\n")
            print("| Kernel | Mean cycles | Max cycles | Mean instructions |")
            print("| --- | --- | --- | --- |")
            for label, stat in rows.items():
                print(f"| {label} | {stat.cells()} |")

    print("\n## Flash size of each kernel with everything it pulls from the libraries, in bytes (-Os)\n")
    kernels = [("dist_fx", "Distance, fixed-point, split square root"), ("dist_fx_bitwise", "Distance, fixed-point, bit-by-bit square root"),
               ("dist_f32", "Distance, float"), ("dist_f64", "Distance, double"),
               ("side_fx", "Gate side test, fixed-point"), ("side_f32", "Gate side test, float")]  # fmt: skip
    print("| Kernel | cortex-m0 | cortex-m3 |")
    print("| --- | --- | --- |")
    for fn, label in kernels:
        sizes = []
        for cpu in ("cortex-m0", "cortex-m3"):
            elf = build / f"size_{fn}_{cpu}.elf"
            tc.build(elf, cpu, "-Os", fn, gc=True)
            sizes.append(str(tc.flash_size(elf)))
        print(f"| {label} | " + " | ".join(sizes) + " |")


if __name__ == "__main__":
    main()
