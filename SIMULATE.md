# How to simulate the synth tracer

All the files needed to **simulate** `instr_tracer_synth` and produce a Spike-format
commit log are in this folder. The tracer is an *observer* — it needs a running
**Ara + CVA6** design around it (that part you provide; it is not bundled here).

```
rtl/    synthesizable tracer (scalar + vector + VRF shadow + addr FIFO)
sim/    log-file sink + attach module (+ scalar-only tap/bind alternative)
tb/     tb_ara_system_trace.sv   -- worked-example testbench (ara_system + memory + tracer)
test/   vtest.S, link.ld         -- a 20-line RVV sample program
        spike_golden.log         -- its Spike --log-commits golden (to diff against)
flist.f                          -- compile order
```

## What you must supply

- **Ara + CVA6 RTL** and its packages: `ara_pkg`, `ariane_pkg`, `rvv_pkg`, `riscv`
  (riscv_pkg), `cf_math_pkg`, plus `axi_to_mem`/`ara_system` (the tb uses them).
  Easiest: build inside an Ara checkout (https://github.com/pulp-platform/ara) so
  Bender already provides the full file list; then add `flist.f` after it.
- A SystemVerilog simulator: **VCS / QuestaSim / Verilator / Xcelium**.
- For the golden: a **Spike 1.1.x** with RVV-1.0 (`--log-commits`), and a RISC-V GCC.

## Two ways to wire the tracer in

| | File(s) | Path |
|---|---|---|
| **A. one-instance attach (scalar+vector)** | `sim/instr_tracer_synth_attach.sv` | define `ARA_TRACER_DUT` = full path to your `ara_system` instance, then instantiate the module once in your TB |
| **B. worked-example TB** | `tb/tb_ara_system_trace.sv` | instantiates `ara_system` + a behavioural memory + the tracer *inline*; top = `tb_ara_system_trace`. Adapt instance/signal names to your Ara |

## Steps (worked example, VCS-style)

```bash
# 0. Build the sample program + its Spike golden (already provided as test/spike_golden.log)
riscv64-unknown-elf-gcc -march=rv64gcv -mabi=lp64d -nostdlib -nostartfiles \
    -T test/link.ld test/vtest.S -o vtest.elf
spike --isa=rv64gcv_zfh --varch=vlen:4096,elen:64 -m0x80000000:0x10000000 \
    --log-commits --log=spike_golden.log vtest.elf      # ISS reference

# 1. Make a $readmemh image at the testbench memory width (AxiWideDataWidth = 32*NrLanes).
#    16-byte little-endian words for NrLanes=4:
riscv64-unknown-elf-objcopy -O binary --gap-fill 0 \
    --only-section=.text.init --only-section=.text --only-section=.data \
    --only-section=.tohost vtest.elf vtest.bin
python3 -c "d=open('vtest.bin','rb').read();W=16;d+=b'\x00'*((-len(d))%W);\
open('program.hex','w').write('\n'.join(d[i:i+W][::-1].hex() for i in range(0,len(d),W))+'\n')"

# 2. Analyze + elaborate WITH your Ara file list, then this flist.f, top = tb_ara_system_trace.
#    (Ara is compiled with +define+SYNTHESIS for some sims; re-enable the sink's logging by
#     `undef SYNTHESIS` right before the rtl/sim files, OR compile this package WITHOUT it.)
vlogan -sverilog -full64 -timescale=1ns/1ps <ara_defines> <ara_incdirs> \
    -f <ara_files.f> -f flist.f
vcs -full64 -top tb_ara_system_trace -o simv          # +TB-specific options

# 3. Run -> produces trace_hart_0_commit.synth.log in the run dir
./simv

# 4. Compare against the Spike golden (drop Spike's "core 0:" prefix + disasm lines,
#    keep the value lines, compare the v<vd>/x<rd>/mem tokens)
diff <(grep 'core   0: 3' spike_golden.log | sed 's/core   0: //') \
     trace_hart_0_commit.synth.log
```

## Config knobs that MUST match your Ara

- `NrLanes` (tracer param) = your `ara_system`'s NrLanes (XMRE on `gen_lanes[N]` if wrong).
- `VLEN` / `ara_pkg::VLEN` (the package reads it for the VRF layout).
- Spike `--varch=vlen:<VLEN>,elen:64` must match.
- The tap hierarchy names (`i_ariane`, `i_ara`, `gen_lanes[L].i_lane.vrf_*`,
  `i_dispatcher.*`) are upstream-Ara names; rename in `attach.sv` / the tb if yours differ.

## Coverage note

The current taps log scalar retirement + vector ops that **write a vector register**
(LMUL≤1, same-width EEW) + unit-stride loads byte-exact vs Spike. Vector **stores**,
**strided/indexed** memory, **widening / LMUL>1** destinations, and the vset/vstart/
vxsat CSR tokens need extra taps — see `ALL_SIGNALS.docx` §9 for the exact Ara nets.
