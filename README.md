# instr_tracer_synth — synthesizable RVV commit-log tracer for Ara + CVA6

A **synthesizable** instruction tracer that reproduces Spike's
`--log-commits` output for the [PULP **Ara**](https://github.com/pulp-platform/ara)
vector unit + **CVA6** core — both **scalar** and **vector (RVV 1.0)** retirement.
It taps the core's commit stage and Ara's per-lane VRF write port, de-shuffles the
striped vector result, and writes `trace_hart_<id>_commit.synth.log` in the exact
Spike byte-for-byte format, so you can diff a hardware run against a Spike golden.

Unlike the upstream simulation tracer, the *capture + pack* path here is
synthesizable RTL (`rtl/`); only the file-writing sink and the testbench attach
glue (`sim/`) are simulation-only.

---

## Folder layout

```
instr_tracer_synth/
├── README.md
├── flist.f                              # compile order (compile AFTER Ara pkgs)
├── rtl/                                 # SYNTHESIZABLE
│   ├── instr_tracer_synth_pkg.sv        # shared types (commit_log_beat_t, ...)
│   ├── instr_tracer_addr_fifo.sv        # small helper FIFO
│   ├── instr_tracer_synth_vrf_shadow.sv # VRF shadow + de-shuffle
│   ├── instr_tracer_synth.sv            # scalar capture + pack
│   └── instr_tracer_synth_vec.sv        # vector capture + pack
└── sim/                                 # SIMULATION-ONLY
    ├── instr_tracer_synth_sink.sv       # consumes the beats, writes the .log
    ├── instr_tracer_synth_attach.sv     # << ONE-instance attach (recommended)
    ├── instr_tracer_synth_tap.sv        # scalar tracer+sink wrapper (for bind)
    └── instr_tracer_synth_bind.sv       # `bind ariane` (scalar-only alternative)
```

---

## Dependencies (provided by your Ara build)

These come from the Ara/CVA6 sources you compile *before* this package — they are
**not** included here:

| Package | Used for |
|---|---|
| `ara_pkg` | `VLEN`, `NrVRFBanksPerLane`, `shuffle_index`, `is_load`, ... |
| `ariane_pkg` | `NR_COMMIT_PORTS`, `scoreboard_entry_t`, `data_align` |
| `rvv_pkg` | `vew_e`, `vlmul_e` |
| `riscv` (riscv_pkg) | `XLEN`, `PLEN`, `priv_lvl_t`, `spikeCommitLog` |
| `cf_math_pkg` | `idx_width` |

Tested config: **NrLanes = 4, VLEN = 4096** (Ara `default`). Other lane counts /
VLEN work but the VRF write-port layout (`NrBanks`, in-bank address slice) is
config-derived — validate the hierarchical taps against your build.

---

## Integrate in 3 steps

### 1. Add the sources
Add `flist.f` to your compile (after the Ara packages). With Bender, add a
target/group; with a raw `vlogan`/`xrun`/`vsim`, pass `-f flist.f` from this dir.

> Re-enable the sink's `$fwrite` logging if you build the rest of the design with
> `+define+SYNTHESIS` (the sink is `` `ifndef SYNTHESIS ``): `` `undef SYNTHESIS ``
> right before this package, in the same compilation unit.

### 2. Point it at your DUT
Define the **full, absolute hierarchical path** (from the testbench *root* module)
of your `ara_system` instance, before `instr_tracer_synth_attach.sv` is compiled:

```
+define+ARA_TRACER_DUT=my_tb.i_dut
```

> ⚠️ It **must** be absolute (e.g. `tb_top.i_dut`), **not** a bare `i_dut`: the
> reference is resolved from *inside* the attach module, where the DUT instance is
> not in scope. (Validated end-to-end with `+define+ARA_TRACER_DUT=tb_ara_system_trace.i_dut`
> → 18/20 byte-exact, identical to the inline wiring.)

The internal CVA6/Ara instance + signal names
(`i_ariane`, `i_ara`, `gen_lanes[L].i_lane.vrf_*`, `i_dispatcher.*`) are the
upstream Ara names — if your config renames them, edit the `DUT_CVA6` / `DUT_ARA`
shorthands at the top of `instr_tracer_synth_attach.sv`.

### 3. Instantiate it once
Anywhere in your testbench:

```systemverilog
instr_tracer_synth_attach #(
  .NrLanes (4),
  .HartId  (64'h0)
) i_tracer_attach (
  .clk_i  (clk),
  .rst_ni (rst_n)
);
```

Run your simulation → `trace_hart_0_commit.synth.log` appears in the run dir.

---

## Output & checking

The log matches Spike `--log-commits`. Generate a golden and diff:

```bash
# Upstream Spike >= 27731d1 (2026-06) removed --varch; put VLEN in the ISA string:
spike --isa=rv64gcv_zfh_zvl4096b --log-commits \
      -m0x80000000:0x10000000 your_prog.elf 2> spike_golden.log
# compare the committed-value lines (drop Spike's "core 0:" prefix + disasm lines)
```

A vector line looks like (upstream orders records by key `(regnum<<4)|type`, so the
`vstart` CSR reset prints **after** `v<vd>` when `vd<=8`, **before** it when `vd>=9`):
```
3 0x801000ac (0x5208a457) e32 m1 l4 v8  0x...0300000002000000010000000 c8_vstart 0x0
3 0x801000bc (0x968134d7) e32 m1 l4 c8_vstart 0x0 v9  0x...
```

---

## Scalar-only alternative (`bind`)

If you only need the **scalar** trace and prefer a zero-edit hookup, skip the
attach module and instead compile `sim/instr_tracer_synth_tap.sv` +
`sim/instr_tracer_synth_bind.sv`. The `bind ariane ...` statement attaches the
tracer to *every* CVA6 core with no testbench changes (it resolves the commit
signals in `ariane`'s own scope). The vector path needs Ara-level signals, so it
is only available through `instr_tracer_synth_attach.sv`.

---

## Notes / caveats

- **Out-of-order VRF writeback**: Ara writes the VRF out of program order (per-FU
  latencies). The sink buffers both streams and matches vector records to scalar
  beats by PC, so it tolerates late/reordered writebacks.
- **Sub-word EW & reductions**: a few ops (`vid.v` at EEW<full, `vredsum`) expose
  *Ara DUT* discrepancies vs Spike — the tracer reports them faithfully; they are
  not tracer bugs (see the upstream analysis).
- Sim-only files are wrapped in `` `ifndef SYNTHESIS `` + `pragma translate_off`.
