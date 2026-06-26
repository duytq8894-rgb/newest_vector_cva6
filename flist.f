// =============================================================================
// instr_tracer_synth — compile file list
//
// IMPORTANT: compile these AFTER your Ara/CVA6 packages, which provide the
// types these files import:  ara_pkg, ariane_pkg, rvv_pkg, riscv (riscv_pkg),
// cf_math_pkg.  Paths are relative to this folder (instr_tracer_synth/); pass a
// prefix if your tool needs absolute paths, e.g. vlogan -f flist.f run from here,
// or prepend the path in your Bender.yml / Makefile.
//
// Define the DUT hierarchy before compiling sim/instr_tracer_synth_attach.sv:
//   +define+ARA_TRACER_DUT=<full.path.to.your.ara_system_instance>
// (defaults to `i_dut` if left undefined).
// =============================================================================

// ---- Synthesizable tracer (RTL) -----------------------------------------
rtl/instr_tracer_synth_pkg.sv
rtl/instr_tracer_addr_fifo.sv
rtl/instr_tracer_synth_vrf_shadow.sv
rtl/instr_tracer_synth.sv
rtl/instr_tracer_synth_vec.sv

// ---- Simulation-only: log-file sink + one-instance attach ----------------
sim/instr_tracer_synth_sink.sv
sim/instr_tracer_synth_attach.sv

// ---- Alternative: scalar-only attach via `bind ariane` (instead of attach) -
//      (uncomment these two and drop instr_tracer_synth_attach.sv if you only
//       want the scalar path and prefer a zero-edit bind.)
// sim/instr_tracer_synth_tap.sv
// sim/instr_tracer_synth_bind.sv

// ---- Reference testbench (worked example; needs your Ara: ara_system + axi_to_mem) -
//      Instantiates ara_system + a behavioural memory + the tracer INLINE and
//      writes trace_hart_0_commit.synth.log. Top = tb_ara_system_trace. Use it
//      as a template, or wire instr_tracer_synth_attach.sv into your own TB.
//      See SIMULATE.md.
// tb/tb_ara_system_trace.sv
