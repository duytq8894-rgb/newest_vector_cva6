// Copyright 2024 ETH Zurich and University of Bologna.
// Solderpad Hardware License, Version 0.51, see LICENSE for details.
// SPDX-License-Identifier: SHL-0.51
//
// =============================================================================
// instr_tracer_synth_attach — one-instance "attach" of the synthesizable
// instruction tracer (scalar + vector) to an Ara + CVA6 system.
//
// Drop this ONE module into your own Ara testbench and it wires the full tracer
// (capture + pack + log-file sink) to the DUT's internal commit/VRF signals via
// hierarchical references, producing `trace_hart_<id>_commit.synth.log` in the
// Spike `--log-commits` format. Sim-only (NOT synthesizable).
//
// ---- HOW TO USE (in another Ara environment) --------------------------------
//   1. Compile the RTL (rtl/*.sv) and sim collateral (sim/instr_tracer_synth_sink.sv
//      + this file) together with your Ara build — see flist.f / README.md.
//      ara_pkg / ariane_pkg / rvv_pkg / riscv / cf_math_pkg come from your Ara.
//   2. Point the tracer at your ara_system instance by defining its FULL
//      hierarchical path (from the testbench root) BEFORE this file is compiled:
//
//         `define ARA_TRACER_DUT  my_tb.i_dut          // <-- your ara_system inst
//
//      The default below assumes the instance is called `i_dut`.
//   3. Instantiate this module ONCE anywhere in your testbench:
//
//         instr_tracer_synth_attach #(.NrLanes(4), .HartId(64'h0))
//           i_tracer_attach (.clk_i(clk), .rst_ni(rst_n));
//
//   4. The internal CVA6/Ara instance + signal names (i_ariane, i_ara,
//      gen_lanes[L].i_lane.vrf_*, i_dispatcher.*) are the upstream Ara names.
//      If your config renames them, edit the `DUT_*` shorthands below.
// -----------------------------------------------------------------------------

`ifndef SYNTHESIS
// pragma translate_off

// ARA_TRACER_DUT must be the FULL hierarchical path (from the testbench ROOT) to
// your `ara_system` instance -- e.g. `define ARA_TRACER_DUT tb_top.i_dut. A bare
// instance name only resolves inside the TB's own scope, NOT from inside this
// module, so an absolute path is required (verified: `tb_ara_system_trace.i_dut`).
`ifndef ARA_TRACER_DUT
  `define ARA_TRACER_DUT tb.i_dut
`endif

// Hierarchical shorthands (edit if your instance names differ from upstream Ara).
`define DUT_CVA6 `ARA_TRACER_DUT.i_ariane
`define DUT_ARA  `ARA_TRACER_DUT.i_ara

module instr_tracer_synth_attach
  import ara_pkg::*;
  import ariane_pkg::*;
  import instr_tracer_synth_pkg::*;
#(
  parameter int unsigned NrLanes        = 4,
  parameter logic [63:0] HartId         = 64'h0,
  parameter int unsigned ScalarFifoDepth = 256,
  parameter int unsigned VecFifoDepth    = 64
) (
  input logic clk_i,
  input logic rst_ni
);

  // ---------------------------------------------------------------------------
  // Derived params (mirror the per-lane VRF write-port layout of Ara)
  // ---------------------------------------------------------------------------
  localparam int unsigned NrBanks      = ara_pkg::NrVRFBanksPerLane;            // 8
  localparam int unsigned WordsPerLane = 32 * (ara_pkg::VLEN / (64 * NrLanes));
  localparam int unsigned GwW          = (WordsPerLane > 1) ? $clog2(WordsPerLane) : 1;

  // ===========================================================================
  // (1) SCALAR tracer  — capture + pack the CVA6 commit stream
  // ===========================================================================
  commit_log_beat_t trace_beat;
  logic             trace_valid, trace_ready, trace_overflow;

  instr_tracer_synth #(
    .FifoDepth ( ScalarFifoDepth ),
    .TraceVset ( 1'b1 )   // emit vset*'s c8_vstart/c3104_vl/c3105_vtype (Ara taps below)
  ) i_tracer (
    .clk_i          ( clk_i  ),
    .rst_ni         ( rst_ni ),
    .flush_i        ( 1'b0   ),
    .testmode_i     ( 1'b0   ),
    .commit_instr_i ( `DUT_CVA6.commit_instr_id_commit ),
    .commit_ack_i   ( `DUT_CVA6.commit_ack             ),
    // Ara post-vset vtype/vl (vtype_q packs {vill,vma,vta,vsew,vlmul}; map to the
    // architectural CSR encoding: vill at bit 63, {vma,vta,vsew,vlmul} at [7:0]).
    .vtype_i        ( { `DUT_ARA.i_dispatcher.vtype_q.vill, 55'b0,
                        `DUT_ARA.i_dispatcher.vtype_q.vma,
                        `DUT_ARA.i_dispatcher.vtype_q.vta,
                        `DUT_ARA.i_dispatcher.vtype_q.vsew,
                        `DUT_ARA.i_dispatcher.vtype_q.vlmul } ),
    .vl_i           ( 64'(`DUT_ARA.i_dispatcher.vl_q) ),
    // CVA6 stashes the (possibly compressed) instr word in ex.tval when no
    // exception is pending; {port1, port0} packs the two commit ports.
    .instr_word_i   ( { `DUT_CVA6.commit_instr_id_commit[1].ex.tval[31:0],
                        `DUT_CVA6.commit_instr_id_commit[0].ex.tval[31:0] } ),
    .waddr_i        ( `DUT_CVA6.waddr_commit_id  ),
    .wdata_i        ( `DUT_CVA6.wdata_commit_id  ),
    .we_gpr_i       ( `DUT_CVA6.we_gpr_commit_id ),
    .we_fpr_i       ( `DUT_CVA6.we_fpr_commit_id ),
    .priv_lvl_i     ( `DUT_CVA6.priv_lvl   ),
    .debug_mode_i   ( `DUT_CVA6.debug_mode ),
    .exception_i    ( `DUT_CVA6.commit_stage_i.exception_o ),
    // CSR write -> Spike "c<addr> 0x<value>"
    .csr_commit_i   ( `DUT_CVA6.csr_commit_commit_ex ),
    .csr_op_i       ( `DUT_CVA6.csr_op_commit_csr    ),
    .csr_waddr_i    ( `DUT_CVA6.csr_addr_ex_csr      ),
    .csr_operand_i  ( `DUT_CVA6.csr_wdata_commit_csr ),
    .csr_old_i      ( `DUT_CVA6.csr_rdata_csr_commit ),
    // LSU memory-access -> Spike "mem 0x<addr> 0x<data>"
    .st_valid_i     ( `DUT_CVA6.ex_stage_i.lsu_i.i_store_unit.store_buffer_i.valid_i     ),
    .st_paddr_i     ( `DUT_CVA6.ex_stage_i.lsu_i.i_store_unit.store_buffer_i.paddr_i     ),
    .st_data_i      ( `DUT_CVA6.ex_stage_i.lsu_i.i_store_unit.store_buffer_i.data_i      ),
    .st_size_i      ( `DUT_CVA6.ex_stage_i.lsu_i.i_store_unit.store_buffer_i.data_size_i ),
    .ld_valid_i     ( `DUT_CVA6.ex_stage_i.lsu_i.i_load_unit.req_port_o.tag_valid        ),
    .ld_kill_i      ( `DUT_CVA6.ex_stage_i.lsu_i.i_load_unit.req_port_o.kill_req         ),
    .ld_paddr_i     ( `DUT_CVA6.ex_stage_i.lsu_i.i_load_unit.paddr_i                     ),
    .ld_size_i      ( `DUT_CVA6.ex_stage_i.lsu_i.i_load_unit.req_port_o.data_size        ),
    .flush_addr_i   ( `DUT_CVA6.flush_ctrl_ex ),
    .trace_valid_o  ( trace_valid    ),
    .trace_beat_o   ( trace_beat     ),
    .trace_ready_i  ( trace_ready    ),
    .overflow_o     ( trace_overflow )
  );

  // ===========================================================================
  // (2) VECTOR tracer  — vector instructions retire in CVA6 (fu=ACCEL) but their
  //     result data lives in Ara's VRF, striped across the lanes. Tap the per-
  //     lane VRF write port + Ara's vtype/vl, and shadow/de-shuffle the VRF.
  //     NOTE: hierarchical paths + the in-bank-address slice are config-dependent.
  // ===========================================================================
  logic [NrLanes-1:0][NrBanks-1:0]          vrf_wen_p;
  logic [NrLanes-1:0][NrBanks-1:0][GwW-1:0] vrf_addr_p;
  logic [NrLanes-1:0][NrBanks-1:0][63:0]    vrf_wdata_p;
  logic [NrLanes-1:0][NrBanks-1:0][7:0]     vrf_be_p;

  for (genvar L = 0; L < NrLanes; L++) begin : gen_vrf_tap
    assign vrf_wen_p[L] = `DUT_ARA.gen_lanes[L].i_lane.vrf_wen;
    for (genvar b = 0; b < NrBanks; b++) begin : gen_vrf_tap_bank
      assign vrf_addr_p [L][b] = `DUT_ARA.gen_lanes[L].i_lane.vrf_addr[b][GwW-1:0];
      assign vrf_wdata_p[L][b] = `DUT_ARA.gen_lanes[L].i_lane.vrf_wdata[b];
      assign vrf_be_p   [L][b] = `DUT_ARA.gen_lanes[L].i_lane.vrf_be[b];
    end
  end

  // Ara's current vtype / vl (held in the dispatcher).
  logic [2:0]     vsew_p, vlmul_p;
  logic [VlW-1:0] vl_p;
  assign vsew_p  = `DUT_ARA.i_dispatcher.vtype_q.vsew;
  assign vlmul_p = `DUT_ARA.i_dispatcher.vtype_q.vlmul;
  assign vl_p    = `DUT_ARA.i_dispatcher.vl_q;

  // Vector LOAD base address: grab rs1 (scalar_op) when a vector load is
  // dispatched, so the sink can emit the `mem 0x<addr>` tokens (program order).
  logic        ld_disp_p, st_disp_p;
  logic [63:0] ld_base_p, st_base_p;
  assign ld_disp_p = `DUT_ARA.i_dispatcher.ara_req_valid_o
                   & `DUT_ARA.i_dispatcher.ara_req_ready_i
                   & ara_pkg::is_load(`DUT_ARA.i_dispatcher.ara_req_o.op);
  assign ld_base_p = 64'(`DUT_ARA.i_dispatcher.ara_req_o.scalar_op);
  // Same dispatch-time base capture for vector stores (rs1 of vse).
  assign st_disp_p = `DUT_ARA.i_dispatcher.ara_req_valid_o
                   & `DUT_ARA.i_dispatcher.ara_req_ready_i
                   & ara_pkg::is_store(`DUT_ARA.i_dispatcher.ara_req_o.op);
  assign st_base_p = 64'(`DUT_ARA.i_dispatcher.ara_req_o.scalar_op);

  // Per-lane vector FP flags bus (for vfp ops' fflags token).
  logic [NrLanes-1:0][4:0] fflags_p;
  logic [NrLanes-1:0]      fflags_valid_p;
  assign fflags_p       = `DUT_ARA.i_dispatcher.fflags_ex_i;
  assign fflags_valid_p = `DUT_ARA.i_dispatcher.fflags_ex_valid_i;

  vec_commit_log_pkt_t vec_beat;
  logic                vec_valid, vec_ready, vec_overflow;

  instr_tracer_synth_vec #(
    .NrLanes   ( NrLanes      ),
    .FifoDepth ( VecFifoDepth )
  ) i_vec_tracer (
    .clk_i          ( clk_i  ),
    .rst_ni         ( rst_ni ),
    .flush_i        ( 1'b0   ),
    .testmode_i     ( 1'b0   ),
    .commit_instr_i ( `DUT_CVA6.commit_instr_id_commit ),
    .commit_ack_i   ( `DUT_CVA6.commit_ack             ),
    .instr_word_i   ( { `DUT_CVA6.commit_instr_id_commit[1].ex.tval[31:0],
                        `DUT_CVA6.commit_instr_id_commit[0].ex.tval[31:0] } ),
    .priv_lvl_i     ( `DUT_CVA6.priv_lvl   ),
    .debug_mode_i   ( `DUT_CVA6.debug_mode ),
    .vsew_i         ( vsew_p   ),
    .vlmul_i        ( vlmul_p  ),
    .vl_i           ( vl_p     ),
    .fflags_i       ( fflags_p       ),
    .fflags_valid_i ( fflags_valid_p ),
    .vrf_wen_i      ( vrf_wen_p   ),
    .vrf_addr_i     ( vrf_addr_p  ),
    .vrf_wdata_i    ( vrf_wdata_p ),
    .vrf_be_i       ( vrf_be_p    ),
    .vec_trace_valid_o ( vec_valid    ),
    .vec_trace_beat_o  ( vec_beat     ),
    .vec_trace_ready_i ( vec_ready    ),
    .overflow_o        ( vec_overflow )
  );

  // ===========================================================================
  // (3) SINK  — consume both streams, write trace_hart_<id>_commit.synth.log
  // ===========================================================================
  instr_tracer_synth_sink #(
    .HartId     ( HartId  ),
    .NrLanes    ( NrLanes ),
    .EmitPktHex ( 1'b0    )
  ) i_sink (
    .clk_i             ( clk_i  ),
    .rst_ni            ( rst_ni ),
    .trace_valid_i     ( trace_valid    ),
    .trace_beat_i      ( trace_beat     ),
    .trace_ready_o     ( trace_ready    ),
    .overflow_i        ( trace_overflow ),
    .vec_trace_valid_i ( vec_valid      ),
    .vec_trace_beat_i  ( vec_beat       ),
    .vec_trace_ready_o ( vec_ready      ),
    .vec_overflow_i    ( vec_overflow   ),
    .ld_disp_valid_i   ( ld_disp_p      ),
    .ld_disp_base_i    ( ld_base_p      ),
    .st_disp_valid_i   ( st_disp_p      ),
    .st_disp_base_i    ( st_base_p      )
  );

endmodule : instr_tracer_synth_attach

// pragma translate_on
`endif
