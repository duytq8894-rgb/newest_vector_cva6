// Copyright 2024 ETH Zurich and University of Bologna.
// Solderpad Hardware License, Version 0.51, see LICENSE for details.
// SPDX-License-Identifier: SHL-0.51
//
// Description: Synthesizable VECTOR commit tracer for CVA6 + Ara.
//
// Companion to instr_tracer_synth.sv (which handles scalar commits). A vector
// instruction retires in CVA6 with fu == ACCEL; its destination data lives in
// Ara's VRF. This module:
//   1. mirrors the Ara VRF into a synthesizable shadow (instr_tracer_synth_vrf_shadow),
//   2. at an ACCEL commit that writes a vector register, decodes `vd` from the
//      retired instruction word, reads Ara's current vsew/vlmul/vl, snapshots
//      v[vd] from the shadow, and
//   3. packs a vec_commit_log_pkt_t and streams it out (ready/valid), to be
//      formatted into a Spike commit-log line off-chip / by the sim sink.
//
// COVERAGE — validate in simulation; see VECTOR.md:
//   * single-register destinations at EEW = vtype.vsew: OP-V arithmetic / mask
//     ops and unit-stride vector loads.
//   * LMUL>1 multi-register groups: when vl spans >1 register the FSM emits one
//     record per register in [vd, vd+nregs-1] (first..last), nregs = group_nregs();
//     the sink stitches them into one line. nregs=1 reduces to the single-record path.
//   * Vector stores: snapshot v[vs3] from the shadow, emit mem addr+data.
//   * Reductions/moves writing a SCALAR (vmv.x.s, vcpop.m, vfirst.m, vfmv.f.s)
//     are correctly EXCLUDED here (writes_vreg) and emitted by the scalar path
//     as x/f<rd> (trace_vector.md §3.10).
//   * NOT yet expanded: widening (2*SEW dest de-shuffle), multi-register loads/
//     stores, and the exact vtype/vl of an instruction still in flight (we read
//     Ara's *current* CSRs, like the scalar shadow regfile reads "most recent").

// (ara_pkg referenced fully-qualified to avoid a VLEN name clash with
//  instr_tracer_synth_pkg under dual import.)
module instr_tracer_synth_vec import ariane_pkg::*; import instr_tracer_synth_pkg::*; #(
  parameter int unsigned NrLanes   = 4,
  parameter int unsigned FifoDepth = 4,
  parameter bit          AddrInBank = 1'b1,
  // --- derived ---
  localparam int unsigned NrBanks      = ara_pkg::NrVRFBanksPerLane,
  localparam int unsigned WordsPerReg  = ara_pkg::VLEN / (64 * NrLanes),
  localparam int unsigned WordsPerLane = 32 * WordsPerReg,
  localparam int unsigned GwW          = (WordsPerLane > 1) ? $clog2(WordsPerLane) : 1
) (
  input  logic                                          clk_i,
  input  logic                                          rst_ni,
  input  logic                                          flush_i,
  input  logic                                          testmode_i,

  // ----------------------- commit-stage observation -----------------------
  input  scoreboard_entry_t [NR_COMMIT_PORTS-1:0]       commit_instr_i, // .fu / .pc
  input  logic              [NR_COMMIT_PORTS-1:0]       commit_ack_i,
  input  logic              [NR_COMMIT_PORTS-1:0][31:0] instr_word_i,   // = ex.tval[31:0]
  input  riscv::priv_lvl_t                              priv_lvl_i,
  input  logic                                          debug_mode_i,

  // ----------------------- Ara vtype / vl ---------------------------------
  input  logic              [2:0]                       vsew_i,         // rvv_pkg::vew_e
  input  logic              [2:0]                       vlmul_i,        // rvv_pkg::vlmul_e
  input  logic              [VlW-1:0]                   vl_i,

  // ----------------------- Ara vector FP flags (trace_vector.md §3.14) -----
  // Per-lane fflags bus into the dispatcher (i_ara.i_dispatcher.fflags_ex_i /
  // fflags_ex_valid_i). OR-reduced and captured at a vector-FP commit so the sink
  // can append a " c1_fflags 0x<val>" token. Tie low if unused.
  input  logic [NrLanes-1:0][4:0]                       fflags_i,
  input  logic [NrLanes-1:0]                            fflags_valid_i,

  // ----------------------- Ara VRF write observation ----------------------
  input  logic [NrLanes-1:0][NrBanks-1:0]               vrf_wen_i,
  input  logic [NrLanes-1:0][NrBanks-1:0][GwW-1:0]      vrf_addr_i,
  input  logic [NrLanes-1:0][NrBanks-1:0][63:0]         vrf_wdata_i,
  input  logic [NrLanes-1:0][NrBanks-1:0][7:0]          vrf_be_i,

  // ----------------------- streaming trace-out ----------------------------
  output logic                                          vec_trace_valid_o,
  output vec_commit_log_pkt_t                           vec_trace_beat_o,
  input  logic                                          vec_trace_ready_i,
  output logic                                          overflow_o
);

  // ---- shadow VRF -----------------------------------------------------------
  logic [4:0]                snap_vid;
  logic [ara_pkg::VLEN-1:0]  snap_data;

  instr_tracer_synth_vrf_shadow #(
    .NrLanes    ( NrLanes    ),
    .AddrInBank ( AddrInBank )
  ) i_vrf_shadow (
    .clk_i,
    .rst_ni,
    .wen_i     ( vrf_wen_i   ),
    .addr_i    ( vrf_addr_i  ),
    .wdata_i   ( vrf_wdata_i ),
    .be_i      ( vrf_be_i    ),
    .rd_vid_i  ( snap_vid    ),
    .rd_data_o ( snap_data   )
  );

  // ---- decode: does this committing ACCEL instruction write a vector reg? ---
  // OP-V (0x57) writes a vector reg EXCEPT:
  //   * OPCFG (funct3==111): vset* writes x<rd> + vtype/vl CSRs (scalar path).
  //   * VWXUNARY0/VWFUNARY0 (funct6==010000 with funct3 OPMVV=010 / OPFVV=001):
  //       vmv.x.s / vcpop.m / vfirst.m / vfmv.f.s write x/f<rd>, NOT a vreg, so
  //       they must go down the scalar path (trace_vector.md §3.10). funct6==010000
  //       with OPMVX=110 / OPFVF=101 (vmv.s.x / vfmv.s.f) DO write a vreg -- kept.
  // Vector unit-stride loads use the LOAD-FP major opcode (0x07). Stores (0x27)
  // write no vreg. NB: this decode mirrors vec_handled() in the sink -- keep both
  // in sync.
  function automatic logic writes_vreg(logic [31:0] insn);
    automatic logic [6:0] opcode = insn[6:0];
    automatic logic [2:0] funct3 = insn[14:12];
    automatic logic [5:0] funct6 = insn[31:26];
    automatic logic       opv_scalar_dst = (funct6 == 6'b010000)
                                         && (funct3 == 3'b010 || funct3 == 3'b001);
    writes_vreg = (opcode == 7'b1010111 && funct3 != 3'b111 && !opv_scalar_dst) // OP-V vreg dst
                | (opcode == 7'b0000111 && funct3 inside {3'b000,3'b101,3'b110,3'b111}); // vector load (vle width e8/16/32/64; excludes scalar FP loads flw/fld)
  endfunction

  // ---- a committing OP-V instruction that is floating-point (OPFVV / OPFVF) --
  // (funct3 OPFVV=001 / OPFVF=101). Only these can raise vector fflags, so the
  // fflags token is gated on this to avoid attaching skewed flags to an int op.
  function automatic logic is_vfp(logic [31:0] insn);
    automatic logic [2:0] funct3 = insn[14:12];
    is_vfp = (insn[6:0] == 7'b1010111) && (funct3 == 3'b001 || funct3 == 3'b101);
  endfunction

  // ---- a committing VECTOR STORE (vse*: STORE-FP major opcode 0x27 with a vector
  // width funct3 e8/e16/e32/e64). It writes NO vector register, so writes_vreg()
  // excludes it; the tracer instead snapshots its source v[vs3] from the shadow and
  // emits one `mem 0x<addr> 0x<data>` per element. funct3 010/011 = scalar fsw/fsd,
  // excluded. NB: keep in sync with is_vstore() in the sink.
  function automatic logic is_vstore(logic [31:0] insn);
    is_vstore = (insn[6:0] == 7'b0100111)
              && (insn[14:12] inside {3'b000, 3'b101, 3'b110, 3'b111});
  endfunction

  // ---- a bit-packed MASK result (1 bit/element) -- keep in sync with the sink's
  // is_mask_result(). A mask result is always <= ceil(vl/8) bits, so it fits in ONE
  // register regardless of LMUL (nregs stays 1).
  function automatic logic is_mask_result(logic [31:0] insn);
    automatic logic [2:0] funct3 = insn[14:12];
    automatic logic [5:0] funct6 = insn[31:26];
    automatic logic [4:0] rs1    = insn[19:15];
    if (insn[6:0] != 7'b1010111 || funct3 == 3'b111) return 1'b0;
    is_mask_result = (funct6[5:3] == 3'b011 && funct3 != 3'b110)
                   | (funct6 == 6'b010001) | (funct6 == 6'b010011)
                   | (funct6 == 6'b010100 && funct3 == 3'b010
                      && (rs1 == 5'd1 || rs1 == 5'd2 || rs1 == 5'd3));
  endfunction

  // ---- a WIDENING OP-V op (dest EEW = 2*SEW, EMUL = 2*LMUL) -- keep in sync with the
  // sink's is_widening(). Integer/FP widening add/sub/mul/mac and widening reductions
  // all live in funct6 11xxxx (the .w forms and vfw* included); narrowing is 1011xx
  // (funct6[5:4]==10, excluded). vset (funct3==111) excluded.
  function automatic logic is_widening(logic [31:0] insn);
    automatic logic [2:0] funct3 = insn[14:12];
    automatic logic [5:0] funct6 = insn[31:26];
    is_widening = (insn[6:0] == 7'b1010111) && (funct3 != 3'b111) && (funct6[5:4] == 2'b11);
  endfunction

  // ---- number of architectural registers the destination group spans -----------
  // = ceil(vl / (VLEN/EEW)), EEW = dest element width (= 2*SEW for a widening op, else
  // vtype.vsew). For VLEN >> EEW (e.g. 128 e32 elems/reg @VLEN=4096) a small vl fits in
  // one register (nregs=1, the common case). Mask results / loads / stores -> 1.
  function automatic logic [3:0] group_nregs(logic [31:0] insn, logic [2:0] vsew,
                                             logic [VlW-1:0] vl);
    automatic int unsigned k_sh;  // log2(VLEN/EEW) = log2(VLEN) - 3 - eew
    automatic int unsigned nr;
    automatic logic [2:0]  eew   = is_widening(insn) ? (vsew + 3'd1) : vsew;
    automatic logic        is_ld = (insn[6:0] == 7'b0000111);
    if (is_vstore(insn) || is_ld || is_mask_result(insn)) return 4'd1;
    k_sh = $clog2(ara_pkg::VLEN) - 3 - int'(eew);
    nr   = (int'(vl) + (1 << k_sh) - 1) >> k_sh;   // ceil(vl / 2^k_sh)
    if (nr < 1) nr = 1;
    if (nr > 8) nr = 8;
    return 4'(nr);
  endfunction

  // ---- commit-detect: latch METADATA only (data captured later) -------------
  // In Ara the CVA6 scalar half of a vector instruction retires several cycles
  // BEFORE Ara writes the result into the VRF, so snapshotting v[vd] *now* would
  // read stale (zero) data. We push only metadata into a pending FIFO here and
  // capture v[vd] later, once its VRF write has actually landed (detected on the
  // write-port tap below). Commits stay in program order in the FIFO.
  vec_commit_log_pkt_t cmt_beat;
  logic                cmt_valid;

  always_comb begin
    automatic logic [4:0] fflags_or  = '0;   // OR of all lanes' fflags this cycle
    automatic logic       fflags_any = 1'b0;
    cmt_beat  = '0;
    cmt_valid = 1'b0;
    for (int unsigned l = 0; l < NrLanes; l++) begin
      fflags_or  |= fflags_i[l];
      fflags_any |= fflags_valid_i[l];
    end
    // pick the first retiring ACCEL port that writes a vector register OR is a
    // vector store (vs3 read -> mem tokens). vd holds vs3 for a store (same field).
    for (int unsigned p = 0; p < NR_COMMIT_PORTS; p++) begin
      if (!cmt_valid && commit_ack_i[p] && commit_instr_i[p].fu == ACCEL
          && (writes_vreg(instr_word_i[p]) || is_vstore(instr_word_i[p]))) begin
        cmt_valid          = 1'b1;
        cmt_beat.valid     = 1'b1;
        cmt_beat.is_vstore = is_vstore(instr_word_i[p]);
        cmt_beat.first     = 1'b1;                    // v1: single destination register
        cmt_beat.last      = 1'b1;
        cmt_beat.priv      = priv_lvl_i;
        cmt_beat.debug     = debug_mode_i;
        cmt_beat.pc        = commit_instr_i[p].pc;
        cmt_beat.instr     = instr_word_i[p];
        cmt_beat.vsew      = vsew_i;
        cmt_beat.vlmul     = vlmul_i;
        cmt_beat.vl        = vl_i;
        cmt_beat.vd        = instr_word_i[p][11:7];
        cmt_beat.nregs     = group_nregs(instr_word_i[p], vsew_i, vl_i);
        // §3.14: attach OR-reduced fflags to a vector-FP destination write.
        cmt_beat.fflags_valid = fflags_any && is_vfp(instr_word_i[p]);
        cmt_beat.fflags       = fflags_or;
        cmt_beat.data      = '0;                      // filled in at snapshot time
      end
    end
  end

  // ---- pending-metadata FIFO (program order) --------------------------------
  logic                full, empty;
  vec_commit_log_pkt_t pend_head;
  logic                pend_full, pend_empty, pend_pop;

  fifo_v3 #(
    .FALL_THROUGH ( 1'b0                 ),
    .dtype        ( vec_commit_log_pkt_t ),
    .DEPTH        ( FifoDepth            )
  ) i_pend_fifo (
    .clk_i,
    .rst_ni,
    .flush_i,
    .testmode_i,
    .full_o  ( pend_full  ),
    .empty_o ( pend_empty ),
    .usage_o ( /* unused */ ),
    .data_i  ( cmt_beat   ),
    .push_i  ( cmt_valid & ~pend_full ),
    .data_o  ( pend_head  ),
    .pop_i   ( pend_pop   )
  );

  // ---- detect VRF writes per destination register ---------------------------
  // A bank write at (lane l, bank b, in-bank addr a) lands at global word
  // gw=(a<<log2(NrBanks))|b, i.e. architectural register gw / WordsPerReg.
  // `wrote_set` marks every vreg written this cycle; `wr_head` whether the head's
  // destination is among them.
  logic [31:0] wrote_set;
  logic        wr_head;
  always_comb begin
    wrote_set = '0;
    wr_head   = 1'b0;
    for (int unsigned l = 0; l < NrLanes; l++)
      for (int unsigned b = 0; b < NrBanks; b++)
        if (vrf_wen_i[l][b]) begin
          automatic logic [GwW-1:0] gw;
          automatic logic [4:0]     wvid;
          gw   = AddrInBank ? GwW'((vrf_addr_i[l][b] << $clog2(NrBanks)) | b)
                            : vrf_addr_i[l][b];
          wvid = 5'(gw / WordsPerReg);
          wrote_set[wvid] = 1'b1;
          // head still being written if the write hits ANY register of its group
          if (int'(wvid) >= int'(pend_head.vd)
              && int'(wvid) <= int'(pend_head.vd) + int'(pend_head.nregs) - 1)
            wr_head = 1'b1;
        end
  end

  // ---- snapshot / emit FSM --------------------------------------------------
  // Ara writes the VRF OUT OF PROGRAM ORDER (different VFU latencies) and over
  // several cycles, so we cannot assume the head's writeback comes in order or in
  // one shot. Instead:
  //  * `wrote_q[v]` records that vreg v has been written since we last emitted a
  //    record for it -- this also catches a writeback that landed BEFORE the
  //    instruction became the head (out-of-order completion, e.g. a slow FP op
  //    overtaken by a later cheap one).
  //  * `quiet_q` counts idle cycles with no write to head.vd; we emit once the
  //    head has been written (`seen`) AND its writes have been quiet for QuietK
  //    cycles -- this bridges the internal gaps of a multi-cycle / multi-bank /
  //    reduction writeback. v[head.vd] in the shadow is then final.
  // Records are still released in commit (pending-FIFO) order, so the log stays in
  // program order. Limitation: two in-flight writes to the SAME vreg rely on Ara
  // serialising the WAW (older completes and is emitted before the younger writes).
  localparam logic [4:0] QuietK = 5'd8;
  logic [31:0] wrote_q;
  logic [4:0]  quiet_q;
  logic [3:0]  reg_k;                              // register of the dest group being emitted
  logic        seen, emit, last_reg;
  // For a multi-register group (vl spanning, nregs>1) the FSM emits one record per
  // register in [vd, vd+nregs-1] over consecutive cycles -- snap_vid walks the group
  // so each record snapshots its own v[vd+k] -- and pops the pending entry only after
  // the last (so the records stay consecutive in program order). nregs=1 reduces to
  // the original single-record behaviour exactly.
  assign snap_vid = 5'(pend_head.vd + reg_k);     // shadow read address (vs3 for a store)
  assign last_reg = (reg_k == pend_head.nregs - 4'd1);
  // A store reads v[vs3], already resident in the shadow from an earlier write, so it
  // needs no wait-for-writeback (emit as soon as it heads). An arith op waits until its
  // dest has been written AND quiet for QuietK cycles (the whole group is then final).
  // WATCHDOG: a shadow-based tracer cannot resolve a WAW hazard -- two ops writing the
  // SAME vreg back-to-back. When the older op pops it clears wrote_q[vd], erasing the
  // younger op's already-landed write, so the younger would wait forever and STALL the
  // whole vector trace. To stay deadlock-free for any program, force-emit a head that has
  // been stuck for WdogMax cycles (best-effort: it reads the current shadow value). Set
  // far above any real single-op writeback latency at small vl so normal ops never trip it.
  localparam logic [9:0] WdogMax = 10'd255;
  logic [9:0] wdog;
  assign seen     = pend_head.is_vstore ? 1'b1 : wrote_q[pend_head.vd];
  assign emit     = ~pend_empty & (pend_head.is_vstore ? 1'b1
                                  : ((seen & (quiet_q >= QuietK)) | (wdog == WdogMax)));
  assign pend_pop = emit & ~full & last_reg;       // advance the FIFO only after the last reg

  always_ff @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      wrote_q <= '0; quiet_q <= '0; reg_k <= '0; wdog <= '0;
    end else begin
      // scoreboard: set every written vreg; clear the WHOLE emitted group's bits on the
      // final pop (unless re-written this cycle). A store consumes no writeback.
      wrote_q <= wrote_q | wrote_set;
      if (pend_pop && !pend_head.is_vstore)
        for (int unsigned k = 0; k < 8; k++)
          if (k < pend_head.nregs)
            wrote_q[5'(pend_head.vd + k)] <= wrote_set[5'(pend_head.vd + k)];
      // walk the group's registers while emitting; wrap on the last register
      if (emit & ~full) reg_k <= last_reg ? 4'd0 : (reg_k + 4'd1);
      // idle counter for the current head
      if (pend_pop || pend_empty) quiet_q <= '0;   // new head / nothing pending
      else if (wr_head)           quiet_q <= '0;   // group still being written
      else if (quiet_q < QuietK)  quiet_q <= quiet_q + 1'b1;
      // stuck-head watchdog (reset on a new head / empty; saturate otherwise)
      if (pend_pop || pend_empty) wdog <= '0;
      else if (wdog < WdogMax)    wdog <= wdog + 10'd1;
    end
  end

  // full record = head metadata with THIS register of the group filled in
  vec_commit_log_pkt_t out_beat;
  always_comb begin
    out_beat       = pend_head;
    out_beat.vd    = 5'(pend_head.vd + reg_k);     // this register of the destination group
    out_beat.first = (reg_k == 4'd0);
    out_beat.last  = last_reg;
    out_beat.data  = snap_data;                    // raw lane-shuffled; de-shuffled in the sink
  end

  // ---- output FIFO + ready/valid out ----------------------------------------
  fifo_v3 #(
    .FALL_THROUGH ( 1'b0                 ),
    .dtype        ( vec_commit_log_pkt_t ),
    .DEPTH        ( FifoDepth            )
  ) i_vec_fifo (
    .clk_i,
    .rst_ni,
    .flush_i,
    .testmode_i,
    .full_o  ( full  ),
    .empty_o ( empty ),
    .usage_o ( /* unused */ ),
    .data_i  ( out_beat ),
    .push_i  ( emit & ~full ),
    .data_o  ( vec_trace_beat_o ),
    .pop_i   ( vec_trace_valid_o & vec_trace_ready_i )
  );

  assign vec_trace_valid_o = ~empty;
  assign overflow_o        = (cmt_valid & pend_full) | (emit & full);

endmodule : instr_tracer_synth_vec
