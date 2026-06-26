// Copyright 2024 ETH Zurich and University of Bologna.
// Solderpad Hardware License, Version 0.51, see LICENSE for details.
// SPDX-License-Identifier: SHL-0.51
//
// Description: Simulation-only sink for the synthesizable instruction tracer.
//
// This module is NOT part of the design. It models whatever consumes the
// streaming trace port in a real system (a UART, a debug probe, a DMA, ...).
//
// In simulation it drains the trace port and *prints the Spike commit log
// directly in SystemVerilog* (a $fwrite of a formatted string), exactly like
// CVA6's original instr_tracer does with riscv::spikeCommitLog(). The output
// file `trace_hart_<id>_commit.log` is byte-for-byte the same format as the
// original tracer's commit log, so no off-chip Python decoder is needed for the
// simulation flow.
//
// (For a real-silicon binary stream you would still pack the records and decode
//  them off-chip; set EmitPktHex=1 to additionally dump the raw hex packets.)
//
// Everything here is wrapped so it is excluded from synthesis.

`ifndef SYNTHESIS
// pragma translate_off
// (ara_pkg referenced fully-qualified -- ara_pkg::shuffle_index / VLEN / VLENB --
//  to avoid a VLEN/VLENB name clash with instr_tracer_synth_pkg under dual import.)
module instr_tracer_synth_sink import instr_tracer_synth_pkg::*; #(
  parameter logic [63:0] HartId     = 64'h0,
  // Number of Ara lanes -- needed to de-shuffle a vector register (shuffle_index).
  parameter int unsigned NrLanes    = 4,
  // Set to 1 to also dump the raw packed records as hex (trace_hart_<id>.pkt.hex),
  // e.g. to exercise the off-chip scripts/spike_trace_decode.py flow.
  parameter bit          EmitPktHex = 1'b0
) (
  input  logic                clk_i,
  input  logic                rst_ni,
  input  logic                trace_valid_i,
  input  commit_log_beat_t    trace_beat_i,
  output logic                trace_ready_o,
  input  logic                overflow_i,
  // ---- vector (RVV) commit port (optional; tie *_i low if unused) ----
  input  logic                vec_trace_valid_i,
  input  vec_commit_log_pkt_t vec_trace_beat_i,
  output logic                vec_trace_ready_o,
  input  logic                vec_overflow_i,
  // ---- vector load base address (for the `mem` tokens; tie low if unused) ----
  // Pulsed when a vector load is dispatched to Ara, with its base (rs1) operand.
  // Loads dispatch and commit in order, so a FIFO of bases pairs 1:1 with the
  // load records. trace_vector.md §3.4: a vle line lists one `mem 0x<addr>` per
  // element (addr = base + i*EEW/8 for unit stride).
  input  logic                ld_disp_valid_i,
  input  logic [63:0]         ld_disp_base_i,
  // ---- vector store base address (same dispatch-time pairing as loads) ----------
  // Pulsed when a vector store is dispatched to Ara, with its base (rs1) operand.
  // trace_vector.md §3.5: a vse line lists one `mem 0x<addr> 0x<data>` per element
  // (addr = base + i*EEW/8 for unit stride; data = the stored v[vs3] element).
  input  logic                st_disp_valid_i,
  input  logic [63:0]         st_disp_base_i
);

  int unsigned f_log, f_hex, f_vhex;
  string       fn_log, fn_hex, fn_vhex;

  // Vector records arrive LATE and OUT OF ORDER vs the scalar stream: Ara's VRF
  // writeback latency varies by VFU (a load or a slow FP op lands well after its
  // scalar commit, possibly overtaken by a cheaper later op). So we cannot align
  // the two streams by position. Instead both streams are buffered in program-order
  // queues and drained in program order; a vector-handled instruction is emitted
  // from its matching record (by **PC**). The scalar stream is never back-pressured
  // (trace_ready_o = 1) -- the sink queue absorbs the wait for a late record. (This
  // is the sim-only sink, so behavioural queues are fine.)
  commit_log_pkt_t     scalar_q [$];   // retired scalar beats, in program order
  vec_commit_log_pkt_t vrecq    [$];   // vector records, matched by PC

  logic [63:0] loadq  [$];              // base addresses of dispatched vector loads
  logic [63:0] storeq [$];              // base addresses of dispatched vector stores

  // index of the buffered record whose PC == `pc` (-1 if not yet received).
  function automatic int vrec_idx(logic [63:0] pc);
    for (int i = 0; i < vrecq.size(); i++)
      if (!vrecq[i].debug && 64'(vrecq[i].pc) == pc) return i;
    return -1;
  endfunction

  // is `insn` a vector load (vle/vlse/vlxe)? and its element width in BYTES.
  function automatic logic is_vld(logic [31:0] insn);
    is_vld = (insn[6:0] == 7'b0000111) && (insn[14:12] inside {3'b000,3'b101,3'b110,3'b111});
  endfunction
  function automatic int unsigned vld_eewb(logic [31:0] insn);
    case (insn[14:12])
      3'b000:  vld_eewb = 1;             // e8
      3'b101:  vld_eewb = 2;             // e16
      3'b110:  vld_eewb = 4;             // e32
      default: vld_eewb = 8;             // e64
    endcase
  endfunction
  // is `insn` a vector store (vse/vsse/vsxe)? -- STORE-FP opcode 0x27 with a vector
  // width funct3 (010/011 = scalar fsw/fsd, excluded). EEW reuses vld_eewb (same
  // width field). Keep in sync with is_vstore() in instr_tracer_synth_vec.
  function automatic logic is_vst(logic [31:0] insn);
    is_vst = (insn[6:0] == 7'b0100111) && (insn[14:12] inside {3'b000,3'b101,3'b110,3'b111});
  endfunction

  assign trace_ready_o     = 1'b1;     // always accept scalar beats
  assign vec_trace_ready_o = 1'b1;     // always accept vector records

  // ---------------------------------------------------------------------------
  // CSR address -> ABI name (mirrors CVA6 instr_trace_item.svh csrAddrToStr).
  // Returns "" for CSRs not in the table (then only the number is printed).
  // ---------------------------------------------------------------------------
  function automatic string csr_name(logic [11:0] a);
    case (a)
      12'h001: csr_name = "fflags";    12'h002: csr_name = "frm";
      12'h003: csr_name = "fcsr";
      12'h100: csr_name = "sstatus";   12'h104: csr_name = "sie";
      12'h105: csr_name = "stvec";     12'h106: csr_name = "scounteren";
      12'h140: csr_name = "sscratch";  12'h141: csr_name = "sepc";
      12'h142: csr_name = "scause";    12'h143: csr_name = "stval";
      12'h144: csr_name = "sip";       12'h180: csr_name = "satp";
      12'h300: csr_name = "mstatus";   12'h301: csr_name = "misa";
      12'h302: csr_name = "medeleg";   12'h303: csr_name = "mideleg";
      12'h304: csr_name = "mie";       12'h305: csr_name = "mtvec";
      12'h306: csr_name = "mcounteren";12'h340: csr_name = "mscratch";
      12'h341: csr_name = "mepc";      12'h342: csr_name = "mcause";
      12'h343: csr_name = "mtval";     12'h344: csr_name = "mip";
      12'h3a0: csr_name = "pmpcfg0";   12'h3b0: csr_name = "pmpaddr0";
      12'h7a0: csr_name = "tselect";   12'h7a1: csr_name = "tdata1";
      12'h7a2: csr_name = "tdata2";    12'h7a3: csr_name = "tdata3";
      12'h7a4: csr_name = "tinfo";     12'h7b0: csr_name = "dcsr";
      12'h7b1: csr_name = "dpc";       12'h7b2: csr_name = "dscratch0";
      12'h7b3: csr_name = "dscratch1";
      12'hb00: csr_name = "mcycle";    12'hb02: csr_name = "minstret";
      12'hc00: csr_name = "cycle";     12'hc01: csr_name = "time";
      12'hc02: csr_name = "instret";
      12'hf11: csr_name = "mvendorid"; 12'hf12: csr_name = "marchid";
      12'hf13: csr_name = "mimpid";    12'hf14: csr_name = "mhartid";
      default: csr_name = "";
    endcase
  endfunction

  // ---------------------------------------------------------------------------
  // Format one retired-instruction record into a Spike commit-log line.
  // Reproduces riscv::spikeCommitLog() (riscv_pkg.sv) field-for-field, so the
  // output matches the original tracer's trace_hart_<id>_commit.log exactly.
  // ---------------------------------------------------------------------------
  function automatic string spike_commit_str(commit_log_pkt_t p);
    string       s, instr_word, rd_s, rf_s, mem_s;
    logic [63:0] pc64, res64;
    // spikeCommitLog() takes pc/result as logic[63:0] -> always 16 hex digits,
    // independent of XLEN. Zero-extend a 32-bit core's values.
    pc64  = 64'(p.pc);
    res64 = 64'(p.wdata);
    rf_s  = p.rd_fpr ? "f" : "x";

    // 16-bit (RVC) vs 32-bit instruction word (keyed off instr[1:0] != 2'b11).
    if (p.instr[1:0] != 2'b11) instr_word = $sformatf("(0x%h)", p.instr[15:0]);
    else                       instr_word = $sformatf("(0x%h)", p.instr);

    // Register number with NO space, even for a single digit (e.g. "x6", "x31").
    rd_s = $sformatf("%s%0d", rf_s, p.rd);

    // Base line: <priv> 0x<pc> (0x<instr>) [<reg> 0x<value>]
    // priv printed with %d (matches riscv::spikeCommitLog on the 2-bit priv).
    if (p.rd_fpr || p.rd != 0)
      s = $sformatf("%d 0x%h %s %s 0x%h", p.priv, pc64, instr_word, rd_s, res64);
    else
      s = $sformatf("%d 0x%h %s", p.priv, pc64, instr_word);

    // Spike-style memory token. STORE prints " mem 0x<addr> 0x<data>" (data at
    // the access width via slicing). LOAD prints only " mem 0x<addr>" -- the
    // loaded value already appears as the rd write, matching Spike's commit log.
    if (p.mem_op == MEM_STORE) begin
      case (p.mem_size)
        2'd0:    mem_s = $sformatf(" mem 0x%h 0x%h", p.mem_addr, p.mem_data[7:0]);
        2'd1:    mem_s = $sformatf(" mem 0x%h 0x%h", p.mem_addr, p.mem_data[15:0]);
        2'd2:    mem_s = $sformatf(" mem 0x%h 0x%h", p.mem_addr, p.mem_data[31:0]);
        default: mem_s = $sformatf(" mem 0x%h 0x%h", p.mem_addr, p.mem_data[63:0]);
      endcase
      s = {s, mem_s};
    end else if (p.mem_op == MEM_LOAD) begin
      s = {s, $sformatf(" mem 0x%h", p.mem_addr)};
    end

    // Spike-style CSR write token: " c<addr>_<name> 0x<value>" (addr in decimal;
    // ABI name appended when known, e.g. "c769_misa").
    if (p.csr_we) begin
      string nm = csr_name(p.csr_addr);
      if (nm != "")
        s = {s, $sformatf(" c%0d_%s 0x%h", p.csr_addr, nm, 64'(p.csr_wdata))};
      else
        s = {s, $sformatf(" c%0d 0x%h", p.csr_addr, 64'(p.csr_wdata))};
    end

    // vset* Ara-side CSR side-effects (pkg: is_vset). After the x<rd> write, Spike
    // prints these in key order (CSR addr): c8_vstart (8) -> c3104_vl (0xC20) ->
    // c3105_vtype (0xC21). They live in Ara, not on CVA6's CSR bus, so the scalar
    // capture latched Ara's post-vset vtype/vl into the packet (vstart is always 0).
    if (p.is_vset) begin
      s = {s, $sformatf(" c8_vstart 0x%h", 64'd0)};
      s = {s, $sformatf(" c3104_vl 0x%h", 64'(p.vl_csr))};
      s = {s, $sformatf(" c3105_vtype 0x%h", 64'(p.vtype_csr))};
    end
    return s;
  endfunction

  // ---------------------------------------------------------------------------
  // Format one vector commit record into a Spike commit-log line, per
  // hardware/src/trace/trace_vector.md (§1 header, §2.1 element order, §3.2):
  //
  //   <priv> 0x<pc> (0x<insn>) v<vd> 0x<VLEN-bit hex> [c1_fflags 0x<val>]
  //
  // Element order (§2.1): the FULL VLEN register is printed (NO vl/vstart/vta/vma
  // masking), high element to the LEFT (MSB), element 0 to the RIGHT (LSB). That
  // ordering falls out naturally once the captured `data` -- which is in Ara's
  // lane-shuffled byte order -- is de-shuffled to architectural byte order with
  // ara_pkg::shuffle_index (the DUT's own function) and printed MSB-first by %h.
  // The de-shuffle EEW is `vsew`, except a MASK result is de-shuffled at EW8 (§3.13,
  // see is_mask_result). For a vector-FP op, a trailing c1_fflags token is added (§3.14).
  //
  // The e<sew>/<m|mf><lmul>/l<vl> vtype summary is intentionally NOT printed: the
  // targeted Spike commit-log version (see the trace_vector.md header note on
  // per-version `v<n>` format) emits only the bare `v<vd> 0x<hex>` token.
  //
  // No "core <id>:" prefix is emitted here -- the whole synth log uses the
  // prefix-less CVA6 form, matching the scalar spike_commit_str(); the
  // "core N:" prefix and the optional disasm of full Spike output are reconciled
  // by compare_spike_log.py at diff time.
  // ---------------------------------------------------------------------------
  // True for OP-V instructions whose destination is a bit-packed MASK register
  // (1 bit/element), so the snapshot must be de-shuffled at EW8 rather than vsew
  // (trace_vector.md §3.13). Ara stores a mask result with EW8 striping, so byte
  // n of the architectural bit string (bits [8n+7:8n] = elements 8n..8n+7) lives
  // at physical byte shuffle_index(n, NrLanes, EW8). Covered families:
  //   * integer/float compares + mask-logicals: funct6[5:3]==011 (any funct3
  //     except OPMVX=110 / OPCFG=111)
  //   * vmadc / vmsbc: funct6 010001 / 010011
  //   * VMUNARY0 vmsbf/vmsof/vmsif: funct6 010100, OPMVV, rs1 ∈ {1,2,3}
  // NOT viota/vid (funct6 010100, rs1 16/17) -- those write vsew-wide elements.
  function automatic logic is_mask_result(logic [31:0] insn);
    automatic logic [2:0] funct3 = insn[14:12];
    automatic logic [5:0] funct6 = insn[31:26];
    automatic logic [4:0] rs1    = insn[19:15];
    if (insn[6:0] != 7'b1010111 || funct3 == 3'b111) return 1'b0;       // not OP-V / vset
    is_mask_result = (funct6[5:3] == 3'b011 && funct3 != 3'b110)        // compares + mask-logical
                   | (funct6 == 6'b010001) | (funct6 == 6'b010011)      // vmadc / vmsbc
                   | (funct6 == 6'b010100 && funct3 == 3'b010
                      && (rs1 == 5'd1 || rs1 == 5'd2 || rs1 == 5'd3));  // vmsbf/vmsof/vmsif
  endfunction

  // A WIDENING OP-V op writes a 2*SEW destination (funct6 11xxxx; .w forms and vfw*
  // included; narrowing 1011xx excluded). Its dest must de-shuffle at EEW = 2*SEW even
  // though the e<sew> summary still prints the SOURCE vtype.vsew. Keep in sync with the
  // vec module's is_widening().
  function automatic logic is_widening(logic [31:0] insn);
    automatic logic [2:0] funct3 = insn[14:12];
    automatic logic [5:0] funct6 = insn[31:26];
    is_widening = (insn[6:0] == 7'b1010111) && (funct3 != 3'b111) && (funct6[5:4] == 2'b11);
  endfunction

  // De-shuffle one record's raw (lane-shuffled) snapshot into architectural byte order
  // and mask a bit-packed mask result to its vl bits. Shared by the single-register and
  // multi-register group formatters. EEW: a mask result is EW8-packed; a widening dest
  // is 2*SEW; else vtype.vsew. NOTE: ara_pkg::shuffle_index() only permutes WITHIN one
  // lane-striping granule (NrLanes*8 bytes); add the granule base so higher granules
  // read their own words.
  function automatic logic [ara_pkg::VLEN-1:0] deshuffle(vec_commit_log_pkt_t p);
    automatic rvv_pkg::vew_e ew = is_mask_result(p.instr) ? rvv_pkg::EW8
                                : is_widening(p.instr)     ? rvv_pkg::vew_e'(p.vsew + 3'd1)
                                                           : rvv_pkg::vew_e'(p.vsew);
    deshuffle = '0;
    for (int unsigned n = 0; n < ara_pkg::VLENB; n++) begin
      automatic int unsigned gran = NrLanes * 8;
      automatic int unsigned base = (n / gran) * gran;
      automatic int unsigned ph   = base + ara_pkg::shuffle_index(n, NrLanes, ew);
      deshuffle[n*8 +: 8] = p.data[ph*8 +: 8];
    end
    if (is_mask_result(p.instr))
      deshuffle = deshuffle & ~({ara_pkg::VLEN{1'b1}} << p.vl);
  endfunction

  // LMUL string per RVV 1.0 vlmul encoding (fractional LMUL prints "mf<n>").
  function automatic string lmul_str(logic [2:0] vlmul);
    case (vlmul)
      3'b000:  lmul_str = "m1";   3'b001: lmul_str = "m2";
      3'b010:  lmul_str = "m4";   3'b011: lmul_str = "m8";
      3'b101:  lmul_str = "mf8";  3'b110: lmul_str = "mf4";
      3'b111:  lmul_str = "mf2";  default: lmul_str = "m?";
    endcase
  endfunction

  function automatic string spike_vec_str(vec_commit_log_pkt_t p, logic [63:0] ld_base);
    string                    s, lmul_s;
    logic [63:0]              pc64;
    logic [ara_pkg::VLEN-1:0] arch;       // natural (architectural) byte order
    pc64   = 64'(p.pc);
    arch   = deshuffle(p);
    lmul_s = lmul_str(p.vlmul);

    // Upstream Spike (>= master 27731d1, 2026-06) prints commit records sorted by
    // its internal key  key = (regnum << 4) | type   (vreg type=2, CSR type=4),
    // with the e<sew> m<lmul> l<vl> vtype summary emitted FIRST. The only records a
    // vector arith/load op writes are the destination vreg (key (vd<<4)|2) and the
    // vstart CSR reset (CSR 8 -> key (8<<4)|4 = 132), so their relative order is:
    //   vd <= 8  ->  "v<vd> 0x<data>"  BEFORE  "c8_vstart 0x0"
    //   vd >= 9  ->  "c8_vstart 0x0"   BEFORE  "v<vd> 0x<data>"
    // (The old vendored Spike fcbdbe79/2023 always put c8_vstart first and the
    //  e/m/l summary after it -- see apps/vtrace_test/spike_golden.log.old-* vs the
    //  regenerated golden.) Token spacing is unchanged: " v%-2d 0x%h" left-pads a
    //  1-digit vd, so Spike prints TWO spaces before 0x ("v8  0x").
    s = $sformatf("%d 0x%h (0x%h)", p.priv, pc64, p.instr);
    s = {s, $sformatf(" e%0d %s l%0d", 8 << p.vsew, lmul_s, p.vl)};
    if (p.is_vstore) begin
      // Vector STORE (trace_vector.md §3.5): e/m/l, then c8_vstart (no vreg write,
      // so vstart follows the summary directly), then one `mem 0x<addr> 0x<data>`
      // per element -- addr = base + i*EEW/8 (unit stride), data = de-shuffled
      // v[vs3] element i (arch holds v[vs3]; sliced to the EEW set by the vse width).
      // (de-shuffle EEW = vtype.vsew, which equals the vse EEW for the common case.)
      s = {s, $sformatf(" c8_vstart 0x%h", 64'd0)};
      for (int unsigned i = 0; i < p.vl; i++)
        case (vld_eewb(p.instr))
          1:       s = {s, $sformatf(" mem 0x%h 0x%h", 64'(ld_base + i*1), arch[i*8  +: 8 ])};
          2:       s = {s, $sformatf(" mem 0x%h 0x%h", 64'(ld_base + i*2), arch[i*16 +: 16])};
          4:       s = {s, $sformatf(" mem 0x%h 0x%h", 64'(ld_base + i*4), arch[i*32 +: 32])};
          default: s = {s, $sformatf(" mem 0x%h 0x%h", 64'(ld_base + i*8), arch[i*64 +: 64])};
        endcase
    end else if (is_vld(p.instr)) begin
      // Vector LOAD (trace_vector.md §3.4): e/m/l, then the (vreg, vstart) pair in
      // Spike key order, then one `mem 0x<addr>` per element (addr = base +
      // i*EEW/8, unit stride).
      if (p.vd <= 8) begin
        s = {s, $sformatf(" v%-2d 0x%h", p.vd, arch)};
        s = {s, $sformatf(" c8_vstart 0x%h", 64'd0)};
      end else begin
        s = {s, $sformatf(" c8_vstart 0x%h", 64'd0)};
        s = {s, $sformatf(" v%-2d 0x%h", p.vd, arch)};
      end
      for (int unsigned i = 0; i < p.vl; i++)
        s = {s, $sformatf(" mem 0x%h", 64'(ld_base + i*vld_eewb(p.instr)))};
    end else begin
      // Arith / mask: e/m/l, then the (vreg, vstart) pair in Spike key order.
      if (p.vd <= 8) begin
        s = {s, $sformatf(" v%-2d 0x%h", p.vd, arch)};
        s = {s, $sformatf(" c8_vstart 0x%h", 64'd0)};
      end else begin
        s = {s, $sformatf(" c8_vstart 0x%h", 64'd0)};
        s = {s, $sformatf(" v%-2d 0x%h", p.vd, arch)};
      end
      // §3.14: vector FP exception flags (c1 = CSR 0x001). NOT exercised by the
      // current golden; upstream would key-sort this too (CSR 1 -> key 20).
      if (p.fflags_valid)
        s = {s, $sformatf(" c1_fflags 0x%h", 64'(p.fflags))};
    end
    return s;
  endfunction

  // ---------------------------------------------------------------------------
  // Format a MULTI-register arith group (LMUL>1 with vl spanning >1 register) into
  // ONE Spike line. vrecq[vi..vj] are the group's records (first..last), consecutive
  // and same-PC, with ascending vd. Spike key-sorts the tokens: every v<vd> at key
  // (vd<<4)|2, c8_vstart at 132 -- so the registers vd<=8 print BEFORE c8_vstart and
  // vd>=9 AFTER, each partition in ascending register order. (Single-register groups
  // go through spike_vec_str instead; loads/stores stay nregs=1.)
  // ---------------------------------------------------------------------------
  function automatic string spike_vec_group_str(int vi, int vj);
    automatic vec_commit_log_pkt_t p0 = vrecq[vi];
    string s;
    s = $sformatf("%d 0x%h (0x%h)", p0.priv, 64'(p0.pc), p0.instr);
    s = {s, $sformatf(" e%0d %s l%0d", 8 << p0.vsew, lmul_str(p0.vlmul), p0.vl)};
    for (int k = vi; k <= vj; k++)                       // regs <= 8 -> before c8_vstart
      if (vrecq[k].vd <= 8)
        s = {s, $sformatf(" v%-2d 0x%h", vrecq[k].vd, deshuffle(vrecq[k]))};
    s = {s, $sformatf(" c8_vstart 0x%h", 64'd0)};
    for (int k = vi; k <= vj; k++)                       // regs >= 9 -> after c8_vstart
      if (vrecq[k].vd >= 9)
        s = {s, $sformatf(" v%-2d 0x%h", vrecq[k].vd, deshuffle(vrecq[k]))};
    if (p0.fflags_valid)
      s = {s, $sformatf(" c1_fflags 0x%h", 64'(p0.fflags))};
    return s;
  endfunction

  // ---------------------------------------------------------------------------
  // True when the scalar path should SUPPRESS this record's commit-log line
  // because the vector path emits the `v<vd>` line instead (avoids a duplicate).
  // Mirrors instr_tracer_synth_vec.writes_vreg(): OP-V (opcode 0x57) that writes
  // a VECTOR register, plus vector unit-stride loads (opcode 0x07) that write no
  // scalar register (we == 0; a scalar FP load sets we). OP-V is a vreg write
  // EXCEPT:
  //   * OPCFG (funct3==111): vset* -> writes x<rd> + vtype/vl CSRs (trace_vector.md §3.1)
  //   * VWXUNARY0/VWFUNARY0 (funct6==010000, funct3 OPMVV=010 / OPFVV=001):
  //       vmv.x.s / vcpop.m / vfirst.m / vfmv.f.s -> write x/f<rd> (§3.10).
  //       (funct6==010000 with OPMVX=110 / OPFVF=101 is vmv.s.x / vfmv.s.f, which
  //        DO write a vreg -- distinguished here by funct3, so they stay handled.)
  // ---------------------------------------------------------------------------
  function automatic logic vec_handled(commit_log_pkt_t p);
    automatic logic [6:0] opcode = p.instr[6:0];
    automatic logic [2:0] funct3 = p.instr[14:12];
    automatic logic [5:0] funct6 = p.instr[31:26];
    automatic logic       opv_scalar_dst = (funct6 == 6'b010000)
                                         && (funct3 == 3'b010 || funct3 == 3'b001);
    vec_handled = (opcode == 7'b1010111 && funct3 != 3'b111 && !opv_scalar_dst)
                | (opcode == 7'b0000111 && funct3 inside {3'b000,3'b101,3'b110,3'b111}) // vector load (matches writes_vreg)
                | is_vst(p.instr);                                                       // vector store (vec path emits mem addr+data)
  endfunction

  initial begin
    // Distinct name so it does NOT clobber the original tracer's
    // trace_hart_<id>_commit.log under QuestaSim (both run there); diff the two.
    $sformat(fn_log, "trace_hart_%0d_commit.synth.log", HartId);
    f_log = $fopen(fn_log, "w");
    if (f_log == 0) $fatal(1, "[TRACE-SINK] cannot open %s", fn_log);
    $display("[TRACE-SINK] writing Spike commit log to %s", fn_log);
    if (EmitPktHex) begin
      $sformat(fn_hex, "trace_hart_%0d.pkt.hex", HartId);
      f_hex = $fopen(fn_hex, "w");
      if (f_hex == 0) $fatal(1, "[TRACE-SINK] cannot open %s", fn_hex);
      $sformat(fn_vhex, "trace_hart_%0d.vpkt.hex", HartId);
      f_vhex = $fopen(fn_vhex, "w");
      if (f_vhex == 0) $fatal(1, "[TRACE-SINK] cannot open %s", fn_vhex);
    end
  end

  // Each cycle: (1) push retired scalar beats into scalar_q (program order, port0
  // before port1); (2) push arriving vector records into vrecq; (3) drain scalar_q
  // from the front, emitting as far as possible -- a non-vector instr emits its
  // scalar line immediately; a vector-handled instr waits at the front until its
  // matching record (by PC) is in vrecq. This absorbs late / out-of-order records
  // without dropping or mis-pairing lines, keeping the log in program order.
  always_ff @(posedge clk_i) begin
    if (rst_ni) begin
      if (trace_valid_i)
        for (int unsigned p = 0; p < NrCommitPorts; p++)
          if (trace_beat_i.valid[p] && trace_beat_i.pkt[p].retired
              && !trace_beat_i.pkt[p].debug)
            scalar_q.push_back(trace_beat_i.pkt[p]);
      if (vec_trace_valid_i) vrecq.push_back(vec_trace_beat_i);
      if (ld_disp_valid_i)   loadq.push_back(ld_disp_base_i);    // a vector load dispatched
      if (st_disp_valid_i)   storeq.push_back(st_disp_base_i);   // a vector store dispatched

      while (scalar_q.size() > 0) begin
        automatic commit_log_pkt_t sp = scalar_q[0];
        if (vec_handled(sp)) begin
          automatic int          vi    = vrec_idx(64'(sp.pc));
          automatic int          vj    = -1;
          automatic logic [63:0] lbase = '0;
          if (vi < 0) break;                 // matching vector record not here yet -> wait
          // A multi-register group (vl spanning) arrives as nregs consecutive same-PC
          // records vi..vj (vrecq[vj].last). Wait until the LAST has arrived; a single
          // record has first==last so vj==vi immediately.
          for (int k = vi; k < vrecq.size() && 64'(vrecq[k].pc) == 64'(sp.pc); k++)
            if (vrecq[k].last) begin vj = k; break; end
          if (vj < 0) break;                 // rest of the group not here yet -> wait
          // A vector load/store also needs its base address (popped in dispatch order).
          if (is_vld(sp.instr) && loadq.size() > 0) begin
            lbase = loadq[0];
            loadq.delete(0);
          end else if (is_vst(sp.instr) && storeq.size() > 0) begin
            lbase = storeq[0];
            storeq.delete(0);
          end
          if (vj == vi) $fwrite(f_log, "%s\n", spike_vec_str(vrecq[vi], lbase));
          else          $fwrite(f_log, "%s\n", spike_vec_group_str(vi, vj));
          if (EmitPktHex) for (int k = vi; k <= vj; k++) $fwrite(f_vhex, "%0h\n", vrecq[k]);
          for (int k = vj; k >= vi; k--) vrecq.delete(k);   // remove the whole group
        end else begin
          $fwrite(f_log, "%s\n", spike_commit_str(sp));
        end
        if (EmitPktHex) $fwrite(f_hex, "%0h\n", sp);
        scalar_q.delete(0);
      end

      if (vec_overflow_i)
        $warning("[TRACE-SINK] vector trace FIFO overflow: a vector record was dropped");
    end
  end

  final begin
    if (f_log) $fclose(f_log);
    if (EmitPktHex && f_hex) $fclose(f_hex);
    if (EmitPktHex && f_vhex) $fclose(f_vhex);
  end

endmodule : instr_tracer_synth_sink
// pragma translate_on
`endif
