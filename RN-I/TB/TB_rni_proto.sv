`timescale 1ns/1ps
// =============================================================================
// TB_rni_proto - the RTL RN-I against a behavioural home node that uses every
//                legal CHI response variant the RTL HN-F never produces
//                (rni_home_model): RetryAck + PCrdGrant in both orders,
//                DataSepResp, read beats out of order and interleaved, Comp
//                before DBIDResp, Comp before the data, CompDBIDResp, a
//                DBIDResp from another SrcID, DERR / NDERR, slow link credits.
//
// Same driver and protocol checker as TB_rni; one agent, so every line's
// value is known exactly (the scoreboard and the driver's private copy).
// =============================================================================
module TB_rni_proto;
  import chi_pkg::*;
  import common_pkg::*;
  import tshr_flit_pkg::*;
  import chi_tb_pkg::*;

  parameter int SEED                   = 1;
  parameter int LOG_MODE               = 3;
  parameter int VERBOSE                = 1;
  parameter int RNI_TRK                = 4;
  parameter bit CHECK_COVERAGE         = 1;
  parameter int NUM_ROUNDS             = 12;
  parameter int OPS_PER_ROUND          = 80;
  parameter int CMD_TIMEOUT_CYCLES     = 400000;
  parameter int OVERALL_TIMEOUT_CYCLES = 8000000;

  localparam node_id_e HN_ID  = 7'h40;
  localparam node_id_e RNI_ID = 7'h03;
  localparam int       TAGW   = 4;

  logic clk    = 0;
  logic resetn = 0;
  always #5 clk = ~clk;

  chi_req req_if();
  chi_snp snp_if();
  chi_rsp rsp_in_if(), rsp_out_if();
  chi_dat dat_in_if(), dat_out_if();

  // nobody snoops the RN-I, nobody takes its RSP
  initial begin snp_if.flitv = N; snp_if.flitpend = N; snp_if.flit = '0; rsp_out_if.lcrdv = 0; end

  logic            req_valid, req_ready, req_write, rsp_valid, rsp_ready, rsp_write, rsp_err, idle;
  logic [38:0]     req_addr;
  logic [511:0]    req_data, rsp_data;
  logic [63:0]     req_be;
  logic [TAGW-1:0] req_tag, rsp_tag;

  rni #(.NODEID(RNI_ID), .HNID(HN_ID), .NUM_TRK(RNI_TRK), .TAGW(TAGW)) u (
    .clk(clk), .resetn(resetn),
    .req_valid_i(req_valid), .req_ready_o(req_ready), .req_write_i(req_write), .req_addr_i(req_addr),
    .req_data_i(req_data), .req_be_i(req_be), .req_tag_i(req_tag),
    .rsp_valid_o(rsp_valid), .rsp_ready_i(rsp_ready), .rsp_write_o(rsp_write), .rsp_tag_o(rsp_tag),
    .rsp_data_o(rsp_data), .rsp_err_o(rsp_err), .idle_o(idle),
    .req_tx(req_if), .snp_rx(snp_if), .rsp_rx(rsp_in_if), .rsp_tx(rsp_out_if), .dat_rx(dat_in_if), .dat_tx(dat_out_if)
  );

  rni_home_model #(.NODEID(HN_ID), .SEED(SEED * 7 + 5)) home (
    .clk(clk), .resetn(resetn), .req_rx(req_if), .rsp_tx(rsp_in_if), .dat_rx(dat_out_if), .dat_tx(dat_in_if)
  );

  rni_driver #(.NAME("RNI0"), .IDX(0), .SEED(SEED * 7 + 11), .TAGW(TAGW)) d (
    .clk(clk), .resetn(resetn),
    .req_valid(req_valid), .req_ready(req_ready), .req_write(req_write), .req_addr(req_addr),
    .req_data(req_data), .req_be(req_be), .req_tag(req_tag),
    .rsp_valid(rsp_valid), .rsp_ready(rsp_ready), .rsp_write(rsp_write), .rsp_tag(rsp_tag),
    .rsp_data(rsp_data), .rsp_err(rsp_err), .idle(idle)
  );

  rni_chi_checker #(.NODEID(RNI_ID), .HNID(HN_ID), .NAME("RNI0")) c (
    .clk(clk), .resetn(resetn), .req(req_if), .snp(snp_if), .rsp_rx(rsp_in_if), .rsp_tx(rsp_out_if),
    .dat_rx(dat_in_if), .dat_tx(dat_out_if)
  );

  // white-box: what the rni went through. Tracker states by value (rni tstate_e:
  // 0 IDLE, 1 REQ, 2 WAIT, 3 RETRY, 4 WDAT, 5 DONE): Verilator 5.048 crashes on
  // u.T_* here when RNI_TRK is overridden
  localparam int ST_IDLE = 0, ST_RETRY = 3, ST_WDAT = 4;
  always @(posedge clk) if (resetn && sb != null) begin
    int nwd;
    nwd = 0;
    for (int k = 0; k < RNI_TRK; k++) begin
      if (int'(u.t_q[k].st) == ST_RETRY) sb.cov_hit("proto wb: a transaction waited for its P-credit");
      if (u.t_q[k].write && u.t_q[k].got_comp && !u.t_q[k].sent && int'(u.t_q[k].st) != ST_IDLE)
        sb.cov_hit("proto wb: Comp held while the data was not sent");
      if (int'(u.t_q[k].st) == ST_WDAT) nwd++;
    end
    if (nwd >= 2) sb.cov_hit("rni wb: a write waited for another write's data beats");
    if (u.txq_v && !u.txq_rdy) sb.cov_hit("proto: RN-I waited for a REQ credit");
    if (u.txd_v && !u.txd_rdy) sb.cov_hit("proto: RN-I waited for a DAT credit");
  end

  // ---------------------------------------------------------------- knobs
  function automatic void base_knobs();
    sb.hot_n = 4; sb.hot_pct = 50; sb.op_timeout = 2000;
    home.reset_knobs();
    d.reset_knobs();
  endfunction

  function automatic void randomize_knobs(int rd);
    tb_rng r;
    base_knobs();
    r = sb.trng;
    home.k_retry_pct      = r.chance(70) ? r.range(5, 50) : 0;
    home.k_early_pcrd_pct = r.range(0, 100);
    home.k_err_pct        = r.chance(40) ? r.range(2, 15) : 0;
    home.k_sep_pct        = r.range(0, 100);
    home.k_alt_pct        = r.range(0, 60);
    home.k_cr_pct         = r.chance(50) ? 100 : r.range(10, 90);
    home.k_cr_cap         = r.range(1, 6);
    if (r.chance(20)) begin home.k_cr_cap = 1; home.k_cr_pct = r.range(2, 8); end   // slow link: one credit, rarely returned
    home.k_lat_max        = r.range(0, 20);
    home.k_hold_pct       = r.chance(50) ? 0 : r.range(5, 60);
    foreach (home.k_wmode[i]) home.k_wmode[i] = r.range(0, 10);
    if (rd < 4) begin foreach (home.k_wmode[i]) home.k_wmode[i] = 0; home.k_wmode[rd] = 10; end   // each write variant alone once
    d.k_out       = r.chance(20) ? 1 : r.range(2, 16);
    d.k_wr_pct    = r.range(10, 90);
    d.k_priv_pct  = r.range(0, 80);
    d.k_issue_pct = r.range(30, 100);
    d.k_rsp_pct   = r.chance(60) ? 100 : r.range(20, 90);
    d.k_same_pct  = r.range(0, 50);
  endfunction

  task automatic issue_cmd(input int c, input int arg, input string what);
    int unsigned t;
    tb_info($sformatf("TOP: start %s", what));
    sb.agents_done = 0; sb.cmd = c; sb.cmd_arg = arg; sb.cmd_seq++;
    t = 0;
    while (sb.agents_done < 1 && t < CMD_TIMEOUT_CYCLES) begin @(posedge clk); t++; end
    if (sb.agents_done < 1) begin
      sb.n_timeout++;
      sb.err("TIMEOUT", $sformatf("TOP: %s did not finish within %0d cycles", what, CMD_TIMEOUT_CYCLES));
    end else tb_info($sformatf("TOP: done  %s (%0d cycles, failures so far %0d)", what, t, sb.total_failures()));
  endtask

  function automatic void need(string k);
    if (sb.cov_get(k) == 0)
      sb.err("COVERAGE", $sformatf("never reached: \"%s\" - the run did not test this, so a pass proves nothing about it", k));
  endfunction

  initial begin
    chi_tb_pkg::chi_scoreboard s;
    log_init(LOG_MODE, VERBOSE);
    s = new(1, 1, 6, 0);
    s.trng = new(SEED ^ 32'h5EED_0003);
    for (int i = 1; i <= 16; i++) s.pool.push_back((addr_t'(i) << 16) | (addr_t'(int'(i % 3)) << 6));
    sb = s;
    base_knobs();
    $display("=== TB_rni_proto: SEED=%0d RNI_TRK=%0d rounds=%0d x %0d ===", SEED, RNI_TRK, NUM_ROUNDS, OPS_PER_ROUND);

    resetn = 0;
    repeat (10) @(posedge clk);
    resetn = 1;
    repeat (5) @(posedge clk);

    for (int rd = 0; rd < NUM_ROUNDS; rd++) begin
      randomize_knobs(rd);
      issue_cmd(CMD_RANDOM, OPS_PER_ROUND, $sformatf("round %0d", rd));
    end
    issue_cmd(CMD_FLUSH, 0, "flush");
    repeat (200) @(posedge clk);

    sb.final_memory_check();
    if (c.open_txn != 0 || !idle) sb.err("DUT_STATE", $sformatf("end of test: %0d transaction(s) open on the bus, idle_o=%0b", c.open_txn, idle));
    if (home.open_cnt() != 0) sb.err("DUT_STATE", $sformatf("end of test: the home model still has %0d thing(s) open", home.open_cnt()));
    if (CHECK_COVERAGE) begin
      need("proto: PCrdGrant before its RetryAck");
      need("proto: RetryAck, then PCrdGrant");
      need("rni: request sent again after RetryAck + PCrdGrant");
      need("proto: ReadOnce data with DERR");
      need("proto: DataSepResp");
      need("proto: read beats out of order");
      if (RNI_TRK >= 2) need("proto: beats of two reads due together");   // one tracker: cannot happen
      need("proto: DBIDResp from another SrcID");
      need("proto: write Comp with NDERR");
      need("proto: DBIDResp, data, then Comp");
      need("proto: DBIDResp then Comp, before the data");
      need("proto: Comp before DBIDResp");
      need("proto: CompDBIDResp");
      need("proto: RN-I waited for a REQ credit");
      need("proto: RN-I waited for a DAT credit");
      if (RNI_TRK >= 2) need("rni wb: a write waited for another write's data beats");   // one tracker: cannot happen
      need("proto wb: a transaction waited for its P-credit");
      need("proto wb: Comp held while the data was not sent");
      need("rni: private line read back exactly");
      need("rni: read answered with RespErr");
      need("rni: write answered with RespErr");
    end
    sb.final_report(SEED);
    $display("  home: %0d RetryAck (%0d PCrdGrant first), %0d DataSepResp, %0d DERR, %0d NDERR, %0d DBIDResp from another SrcID, write variants %0d/%0d/%0d/%0d",
             home.n_retry, home.n_pcrd_early, home.n_sep, home.n_derr, home.n_nderr, home.n_alt,
             home.n_wmode[0], home.n_wmode[1], home.n_wmode[2], home.n_wmode[3]);
    $display("  rni : %0d ReadOnce, %0d WriteUniqueFull, %0d WriteUniquePtl, %0d private exact checks, %0d RespErr, %0d out of order",
             d.n_rd, d.n_wuf, d.n_wup, d.n_priv_chk, d.n_err, d.n_ooo);
    if (sb.total_failures() == 0) $display("*** RN-I PROTOCOL REGRESSION: ALL CHECKS PASSED (seed=%0d) ***", SEED);
    else $display("*** RN-I PROTOCOL REGRESSION: %0d FAILURES (seed=%0d) - rerun with this SEED to reproduce ***", sb.total_failures(), SEED);
    $finish;
  end

  initial begin
    repeat (OVERALL_TIMEOUT_CYCLES) @(posedge clk);
    tb_err("TIMEOUT", "TOP: did not finish");
    $display("*** RN-I PROTOCOL REGRESSION: GLOBAL TIMEOUT (seed=%0d) ***", SEED);
    $finish;
  end
endmodule
