`timescale 1ns/1ps
// =============================================================================
// TB_rni - the RTL RN-I next to an RTL RN-F and a behavioural RN-F, all on the
//          same lines of the RTL HN-F (through the XP).
//
//   RN 0 : rnf_dcache (RTL), core side driven by rnf_core_driver
//   RN 1 : rnf_model  (behavioural), random CHI traffic
//   RN 2.. 2+NRNI-1 : rni (RTL), requester side driven by rni_driver
//   HN-F : RTL, SNOOPABLE = the two RN-Fs only; SN-F : snf_model
//
// The RN-Is read (ReadOnce) and write (WriteUniqueFull / Ptl) whole lines
// the RN-Fs hold clean or dirty, so the HN-F snoops the RN-Fs for them: the
// coherence cases of gpu/GPU.md section 11.
//
// Checking:
//   * chi_tb_pkg scoreboard: every read (RN-F and RN-I) returns a legal
//     value, SWMR on the mirrored line states, memory image at the end
//   * rni_driver: byte-exact copy of the RN-I's private lines: a read returns
//     the bytes of the writes accepted before it (the RN-I's same-line order)
//   * rni_chi_checker on every RN-I, rnf_chi_checker on the dcache
//   * the RN-I is never snooped (its checker, and the rni's own check), also
//     with SF_BROADCAST = 1
//   * coverage: every case below must have been reached (CHECK_COVERAGE)
//
// Sequence: directed profiles (one hot line, private lines with same-line
// stress, error responses, slow response consumer), NUM_ROUNDS random rounds, optional mid-traffic
// resets, then the flush and the final checks.
// =============================================================================
module TB_rni;
  import chi_pkg::*;
  import common_pkg::*;
  import tshr_flit_pkg::*;
  import chi_tb_pkg::*;
  import rnf_tb_pkg::*;

  parameter int SEED                   = 1;
  parameter int LOG_MODE               = 3;
  parameter int VERBOSE                = 1;
  parameter int NRNI                   = 2;        // RN-Is (1 or 2: NGPU)
  parameter int RNI_TRK                = 4;        // transactions in flight per RN-I (GPU_MEM_LINES)
  parameter int NUM_TRACKERS           = 4;        // HN-F
  parameter bit SF_BROADCAST           = 0;
  parameter bit CHECK_COVERAGE         = 1;
  parameter int NUM_ROUNDS             = 10;
  parameter int OPS_PER_ROUND          = 60;
  parameter bit RANDOMIZE_KNOBS        = 1;
  parameter int MID_RESETS             = 0;
  parameter int SETS                   = 16;
  parameter int WAYS                   = 4;
  parameter int NUM_MSHR               = 4;
  parameter int CMD_TIMEOUT_CYCLES     = 400000;
  parameter int OVERALL_TIMEOUT_CYCLES = 16000000;

  localparam int       NRNF  = 2;
  localparam int       NRN   = NRNF + NRNI;
  localparam node_id_e HN_ID = 7'h40;
  localparam node_id_e SN_ID = 7'h00;
  localparam int       AW    = 39;
  localparam int       DW    = 64;
  localparam int       IW    = 4;
  localparam int       TAGW  = 4;
  localparam logic [MAX_NODES-1:0] SNP_MASK = MAX_NODES'((1 << NRNF) - 1);   // the RN-Is cannot be snooped

  logic clk    = 0;
  logic resetn = 0;
  always #5 clk = ~clk;

  // the rni's tracker states (tstate_e), by value: Verilator 5.048 cannot reference
  // the rni's enum items from here in every parameterization
  localparam int ST_IDLE = 0, ST_WDAT = 4;

  // ---------------------------------------------------------------- interfaces
  chi_req rn_req_if    [NRN]();
  chi_snp rn_snp_if    [NRN]();
  chi_rsp rn_rsp_rx_if [NRN]();   // XP rn_rsp_rx: from the RN
  chi_rsp rn_rsp_tx_if [NRN]();   // XP rn_rsp_tx: to the RN
  chi_dat rn_dat_rx_if [NRN]();
  chi_dat rn_dat_tx_if [NRN]();

  chi_req hn_req_if    [1]();
  chi_snp hn_snp_if    [1]();
  chi_rsp hn_rsp_tx_if [1](), hn_rsp_rx_if [1]();
  chi_dat hn_dat_tx_if [1](), hn_dat_rx_if [1]();

  chi_req snf_req_if();
  chi_rsp snf_rsp_if();
  chi_dat snf_dat_tx_if(), snf_dat_rx_if();

  rnf_core_if #(.AddrSize(AW), .MaxAccessWidth(DW), .ReqIdxWidth(IW)) core_if();

  // ---------------------------------------------------------------- XP + HN-F
  xp #(
    .NRN    (NRN),
    .NHN    (1),
    .RN_NID (NID_SEQ1),
    .HN_NID ({{(MAX_NODES - 1){7'h00}}, HN_ID}),
    .HN_COH ({{(MAX_NODES - 1){1'b0}}, 1'b1})
  ) xp (
    .clk(clk), .resetn(resetn),
    .rn_req(rn_req_if), .rn_snp(rn_snp_if), .rn_rsp_rx(rn_rsp_rx_if), .rn_rsp_tx(rn_rsp_tx_if),
    .rn_dat_rx(rn_dat_rx_if), .rn_dat_tx(rn_dat_tx_if),
    .hn_req(hn_req_if), .hn_snp(hn_snp_if), .hn_rsp_tx(hn_rsp_tx_if), .hn_rsp_rx(hn_rsp_rx_if),
    .hn_dat_tx(hn_dat_tx_if), .hn_dat_rx(hn_dat_rx_if)
  );

  HN_F #(
    .NUM_TRACKERS(NUM_TRACKERS), .NUM_RNF(NRN), .AddrWidth(39), .DataWidth(128), .CacheLineWidth(512),
    .TxCreditMax(15), .SF_BROADCAST(SF_BROADCAST), .SNOOPABLE(SNP_MASK),
    .NODEID(HN_ID), .SNFID(SN_ID), .RNF_NID(NID_SEQ1)
  ) hnf (
    .clk(clk), .resetn(resetn),
    .req_rx(hn_req_if[0]), .snp_tx(hn_snp_if[0]), .rsp_rx(hn_rsp_tx_if[0]), .rsp_tx(hn_rsp_rx_if[0]),
    .dat_rx(hn_dat_tx_if[0]), .dat_tx(hn_dat_rx_if[0]),
    .snf_req(snf_req_if), .snf_rsp(snf_rsp_if), .snf_dat_tx(snf_dat_tx_if), .snf_dat_rx(snf_dat_rx_if)
  );

  snf_model #(.NAME("SNF"), .IDX(0), .NODEID(SN_ID), .SEED(SEED * 7 + 3)) snf (
    .clk(clk), .resetn(resetn), .req_rx(snf_req_if), .rsp_tx(snf_rsp_if), .dat_rx(snf_dat_tx_if), .dat_tx(snf_dat_rx_if)
  );

  // ---------------------------------------------------------------- RN 0: RTL dcache + core driver
  logic is_req_ack, is_dat_v, is_dat_id, is_dat_err;
  logic [1:0]   is_dat_beat;
  logic [127:0] is_dat;
  rnf_dcache #(
    .NODEID(7'h01), .HNID(HN_ID), .AddrSize(AW), .MaxAccessWidth(DW), .ReqIdxWidth(IW),
    .SETS(SETS), .WAYS(WAYS), .NUM_MSHR(NUM_MSHR), .FAST_LD(1), .ISIDE(0)
  ) dut (
    .clk(clk), .resetn(resetn), .core(core_if),
    .is_req_v_i(1'b0), .is_req_id_i(1'b0), .is_req_addr_i('0), .is_req_ack_o(is_req_ack),
    .is_dat_v_o(is_dat_v), .is_dat_id_o(is_dat_id), .is_dat_beat_o(is_dat_beat), .is_dat_o(is_dat), .is_dat_err_o(is_dat_err),
    .req_tx(rn_req_if[0]), .snp_rx(rn_snp_if[0]), .rsp_rx(rn_rsp_tx_if[0]), .rsp_tx(rn_rsp_rx_if[0]),
    .dat_rx(rn_dat_tx_if[0]), .dat_tx(rn_dat_rx_if[0])
  );

  rnf_core_driver #(
    .NAME("RNF0"), .IDX(0), .SEED(SEED * 7 + 1), .AddrSize(AW), .MaxAccessWidth(DW), .ReqIdxWidth(IW),
    .OPS_MULT(2), .NC_PCT(0), .PRIV_PCT(25), .MAX_OUT(16), .LA_PCT(50)
  ) drv (.clk(clk), .resetn(resetn), .core(core_if));

  rnf_chi_checker #(.NODEID(7'h01), .HNID(HN_ID), .NAME("RNF0")) chk (
    .clk(clk), .resetn(resetn), .core(core_if),
    .req(rn_req_if[0]), .snp(rn_snp_if[0]), .rsp_rx(rn_rsp_tx_if[0]), .rsp_tx(rn_rsp_rx_if[0]),
    .dat_rx(rn_dat_tx_if[0]), .dat_tx(rn_dat_rx_if[0])
  );

  // ---------------------------------------------------------------- RN 1: behavioural
  rnf_model #(.NODEID(7'h02), .HNID(HN_ID), .NAME("RNF1"), .IDX(1), .SEED(SEED * 7 + 2)) rnf1 (
    .clk(clk), .resetn(resetn),
    .req_tx(rn_req_if[1]), .snp_rx(rn_snp_if[1]), .rsp_rx(rn_rsp_tx_if[1]), .rsp_tx(rn_rsp_rx_if[1]),
    .dat_rx(rn_dat_tx_if[1]), .dat_tx(rn_dat_rx_if[1])
  );

  // ---------------------------------------------------------------- RN 2..: the RN-Is
  logic               ri_req_valid [NRNI], ri_req_ready [NRNI], ri_req_write [NRNI];
  logic [AW-1:0]      ri_req_addr  [NRNI];
  logic [511:0]       ri_req_data  [NRNI], ri_rsp_data [NRNI];
  logic [63:0]        ri_req_be    [NRNI];
  logic [TAGW-1:0]    ri_req_tag   [NRNI], ri_rsp_tag [NRNI];
  logic               ri_rsp_valid [NRNI], ri_rsp_ready [NRNI], ri_rsp_write [NRNI], ri_rsp_err [NRNI], ri_idle [NRNI];

  for (genvar g = 0; g < NRNI; g++) begin : gen_rni
    localparam node_id_e NID = node_id_e'(NRNF + 1 + g);
    rni #(.NODEID(NID), .HNID(HN_ID), .AddrSize(AW), .NUM_TRK(RNI_TRK), .TAGW(TAGW)) u (
      .clk(clk), .resetn(resetn),
      .req_valid_i(ri_req_valid[g]), .req_ready_o(ri_req_ready[g]), .req_write_i(ri_req_write[g]),
      .req_addr_i(ri_req_addr[g]), .req_data_i(ri_req_data[g]), .req_be_i(ri_req_be[g]), .req_tag_i(ri_req_tag[g]),
      .rsp_valid_o(ri_rsp_valid[g]), .rsp_ready_i(ri_rsp_ready[g]), .rsp_write_o(ri_rsp_write[g]),
      .rsp_tag_o(ri_rsp_tag[g]), .rsp_data_o(ri_rsp_data[g]), .rsp_err_o(ri_rsp_err[g]), .idle_o(ri_idle[g]),
      .req_tx(rn_req_if[NRNF + g]), .snp_rx(rn_snp_if[NRNF + g]), .rsp_rx(rn_rsp_tx_if[NRNF + g]),
      .rsp_tx(rn_rsp_rx_if[NRNF + g]), .dat_rx(rn_dat_tx_if[NRNF + g]), .dat_tx(rn_dat_rx_if[NRNF + g])
    );
    rni_driver #(.NAME($sformatf("RNI%0d", g)), .IDX(NRNF + g), .SEED(SEED * 7 + 11 + g), .TAGW(TAGW),
                 .PRIV_BASE(16'h0080 + 16'h0010 * g)) d (
      .clk(clk), .resetn(resetn),
      .req_valid(ri_req_valid[g]), .req_ready(ri_req_ready[g]), .req_write(ri_req_write[g]), .req_addr(ri_req_addr[g]),
      .req_data(ri_req_data[g]), .req_be(ri_req_be[g]), .req_tag(ri_req_tag[g]),
      .rsp_valid(ri_rsp_valid[g]), .rsp_ready(ri_rsp_ready[g]), .rsp_write(ri_rsp_write[g]), .rsp_tag(ri_rsp_tag[g]),
      .rsp_data(ri_rsp_data[g]), .rsp_err(ri_rsp_err[g]), .idle(ri_idle[g])
    );
    rni_chi_checker #(.NODEID(NID), .HNID(HN_ID), .NAME($sformatf("RNI%0d", g))) c (
      .clk(clk), .resetn(resetn),
      .req(rn_req_if[NRNF + g]), .snp(rn_snp_if[NRNF + g]), .rsp_rx(rn_rsp_tx_if[NRNF + g]),
      .rsp_tx(rn_rsp_rx_if[NRNF + g]), .dat_rx(rn_dat_tx_if[NRNF + g]), .dat_tx(rn_dat_rx_if[NRNF + g])
    );

    // white-box: a write is ordered when the rni gets its Comp (see rni_driver.write_comp)
    // sampled at the negedge: the Comp is registered, its response not yet taken.
    logic wcomp_q [RNI_TRK];
    always @(negedge clk) begin
      for (int k = 0; k < RNI_TRK; k++) begin
        logic now;
        now = resetn && int'(u.t_q[k].st) != ST_IDLE && u.t_q[k].write && u.t_q[k].got_comp;
        if (now && !wcomp_q[k] && sb != null) d.write_comp(int'(u.t_q[k].tag), {u.t_q[k].line, 6'b0}, u.t_q[k].err);
        wcomp_q[k] = now;
      end
    end

    // white-box coverage of the rni
    always @(posedge clk) if (resetn && sb != null) begin
      int nopen, nwd;
      nopen = 0; nwd = 0;
      for (int k = 0; k < RNI_TRK; k++) begin
        if (int'(u.t_q[k].st) != ST_IDLE) nopen++;
        if (int'(u.t_q[k].st) == ST_WDAT) nwd++;
      end
      if (nopen == RNI_TRK) sb.cov_hit("rni wb: every tracker open");
      if (nwd >= 2) sb.cov_hit("rni wb: a write waited for another write's data beats");
      if (u.accept && u.rsp_valid_o && !u.rsp_ready_i) sb.cov_hit("rni wb: request accepted while a response waits");
      if (u.rq_sent && u.accept) sb.cov_hit("rni wb: request accepted while another is sent");
      if (u.rxd_v && u.rxr_v) sb.cov_hit("rni wb: data and a response arrive in one cycle");
    end
  end

  // two RN-Is with a request open on the same line
  if (NRNI >= 2) begin : gen_two
    always @(posedge clk) if (resetn && sb != null) begin
      for (int a = 0; a < RNI_TRK; a++)
        for (int b = 0; b < RNI_TRK; b++)
          if (int'(gen_rni[0].u.t_q[a].st) != ST_IDLE && int'(gen_rni[1].u.t_q[b].st) != ST_IDLE &&
              gen_rni[0].u.t_q[a].line == gen_rni[1].u.t_q[b].line)
            sb.cov_hit("rni: two RN-Is with requests open on one line");
    end
  end

  // ---------------------------------------------------------------- dcache state mirror (as in Tb_RNF)
  function automatic cstate_e to_cstate(cache_state_e s);
    case (s)
      CS_SC:   return ST_SC;
      CS_UC:   return ST_UC;
      CS_UD:   return ST_UD;
      CS_SD:   return ST_SD;
      default: return ST_I;
    endcase
  endfunction

  always @(posedge clk) begin
    if (resetn && sb != null) begin
      if (dut.tag_we) begin
        addr_t a;
        a = addr_t'({dut.tag_tag, dut.tag_set, 6'b0});
        sb.set_state(0, a, to_cstate(dut.tag_st));
        sb.check_swmr(a, "RNF0", {"dcache line -> ", dut.tag_st.name()});
      end
      if (dut.pa_st_we) begin
        addr_t a;
        a = addr_t'({dut.pa_tag[dut.pa_st_way], dut.pa_st_set, 6'b0});
        sb.set_state(0, a, ST_UD);
        sb.check_swmr(a, "RNF0", "dcache line -> CS_UD (store hit, pipeline)");
      end
    end
  end

  // ---------------------------------------------------------------- knobs
  function automatic void base_knobs();
    sb.rx_cr_cap = 15;  sb.rx_cr_pct = 100; sb.snp_lat_max = 6; sb.bubble_pct = 0;
    sb.op_timeout = 2000; sb.max_out = 4; sb.ack_lat_max = 3;
    sb.dat_interleave = 0; sb.dat_shuffle = 0; sb.compack_readonce = 0; sb.compack_write = 0; sb.wb_race = 1;
    sb.snf_lat_max = 4; sb.snf_slow_pct = 0; sb.snf_err_pct = 0; sb.snf_retry_pct = 0;
    sb.snf_comp_first_pct = 0; sb.snf_early_comp_pct = 0; sb.snf_pcrd_early_pct = 0; sb.snf_pcrd_types = 4;
    sb.snp_opt_data_pct = 0; sb.zero_be_pct = 0; sb.nc_multi = 0; sb.unaligned_pct = 0;
    sb.hot_n = 4; sb.hot_pct = 50; sb.scn_ops = 40; sb.txid_mode = 0;
    sb.partial_states = 1;
    sb.err_line.delete();
    sb.default_weights();
    drv.reset_knobs();
    drv.k_nc_pct = 0;
    for (int g = 0; g < NRNI; g++) rni_knobs_reset(g);
  endfunction

  // the RN-I drivers' knobs (a generate scope cannot be indexed by a variable)
  function automatic void rni_knobs_reset(int g);
    if (g == 0) gen_rni[0].d.reset_knobs();
    if (NRNI >= 2 && g == 1) gen_rni[NRNI - 1].d.reset_knobs();
  endfunction

  function automatic void rni_knobs_rand(int g, tb_rng r);
    int unsigned o, w, p, i, rp, s, f, wd, z;
    o  = r.chance(20) ? 1 : r.range(2, 16);
    w  = r.range(10, 90); p = r.range(0, 60); i = r.range(20, 100); rp = r.chance(60) ? 100 : r.range(20, 90);
    s  = r.range(0, 40);  f = r.range(0, 60); wd = r.range(0, 100 - f); z = r.chance(30) ? r.range(1, 10) : 0;
    if (g == 0) begin
      gen_rni[0].d.k_out = o; gen_rni[0].d.k_wr_pct = w; gen_rni[0].d.k_priv_pct = p; gen_rni[0].d.k_issue_pct = i;
      gen_rni[0].d.k_rsp_pct = rp; gen_rni[0].d.k_same_pct = s; gen_rni[0].d.k_full_pct = f;
      gen_rni[0].d.k_word_pct = wd; gen_rni[0].d.k_zero_pct = z;
    end
    if (NRNI >= 2 && g == 1) begin
      gen_rni[NRNI - 1].d.k_out = o; gen_rni[NRNI - 1].d.k_wr_pct = w; gen_rni[NRNI - 1].d.k_priv_pct = p;
      gen_rni[NRNI - 1].d.k_issue_pct = i; gen_rni[NRNI - 1].d.k_rsp_pct = rp; gen_rni[NRNI - 1].d.k_same_pct = s;
      gen_rni[NRNI - 1].d.k_full_pct = f; gen_rni[NRNI - 1].d.k_word_pct = wd; gen_rni[NRNI - 1].d.k_zero_pct = z;
    end
  endfunction

  function automatic void randomize_knobs();
    tb_rng r;
    base_knobs();
    if (!RANDOMIZE_KNOBS) return;
    r = sb.trng;
    sb.rx_cr_cap      = r.range(1, 15);
    sb.rx_cr_pct      = r.chance(70) ? 100 : r.range(20, 90);
    sb.snp_lat_max    = r.range(0, 10);
    sb.bubble_pct     = r.chance(60) ? 0 : r.range(5, 30);
    sb.max_out        = r.range(1, 4);
    sb.ack_lat_max    = r.chance(70) ? r.range(0, 5) : r.range(6, 30);
    sb.dat_interleave = r.chance(30);
    sb.dat_shuffle    = r.chance(30);
    sb.snf_lat_max    = r.range(0, 8);
    sb.snf_slow_pct   = r.chance(75) ? 0 : r.range(5, 25);
    sb.snf_retry_pct  = r.chance(65) ? 0 : r.range(5, 40);
    sb.snf_pcrd_types = r.range(1, 16);
    sb.hot_n          = r.range(1, 4);
    sb.hot_pct        = r.range(20, 90);
    sb.compack_readonce = r.chance(40);
    sb.compack_write    = r.chance(40);
    if (r.chance(40)) sb.snf_comp_first_pct = r.range(5, 40);
    if (r.chance(40)) sb.snf_early_comp_pct = r.range(5, 60);
    if (r.chance(50)) sb.snf_pcrd_early_pct = r.range(10, 70);
    if (r.chance(40)) sb.snp_opt_data_pct   = r.range(10, 60);
    if (r.chance(30)) sb.txid_mode     = int'(r.range(1, 3));
    if (r.chance(30)) sb.zero_be_pct   = r.range(5, 30);
    if (r.chance(40)) sb.unaligned_pct = r.range(10, 60);
    sb.partial_states = r.chance(80);
    case (r.range(0, 9))
      0:       drv.k_out_lim = 1;
      1, 2:    drv.k_out_lim = r.range(2, 4);
      default: drv.k_out_lim = r.range(4, 16);
    endcase
    drv.k_store_pct = r.range(20, 80);
    drv.k_priv_pct  = r.range(10, 50);
    drv.k_gap_max   = r.range(0, 10);
    for (int g = 0; g < NRNI; g++) rni_knobs_rand(g, r);
  endfunction

  // directed profiles for the RN-Is
  function automatic void apply_profile(int id);
    base_knobs();
    case (id)
      0: begin          // one hot line: every agent on pool[0]
        sb.hot_n = 1; sb.hot_pct = 95; drv.k_priv_pct = 5;
        for (int g = 0; g < NRNI; g++) begin rni_knobs_reset(g); end
        gen_rni[0].d.k_priv_pct = 0;
        if (NRNI >= 2) gen_rni[NRNI - 1].d.k_priv_pct = 0;
      end
      1: begin          // private lines, back-to-back same-line requests, slow responses
        gen_rni[0].d.k_priv_pct = 90; gen_rni[0].d.k_same_pct = 60; gen_rni[0].d.k_rsp_pct = 40;
        if (NRNI >= 2) begin gen_rni[NRNI - 1].d.k_priv_pct = 90; gen_rni[NRNI - 1].d.k_same_pct = 60; end
        sb.snf_slow_pct = 40; sb.snf_lat_max = 12;
      end
      2: begin          // error responses on a private line of RNI0
        sb.err_line[line_of(gen_rni[0].d.priv[0])] = 1;
        gen_rni[0].d.k_priv_pct = 90; gen_rni[0].d.k_same_pct = 0;
      end
      3: begin          // the RN-Fs hold the hot lines dirty: writes and reads by everyone, many in flight
        sb.hot_n = 2; sb.hot_pct = 90; drv.k_store_pct = 80; drv.k_priv_pct = 5;
        gen_rni[0].d.k_priv_pct = 0; gen_rni[0].d.k_out = 16; gen_rni[0].d.k_issue_pct = 100;
        if (NRNI >= 2) begin gen_rni[NRNI - 1].d.k_priv_pct = 0; gen_rni[NRNI - 1].d.k_out = 16; end
      end
      4: begin          // write bursts to different lines: several DBIDs at once, writes queue for the DAT channel
        gen_rni[0].d.k_wr_pct = 100; gen_rni[0].d.k_priv_pct = 100; gen_rni[0].d.k_same_pct = 0;
        gen_rni[0].d.k_issue_pct = 100; gen_rni[0].d.k_out = 16;
        if (NRNI >= 2) begin
          gen_rni[NRNI - 1].d.k_wr_pct = 100; gen_rni[NRNI - 1].d.k_priv_pct = 100; gen_rni[NRNI - 1].d.k_same_pct = 0;
          gen_rni[NRNI - 1].d.k_issue_pct = 100;
        end
      end
      5: begin          // slow consumer: responses mostly held while new requests keep arriving
        // shared lines only (no private-read or same-line holds); one tracker kept free,
        // since a held response keeps its tracker
        gen_rni[0].d.k_priv_pct = 0; gen_rni[0].d.k_same_pct = 0; gen_rni[0].d.k_issue_pct = 100;
        gen_rni[0].d.k_rsp_pct  = 15;
        gen_rni[0].d.k_out      = (RNI_TRK > 2) ? RNI_TRK - 1 : RNI_TRK;
        if (NRNI >= 2) begin
          gen_rni[NRNI - 1].d.k_priv_pct = 0; gen_rni[NRNI - 1].d.k_same_pct = 0; gen_rni[NRNI - 1].d.k_issue_pct = 100;
          gen_rni[NRNI - 1].d.k_rsp_pct  = 15;
          gen_rni[NRNI - 1].d.k_out      = (RNI_TRK > 2) ? RNI_TRK - 1 : RNI_TRK;
        end
      end
      default: ;
    endcase
  endfunction

  // ---------------------------------------------------------------- reset / commands
  task automatic apply_reset(input string why);
    int unsigned t;
    tb_info($sformatf("TOP: reset (%s)", why));
    resetn = 0;
    sb.epoch++;
    sb.on_reset();
    repeat (10) @(posedge clk);
    resetn = 1;
    repeat (5) @(posedge clk);
    t = 0;
    while (sb.agents_done < NRN && t < 5000) begin @(posedge clk); t++; end
  endtask

  task automatic start_cmd(input int c, input int arg, input string what);
    tb_info($sformatf("TOP: start %s", what));
    sb.agents_done = 0;
    sb.rop_stop    = 0;
    sb.cmd         = c;
    sb.cmd_arg     = arg;
    sb.cmd_seq++;
  endtask

  task automatic issue_cmd(input int c, input int arg, input string what);
    int unsigned t;
    start_cmd(c, arg, what);
    t = 0;
    while (sb.agents_done < NRN && t < CMD_TIMEOUT_CYCLES) begin @(posedge clk); t++; end
    if (sb.agents_done < NRN) begin
      sb.n_timeout++;
      sb.err("TIMEOUT", $sformatf("TOP: %s did not finish within %0d cycles (%0d/%0d agents done) - resetting",
                                  what, CMD_TIMEOUT_CYCLES, sb.agents_done, NRN));
      apply_reset("command timeout");
    end else begin
      tb_info($sformatf("TOP: done  %s (%0d cycles, failures so far %0d)", what, t, sb.total_failures()));
    end
  endtask

  task automatic issue_cmd_reset_mid(input int arg, input string what);
    int unsigned t, d;
    start_cmd(CMD_RANDOM, arg, what);
    d = sb.trng.range(20, 600);
    t = 0;
    while (sb.agents_done < NRN && t < d) begin @(posedge clk); t++; end
    apply_reset($sformatf("mid-traffic reset after %0d cycles", t));
  endtask

  // ---------------------------------------------------------------- coverage
  function automatic void need(string k);
    if (sb.cov_get(k) == 0)
      sb.err("COVERAGE", $sformatf("never reached: \"%s\" - the run did not test this, so a pass proves nothing about it", k));
  endfunction

  function automatic void check_coverage();
    string ops [3] = '{"ReadOnce", "WriteUniqueFull", "WriteUniquePtl"};
    if (!CHECK_COVERAGE) begin tb_info("TOP: coverage not checked (CHECK_COVERAGE=0)"); return; end
    foreach (ops[i]) begin
      need($sformatf("rni: %s of a line an RN-F holds dirty", ops[i]));
      need($sformatf("rni: %s of a line an RN-F holds clean", ops[i]));
    end
    need("rni: ReadOnce");
    need("rni: write ordered at its Comp, before its response was taken");
    need("rni: WriteUniqueFull");
    need("rni: WriteUniquePtl");
    need("rni: WriteUniquePtl with no byte enabled");
    need("rni: request while another agent's write is in flight on the line");
    need("rni: request held back by an open request to its line");
    need("rni: response held (rsp_ready low)");
    need("rni: 2+ requests in flight");
    need("rni: private line read back exactly");
    need("rni: read answered with RespErr");
    need("rni: write answered with RespErr");
    need("rni wb: every tracker open");
    // "rni wb: a write waited for another write's data beats" is counted, not required: whether two
    // DBIDResps come within one write's 4 beats is the HN-F's timing (never with 8 trackers). TB_rni_proto requires it.
    if (RNI_TRK >= 2) begin            // one tracker: one transaction at a time, these cannot happen
      need("rni: response overtook an older request");
      need("rni wb: request accepted while a response waits");
      need("rni wb: request accepted while another is sent");
      need("rni wb: data and a response arrive in one cycle");
    end
    if (NRNI >= 2) need("rni: two RN-Is with requests open on one line");
  endfunction

  function automatic void report_rni();
    $display("  ---- RN-Is ----");
    if (NRNI >= 1)
      $display("  RNI0: %0d ReadOnce, %0d WriteUniqueFull, %0d WriteUniquePtl (%0d with no byte), %0d private exact checks, %0d RespErr, %0d out of order, up to %0d in flight, %0d cycles held back on its own open line",
               gen_rni[0].d.n_rd, gen_rni[0].d.n_wuf, gen_rni[0].d.n_wup, gen_rni[0].d.n_wzero, gen_rni[0].d.n_priv_chk,
               gen_rni[0].d.n_err, gen_rni[0].d.n_ooo, gen_rni[0].d.max_out, gen_rni[0].d.n_same_hold);
    if (NRNI >= 2)
      $display("  RNI1: %0d ReadOnce, %0d WriteUniqueFull, %0d WriteUniquePtl (%0d with no byte), %0d private exact checks, %0d RespErr, %0d out of order, up to %0d in flight, %0d cycles held back on its own open line",
               gen_rni[NRNI-1].d.n_rd, gen_rni[NRNI-1].d.n_wuf, gen_rni[NRNI-1].d.n_wup, gen_rni[NRNI-1].d.n_wzero, gen_rni[NRNI-1].d.n_priv_chk,
               gen_rni[NRNI-1].d.n_err, gen_rni[NRNI-1].d.n_ooo, gen_rni[NRNI-1].d.max_out, gen_rni[NRNI-1].d.n_same_hold);
  endfunction

  // ---------------------------------------------------------------- main sequence
  initial begin
    chi_tb_pkg::chi_scoreboard s;
    if (NRNI < 1 || NRNI > 2) $fatal(1, "TB_rni: NRNI=%0d: 1 or 2", NRNI);
    if (NUM_TRACKERS < NUM_MSHR)
      $fatal(1, "TB_rni: NUM_TRACKERS (%0d) < NUM_MSHR (%0d)", NUM_TRACKERS, NUM_MSHR);

    log_init(LOG_MODE, VERBOSE);
    s = new(NRN, 1, 6, 0);
    s.trng = new(SEED ^ 32'h5EED_0002);
    for (int i = 1; i <= 16; i++) s.pool.push_back((addr_t'(i) << 16) | (addr_t'(int'(i % 3)) << 6));
    for (int i = 0; i < 4; i++)   s.nc_pool.push_back(addr_t'(39'h20_0000) + (addr_t'(i) << 16));   // rnf_model's ReadNoSnp / WriteNoSnp
    s.flush_ci_rn = 1;
    sb = s;
    base_knobs();

    $display("=== TB_rni: SEED=%0d NRNI=%0d RNI_TRK=%0d NUM_TRACKERS=%0d SF_BROADCAST=%0d rounds=%0d x %0d ops mid_resets=%0d ===",
             SEED, NRNI, RNI_TRK, NUM_TRACKERS, SF_BROADCAST, NUM_ROUNDS, OPS_PER_ROUND, MID_RESETS);

    resetn = 0;
    repeat (10) @(posedge clk);
    resetn = 1;
    repeat (5) @(posedge clk);

    for (int p = 0; p <= 5; p++) begin
      apply_profile(p);
      issue_cmd(CMD_RANDOM, OPS_PER_ROUND, $sformatf("profile %0d", p));
    end
    for (int rd = 0; rd < NUM_ROUNDS; rd++) begin
      randomize_knobs();
      issue_cmd(CMD_RANDOM, OPS_PER_ROUND, $sformatf("random round %0d", rd));
    end
    if (MID_RESETS > 0) begin
      for (int rd = 0; rd < MID_RESETS; rd++) begin
        randomize_knobs();
        issue_cmd_reset_mid(OPS_PER_ROUND, $sformatf("reset round %0d", rd));
      end
      randomize_knobs();
      issue_cmd(CMD_RANDOM, OPS_PER_ROUND, "random round after the mid-traffic resets");
    end

    base_knobs();
    issue_cmd(CMD_REMOTE, RS_CLEAN_PRIV, "CleanInvalid on the dcache's private lines");
    issue_cmd(CMD_FLUSH, 0, "end-of-test flush");
    repeat (500) @(posedge clk);
    sb.final_memory_check();
    if (chk.open_txn != 0 || chk.open_snp != 0)
      sb.err("DUT_STATE", $sformatf("end of test: %0d request(s) and %0d snoop(s) of the dcache still open", chk.open_txn, chk.open_snp));
    if (gen_rni[0].c.open_txn != 0 || !ri_idle[0])
      sb.err("DUT_STATE", $sformatf("end of test: RNI0 has %0d transaction(s) open on the bus, idle_o=%0b", gen_rni[0].c.open_txn, ri_idle[0]));
    if (NRNI >= 2 && (gen_rni[NRNI-1].c.open_txn != 0 || !ri_idle[NRNI-1]))
      sb.err("DUT_STATE", $sformatf("end of test: RNI1 has %0d transaction(s) open on the bus, idle_o=%0b", gen_rni[NRNI-1].c.open_txn, ri_idle[NRNI-1]));
    check_coverage();

    sb.final_report(SEED);
    report_rni();
    if (sb.total_failures() == 0)
      $display("*** RN-I REGRESSION: ALL CHECKS PASSED (seed=%0d) ***", SEED);
    else
      $display("*** RN-I REGRESSION: %0d FAILURES (seed=%0d) - rerun with this SEED to reproduce ***", sb.total_failures(), SEED);
    $finish;
  end

  initial begin
    repeat (OVERALL_TIMEOUT_CYCLES) @(posedge clk);
    tb_err("TIMEOUT", $sformatf("TOP: regression did not finish within %0d cycles", OVERALL_TIMEOUT_CYCLES));
    if (sb != null) begin sb.final_report(SEED); report_rni(); end
    $display("*** RN-I REGRESSION: GLOBAL TIMEOUT (seed=%0d) ***", SEED);
    $finish;
  end

endmodule
