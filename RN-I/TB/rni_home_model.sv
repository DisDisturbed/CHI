`timescale 1ns/1ps
// =============================================================================
// rni_home_model - a behavioural home node for the RN-I protocol testbench
// (TB_rni_proto). It answers an rni directly (no XP) with every legal CHI
// variant the RTL HN-F never produces, chosen at random per transaction:
//
//   any request   RetryAck, with the PCrdGrant before or after it; the resend
//                 (AllowRetry = 0, the granted PCrdType) is never retried
//   ReadOnce      CompData or DataSepResp, 4 beats in random order, beats of
//                 several reads interleaved, sometimes RespErr = DERR
//   WriteUnique*  DBIDResp then Comp after the data, DBIDResp then Comp
//                 before the data, Comp before DBIDResp, or CompDBIDResp;
//                 sometimes from another SrcID (the data must go there);
//                 sometimes Comp with RespErr = NDERR (memory not written)
//   link          REQ / DAT credits granted slowly or in bursts (k_cr_pct),
//                 responses and data held back at random
//
// Memory is the scoreboard's SN-F image (sb.snf_line / snf_write): a write is
// applied when its last data beat arrives (not with NDERR).
// =============================================================================
module rni_home_model
  import chi_pkg::*;
  import common_pkg::*;
  import tshr_flit_pkg::*;
  import chi_tb_pkg::*;
#(
  parameter node_id_e NODEID = 7'h40,
  parameter node_id_e ALTID  = 7'h45,   // the other SrcID a DBIDResp may come from
  parameter int       SEED   = 1
) (
  input wire clk,
  input wire resetn,
  chi_req    req_rx,    // from the rni
  chi_rsp    rsp_tx,    // to the rni
  chi_dat    dat_rx,    // from the rni
  chi_dat    dat_tx     // to the rni
);
  // ---------------------------------------------------------------- knobs
  int unsigned k_retry_pct, k_early_pcrd_pct, k_err_pct, k_sep_pct, k_alt_pct, k_cr_pct, k_cr_cap, k_lat_max, k_hold_pct;
  int unsigned k_wmode [4];   // weights: DBID then Comp after data, DBID then Comp before data, Comp first, CompDBIDResp

  function automatic void reset_knobs();
    k_retry_pct = 0; k_early_pcrd_pct = 30; k_err_pct = 0; k_sep_pct = 30; k_alt_pct = 20;
    k_cr_pct = 100; k_cr_cap = 4; k_lat_max = 6; k_hold_pct = 0;
    foreach (k_wmode[i]) k_wmode[i] = 10;
  endfunction

  // ---------------------------------------------------------------- state
  typedef struct {
    logic [11:0] txnid;        // the rni's
    addr_t       a;
    req_opcode_e op;
    node_id_e    dsrc;         // SrcID of the DBIDResp: the data's TgtID
    bit          comp_after;   // Comp goes out when the data is in
    bit          nderr;
    logic [3:0]  beats;
    line_t       data;
    bemask_t     be;
  } wr_t;

  tb_rng       rng;
  // flits to send and the cycle each is due (parallel queues)
  local_rsp_flit_t rq_f [$];
  int unsigned     rq_at [$];
  local_dat_flit_t dq_f [$];
  int unsigned     dq_at [$];
  wr_t         wr [int];        // by DBID
  bit          retried [int];   // rni TxnIDs that got a RetryAck and must come back with AllowRetry = 0
  int unsigned cyc, req_cr, dat_cr, rsp_cr_rni, dat_cr_rni;
  int unsigned n_retry, n_pcrd_early, n_sep, n_derr, n_nderr, n_alt, n_wmode [4], n_intlv, n_ooo_beat;

  initial begin
    rng = new(SEED);
    reset_knobs();
    cyc = 0; req_cr = 0; dat_cr = 0; rsp_cr_rni = 0; dat_cr_rni = 0;
    n_retry = 0; n_pcrd_early = 0; n_sep = 0; n_derr = 0; n_nderr = 0; n_alt = 0; n_intlv = 0; n_ooo_beat = 0;
    foreach (n_wmode[i]) n_wmode[i] = 0;
  end

  function automatic void err(string m);
    sb.err("PROTOCOL", $sformatf("HOME: %s", m));
  endfunction

  function automatic int unsigned lat();
    return cyc + rng.range(1, k_lat_max + 1);
  endfunction

  function automatic void send_rsp(rsp_opcode_e op, logic [11:0] txnid, logic [11:0] dbid, node_id_e src,
                                   logic [1:0] rerr, logic [3:0] pct, int unsigned at);
    local_rsp_flit_t r;
    r = '0;
    r.tgtid = 7'h00; r.srcid = src; r.txnid = txnid; r.opcode = op; r.resperr = rerr;
    r.resp = RESP_I; r.dbid = dbid; r.pcrdttype = pct;
    rq_f.push_back(r);
    rq_at.push_back(at);
  endfunction

  function automatic int pick_wmode();
    int unsigned tot, r;
    tot = 0;
    foreach (k_wmode[i]) tot += k_wmode[i];
    if (tot == 0) return 0;
    r = rng.range(0, tot - 1);
    foreach (k_wmode[i]) begin if (r < k_wmode[i]) return i; r -= k_wmode[i]; end
    return 0;
  endfunction

  function automatic logic [11:0] new_dbid();
    logic [11:0] d;
    do d = 12'(rng.next()); while (wr.exists(int'(d)));
    return d;
  endfunction

  // ---------------------------------------------------------------- a request
  function automatic void on_req(local_req_flit_t f);
    int id;
    id = int'(f.txnid);
    if (f.allowretry == N) begin
      if (!retried.exists(id)) err($sformatf("TxnID %0d sent with AllowRetry = 0 without a RetryAck", id));
      else retried.delete(id);
    end else if (rng.chance(k_retry_pct)) begin
      logic [3:0] t;
      int unsigned ra, pa;
      t  = 4'(rng.range(0, 3));
      ra = lat();
      pa = rng.chance(k_early_pcrd_pct) ? cyc + 1 : ra + rng.range(1, 8);
      if (pa < ra) begin n_pcrd_early++; sb.cov_hit("proto: PCrdGrant before its RetryAck"); end
      else sb.cov_hit("proto: RetryAck, then PCrdGrant");
      send_rsp(RSP_RETRY_ACK, f.txnid, '0, NODEID, RESPERR_OK, t, ra);
      send_rsp(RSP_PCR_GRANT_ACK, '0, '0, NODEID, RESPERR_OK, t, pa);
      retried[id] = 1;
      n_retry++;
      return;
    end
    if (f.opcode == REQ_READ_ONCE) begin
      line_t       l;
      bit          derr, sep;
      int          ord [4];
      int unsigned t0;
      l    = sb.snf_line(f.addr);
      derr = rng.chance(k_err_pct);
      sep  = rng.chance(k_sep_pct);
      if (derr) begin n_derr++; sb.cov_hit("proto: ReadOnce data with DERR"); end
      if (sep)  begin n_sep++;  sb.cov_hit("proto: DataSepResp"); end
      foreach (ord[i]) ord[i] = i;
      for (int i = 3; i > 0; i--) begin int j, x; j = rng.range(0, i); x = ord[i]; ord[i] = ord[j]; ord[j] = x; end
      if (ord[0] != 0 || ord[1] != 1 || ord[2] != 2) begin n_ooo_beat++; sb.cov_hit("proto: read beats out of order"); end
      t0 = lat();
      for (int i = 0; i < 4; i++) begin
        local_dat_flit_t df;
        df = '0;
        df.tgtid = 7'h00; df.srcid = NODEID; df.txnid = f.txnid; df.homenid = NODEID;
        df.opcode = sep ? DAT_DATA_SEP_RESP : DAT_COMP_DATA;
        df.resperr = derr ? RESPERR_DERR : RESPERR_OK; df.resp = RESP_I;
        df.dbid = '0; df.dataid = 2'(ord[i]); df.be = '1;
        df.data = l[128 * ord[i] +: 128];
        dq_f.push_back(df);
        dq_at.push_back(t0 + rng.range(0, 3) * i);
      end
    end else if (f.opcode inside {REQ_WRITE_UNIQUE_FULL, REQ_WRITE_UNIQUE_PTL}) begin
      wr_t w;
      logic [11:0] d;
      int m;
      d = new_dbid();
      m = pick_wmode();
      n_wmode[m]++;
      w.txnid = f.txnid; w.a = line_of(f.addr); w.op = f.opcode; w.beats = '0; w.data = '0; w.be = '0;
      w.dsrc  = rng.chance(k_alt_pct) ? ALTID : NODEID;
      w.nderr = rng.chance(k_err_pct);
      w.comp_after = (m == 0);
      if (w.dsrc != NODEID) begin n_alt++; sb.cov_hit("proto: DBIDResp from another SrcID"); end
      if (w.nderr) begin n_nderr++; sb.cov_hit("proto: write Comp with NDERR"); end
      case (m)
        0: begin send_rsp(RSP_DBID_RESP, f.txnid, d, w.dsrc, RESPERR_OK, '0, lat()); sb.cov_hit("proto: DBIDResp, data, then Comp"); end
        1: begin
             int unsigned t;
             t = lat();
             send_rsp(RSP_DBID_RESP, f.txnid, d, w.dsrc, RESPERR_OK, '0, t);
             send_rsp(RSP_COMP, f.txnid, d, NODEID, w.nderr ? RESPERR_NDERR : RESPERR_OK, '0, t + rng.range(0, 2));
             sb.cov_hit("proto: DBIDResp then Comp, before the data");
           end
        2: begin
             int unsigned t;
             t = lat();
             send_rsp(RSP_COMP, f.txnid, d, NODEID, w.nderr ? RESPERR_NDERR : RESPERR_OK, '0, t);
             send_rsp(RSP_DBID_RESP, f.txnid, d, w.dsrc, RESPERR_OK, '0, t + rng.range(1, 6));
             sb.cov_hit("proto: Comp before DBIDResp");
           end
        default: begin
             send_rsp(RSP_COMP_DBID_RESP, f.txnid, d, w.dsrc, w.nderr ? RESPERR_NDERR : RESPERR_OK, '0, lat());
             sb.cov_hit("proto: CompDBIDResp");
           end
      endcase
      wr[int'(d)] = w;
    end else begin
      err($sformatf("request opcode %s", f.opcode.name()));
    end
  endfunction

  // ---------------------------------------------------------------- write data
  function automatic void on_dat(local_dat_flit_t f);
    int d;
    d = int'(f.txnid);
    if (!wr.exists(d)) begin err($sformatf("write data with TxnID %0d: no DBID of that value open", d)); return; end
    if (f.tgtid != wr[d].dsrc) err($sformatf("write data TgtID %0h, the DBIDResp came from %0h", f.tgtid, wr[d].dsrc));
    if (f.opcode != DAT_NON_COPY_BACK_WR_DATA) err($sformatf("write data opcode %s", f.opcode.name()));
    if (wr[d].beats[f.dataid]) err($sformatf("DBID %0d DataID %0d twice", d, f.dataid));
    if (wr[d].op == REQ_WRITE_UNIQUE_FULL && f.be != '1) err("WriteUniqueFull beat without every byte enable");
    wr[d].beats[f.dataid] = 1;
    wr[d].data[128 * f.dataid +: 128] = f.data;
    wr[d].be[16 * f.dataid +: 16]     = f.be;
    if (wr[d].beats == 4'hF) begin
      if (!wr[d].nderr) sb.snf_write(wr[d].a, wr[d].data, wr[d].be);
      if (wr[d].comp_after) send_rsp(RSP_COMP, wr[d].txnid, 12'(d), NODEID, wr[d].nderr ? RESPERR_NDERR : RESPERR_OK, '0, lat());
      wr.delete(d);
    end
  endfunction

  // ---------------------------------------------------------------- the clock
  logic lcr_req, lcr_dat;
  always @(posedge clk) begin
    cyc++;
    if (!resetn || sb == null) begin
      rq_f.delete(); rq_at.delete(); dq_f.delete(); dq_at.delete(); wr.delete(); retried.delete();
      req_cr = 0; dat_cr = 0; rsp_cr_rni = 0; dat_cr_rni = 0;
      req_rx.lcrdv <= #1 0; dat_rx.lcrdv <= #1 0;
      rsp_tx.flitv <= #1 N; rsp_tx.flitpend <= #1 N; dat_tx.flitv <= #1 N; dat_tx.flitpend <= #1 N;
    end else begin
      // receive (a flit uses a credit this model granted); write data first:
      // a request arriving in the same cycle comes after it
      if (dat_rx.flitv == Y) begin
        if (dat_cr == 0) err("DAT flit without a credit"); else dat_cr--;
        on_dat(local_dat_flit_t'(dat_rx.flit));
      end
      if (req_rx.flitv == Y) begin
        if (req_cr == 0) err("REQ flit without a credit"); else req_cr--;
        on_req(local_req_flit_t'(req_rx.flit));
      end
      // the rni's credits for what this model sends
      if (rsp_tx.lcrdv) rsp_cr_rni++;
      if (dat_tx.lcrdv) dat_cr_rni++;
      // grant credits
      lcr_req = (req_cr < k_cr_cap) && rng.chance(k_cr_pct);
      lcr_dat = (dat_cr < k_cr_cap) && rng.chance(k_cr_pct);
      if (lcr_req) req_cr++;
      if (lcr_dat) dat_cr++;
      req_rx.lcrdv <= #1 lcr_req;
      dat_rx.lcrdv <= #1 lcr_dat;
      // send: one RSP and one DAT flit, picked at random among the due ones
      begin
        int rs [$], ds [$], ri, di;
        local_rsp_flit_t rf;
        local_dat_flit_t df;
        rs.delete(); ds.delete();          // static locals of an always block: empty them every cycle
        foreach (rq_at[i]) if (rq_at[i] <= cyc) rs.push_back(i);
        foreach (dq_at[i]) if (dq_at[i] <= cyc) ds.push_back(i);
        ri = -1; di = -1;
        if (rs.size() != 0 && rsp_cr_rni != 0 && !rng.chance(k_hold_pct)) ri = rs[rng.range(0, rs.size() - 1)];
        if (ds.size() != 0 && dat_cr_rni != 0 && !rng.chance(k_hold_pct)) di = ds[rng.range(0, ds.size() - 1)];
        if (di >= 0 && ds.size() >= 2) begin
          bit two;
          two = 0;
          foreach (ds[k]) if (dq_f[ds[k]].txnid != dq_f[ds[0]].txnid) two = 1;
          if (two) begin n_intlv++; sb.cov_hit("proto: beats of two reads due together"); end
        end
        rf = '0; df = '0;
        if (ri >= 0) begin rf = rq_f[ri]; rq_f.delete(ri); rq_at.delete(ri); rsp_cr_rni--; end
        if (di >= 0) begin df = dq_f[di]; dq_f.delete(di); dq_at.delete(di); dat_cr_rni--; end
        rsp_tx.flitv <= #1 (ri >= 0) ? Y : N; rsp_tx.flitpend <= #1 (ri >= 0) ? Y : N;
        dat_tx.flitv <= #1 (di >= 0) ? Y : N; dat_tx.flitpend <= #1 (di >= 0) ? Y : N;
        rsp_tx.flit  <= #1 rf;
        dat_tx.flit  <= #1 df;
      end
    end
  end

  function automatic int unsigned open_cnt();
    return rq_f.size() + dq_f.size() + wr.size() + retried.size();
  endfunction

endmodule
