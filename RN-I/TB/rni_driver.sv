`timescale 1ns/1ps
// =============================================================================
// rni_driver - drives the requester side of an rni like a line-wide engine
// (the GPU) would, and checks what comes back.
//
//   * Up to k_out requests in flight, each with its own tag; responses come
//     back in any order. A request is held on the pins until it is accepted
//     (the rni refuses a request to a line it has open: that is the ordering
//     it guarantees, and the driver presents such requests on purpose).
//   * Reads and writes of whole lines; writes with every byte enabled
//     (WriteUniqueFull), with whole 4-byte words enabled (a warp store with
//     some lanes off), with random bytes, or with none.
//   * Lines:
//       sb.pool  shared with the RN-Fs: a read must return one of the values
//                the scoreboard allows (sb.rd_begin / rd_end), a write is in
//                flight from presentation to its response (sb.wr_begin / wr_end)
//       priv     only this driver touches them: besides the scoreboard, the
//                driver keeps a byte-exact copy, and a read must return exactly
//                the bytes of the writes presented before it (the rni's
//                same-line ordering)
//   * rsp_ready is sometimes held low (k_rsp_pct).
//
// An agent of the chi_tb_pkg environment: sb.cmd / sb.cmd_seq from the top.
//   CMD_RANDOM  sb.cmd_arg * OPS_MULT requests
//   CMD_FLUSH   joins the flush barrier (the rni holds nothing)
//   others      nothing
// Pins change 1 ns after the clock edge, like the other models.
// =============================================================================
module rni_driver
  import chi_pkg::*;
  import common_pkg::*;
  import chi_tb_pkg::*;
#(
  parameter string NAME     = "RNI0",
  parameter int    IDX      = 2,         // scoreboard RN index
  parameter int    SEED     = 1,
  parameter int    TAGW     = 4,
  parameter int    NUM_PRIV = 6,
  parameter int    OPS_MULT = 2,
  parameter int    PRIV_BASE = 16'h0080  // private line i at (PRIV_BASE + i) << 16
) (
  input  wire                clk,
  input  wire                resetn,
  output logic               req_valid,
  input  logic               req_ready,
  output logic               req_write,
  output logic [ADDR_W-1:0]  req_addr,
  output logic [511:0]       req_data,
  output logic [63:0]        req_be,
  output logic [TAGW-1:0]    req_tag,
  input  logic               rsp_valid,
  output logic               rsp_ready,
  input  logic               rsp_write,
  input  logic [TAGW-1:0]    rsp_tag,
  input  logic [511:0]       rsp_data,
  input  logic               rsp_err,
  input  logic               idle
);
  localparam int NT = 1 << TAGW;

  // ---------------------------------------------------------------- knobs (the top re-rolls them per round)
  int unsigned k_out, k_wr_pct, k_priv_pct, k_issue_pct, k_rsp_pct, k_same_pct;
  int unsigned k_full_pct, k_word_pct, k_zero_pct;    // write byte-enable patterns; the rest: random bytes

  function automatic void reset_knobs();
    k_out = NT; k_wr_pct = 50; k_priv_pct = 30; k_issue_pct = 80; k_rsp_pct = 90; k_same_pct = 15;
    k_full_pct = 30; k_word_pct = 40; k_zero_pct = 3;
  endfunction

  // ---------------------------------------------------------------- state
  typedef struct {
    bit          v;          // in flight (presented or accepted)
    bit          acc;        // accepted by the rni
    bit          wr, priv;
    bit          ord;        // write: the rni got Comp without an error, the scoreboard has ordered it
    addr_t       la;
    line_t       data;
    bemask_t     be;
    line_t       exp;        // priv read: the exact value, taken when the rni accepts the read
    bemask_t     exp_m;      // priv read: bytes whose value is known
    wr_pend      wp;
    rd_rec       rr;
    int unsigned t0, ep;
  } op_t;

  op_t         ops [NT];
  tb_rng       rng;
  addr_t       priv [$];
  line_t       pline [addr_t];      // exact value of the private lines
  bemask_t     pkn   [addr_t];      // bytes of it that are known
  int unsigned cyc, budget, n_out, issued_cmd;
  bit          holding;             // a request is on the pins, not yet accepted
  int          hold_tag;
  int unsigned hold_cyc;

  // stats
  int unsigned n_rd, n_wuf, n_wup, n_wzero, n_priv_chk, n_err, n_ooo, max_out, n_same_hold;

  initial begin
    rng = new(SEED);
    reset_knobs();
    for (int i = 0; i < NUM_PRIV; i++) begin
      addr_t a;
      a = (addr_t'(PRIV_BASE + i) << 16) | (addr_t'(int'(i % 3)) << 6);
      priv.push_back(a);
      pline[a] = default_line(a);
      pkn[a]   = '1;
    end
    foreach (ops[t]) ops[t].v = 0;
    req_valid = 0; req_write = 0; req_addr = '0; req_data = '0; req_be = '0; req_tag = '0;
    rsp_ready = 0;
    cyc = 0; budget = 0; n_out = 0; holding = 0; hold_tag = 0; hold_cyc = 0;
    n_rd = 0; n_wuf = 0; n_wup = 0; n_wzero = 0; n_priv_chk = 0; n_err = 0; n_ooo = 0; max_out = 0; n_same_hold = 0;
  end

  function automatic bit is_priv(addr_t a);
    foreach (priv[i]) if (priv[i] == line_of(a)) return 1;
    return 0;
  endfunction

  function automatic bit line_open(addr_t la);
    foreach (ops[t]) if (ops[t].v && ops[t].la == la) return 1;
    return 0;
  endfunction

  function automatic bemask_t pick_be();
    bemask_t m;
    int unsigned r;
    r = rng.range(0, 99);
    if (r < k_zero_pct) return '0;
    r = rng.range(0, 99);
    if (r < k_full_pct) return '1;
    if (r < k_full_pct + k_word_pct) begin
      logic [15:0] lanes;
      lanes = 16'(rng.next());
      if (lanes == 16'hFFFF) lanes[rng.range(0, 15)] = 1'b0;
      for (int l = 0; l < 16; l++) m[4*l +: 4] = {4{lanes[l]}};
      return m;
    end
    m = {rng.next(), rng.next()};
    return m;
  endfunction

  // the scoreboard's view of the other agents' copies when a request starts
  function automatic void cov_line(addr_t la, bit wr, bemask_t be);
    line_info L;
    string    w;
    L = sb.get_line(la);
    w = !wr ? "ReadOnce" : (be == '1) ? "WriteUniqueFull" : "WriteUniquePtl";
    foreach (L.st[r]) if (r != IDX) begin
      if (L.st[r] inside {ST_UD, ST_SD, ST_UDP}) sb.cov_hit($sformatf("rni: %s of a line an RN-F holds dirty", w));
      if (L.st[r] inside {ST_SC, ST_UC, ST_UCE}) sb.cov_hit($sformatf("rni: %s of a line an RN-F holds clean", w));
    end
    if (L.pend.size() != 0) sb.cov_hit("rni: request while another agent's write is in flight on the line");
  endfunction

  // ---------------------------------------------------------------- build the next request
  // returns 0 when nothing can be presented this cycle
  function automatic bit new_req(output int tag);
    addr_t   a;
    bit      wr, pv;
    int      t;
    t = -1;
    foreach (ops[i]) if (!ops[i].v) begin t = i; break; end
    if (t < 0) return 0;
    // the line: sometimes one this driver has open (the rni must hold it back)
    pv = rng.chance(k_priv_pct);
    if (n_out != 0 && rng.chance(k_same_pct)) begin
      int open_t [$];
      foreach (ops[i]) if (ops[i].v) open_t.push_back(i);
      a  = ops[open_t[rng.range(0, open_t.size() - 1)]].la;
      pv = is_priv(a);
    end else if (pv) begin
      a = priv[rng.range(0, priv.size() - 1)];
    end else if (rng.chance(sb.hot_pct)) begin
      a = sb.pool[rng.range(0, (sb.hot_n < sb.pool.size() ? sb.hot_n : sb.pool.size()) - 1)];
    end else begin
      a = sb.pool[rng.range(0, sb.pool.size() - 1)];
    end
    a  = line_of(a);
    wr = rng.chance(k_wr_pct);
    if (!sb.try_begin(a, IDX, wr ? K_WRITE : K_READ, 1)) return 0;

    ops[t].v = 1; ops[t].acc = 0; ops[t].wr = wr; ops[t].priv = pv; ops[t].la = a; ops[t].ord = 0;
    ops[t].t0 = cyc; ops[t].ep = sb.epoch;
    ops[t].wp = null; ops[t].rr = null;
    if (wr) begin
      ops[t].data = rng.rline();
      ops[t].be   = pick_be();
      cov_line(a, 1, ops[t].be);
      ops[t].wp = sb.wr_begin(a, ops[t].data, ops[t].be, NAME);
      if (pv) begin
        pline[a] = merge_line(pline[a], ops[t].data, ops[t].be);
        pkn[a]   = pkn[a] | ops[t].be;
      end
      if (ops[t].be == '1)      n_wuf++;
      else if (ops[t].be == '0) n_wzero++;
      else                      n_wup++;
      if (ops[t].be == '0) sb.cov_hit("rni: WriteUniquePtl with no byte enabled");
      else if (ops[t].be != '1) sb.cov_hit("rni: WriteUniquePtl");
      else                      sb.cov_hit("rni: WriteUniqueFull");
    end else begin
      ops[t].data = '0;
      ops[t].be   = '0;
      cov_line(a, 0, '0);
      ops[t].rr = sb.rd_begin(a, NAME);
      n_rd++;
      sb.cov_hit("rni: ReadOnce");
    end
    n_out++;
    if (n_out > max_out) max_out = n_out;
    tag = t;
    return 1;
  endfunction

  // ---------------------------------------------------------------- a write's Comp (white-box, from the TB)
  // The HN-F orders a write when it sends Comp, not when this driver takes the
  // response: with rsp_ready held, an RN-F store can commit between the two, and
  // ordering the write at the response would merge it after that store.
  // The TB calls this at the negedge after the rni registered the Comp, so
  // before the response can be taken; a write it misses is ordered at its response.
  function automatic void write_comp(int t, addr_t la, bit err);
    if (t < 0 || t >= NT || !ops[t].v || !ops[t].acc || !ops[t].wr || ops[t].ord || ops[t].la != la || err) return;
    sb.wr_end(ops[t].la, ops[t].wp, NAME);
    ops[t].ord = 1;
    sb.cov_hit("rni: write ordered at its Comp, before its response was taken");
  endfunction

  // ---------------------------------------------------------------- a response
  function automatic void complete(int t, line_t d, bit err);
    op_t o;
    o = ops[t];
    if (!o.v || !o.acc) begin
      sb.err("PROTOCOL", $sformatf("%s: response for tag %0d, which is not open", NAME, t));
      return;
    end
    if (rsp_write != o.wr)
      sb.err("PROTOCOL", $sformatf("%s: tag %0d: response says %s, the request was a %s", NAME, t,
                                   rsp_write ? "write" : "read", o.wr ? "write" : "read"));
    // an older request still open: the response overtook it
    foreach (ops[i]) if (i != t && ops[i].v && ops[i].acc && ops[i].t0 < o.t0) begin n_ooo++; sb.cov_hit("rni: response overtook an older request"); break; end
    if (err) begin n_err++; sb.cov_hit(o.wr ? "rni: write answered with RespErr" : "rni: read answered with RespErr"); end
    if (o.wr) begin
      if (o.ord) begin
        if (err) sb.err("PROTOCOL", $sformatf("%s: tag %0d: write Comp had no error, the response has one", NAME, t));
      end else if (err) begin
        sb.wr_abort(o.la, o.wp);
        if (o.priv) pkn[o.la] = '0;          // what reached memory is not known
      end else sb.wr_end(o.la, o.wp, NAME);
    end else begin
      sb.rd_end(o.rr, d, err, $sformatf("ReadOnce tag %0d", t));
      if (o.priv && !err) begin
        bemask_t m;
        m = o.exp_m;
        for (int b = 0; b < 64; b++)
          if (m[b] && d[8*b +: 8] !== o.exp[8*b +: 8]) begin
            sb.n_rd_mis++;
            sb.err("READ_MISMATCH", $sformatf("%s: private line %0h byte %0d: got %02h, the last write presented before the read wrote %02h",
                                              NAME, o.la, b, d[8*b +: 8], o.exp[8*b +: 8]));
            break;
          end
        n_priv_chk++;
        if (m != '0) sb.cov_hit("rni: private line read back exactly");
      end
    end
    sb.end_op(o.la, IDX, o.wr ? K_WRITE : K_READ);
    ops[t].v = 0;
    n_out--;
  endfunction

  // ---------------------------------------------------------------- the clock
  always @(posedge clk) begin
    cyc++;
    if (!resetn || sb == null) begin
      // a reset loses every open request (the scoreboard forgets them too)
      foreach (ops[t]) ops[t].v = 0;
      foreach (pkn[a]) pkn[a] = '0;      // memory may or may not have the writes in flight
      n_out = 0; holding = 0;
      req_valid <= #1 0;
      rsp_ready <= #1 0;
    end else begin
      // sample the edge
      if (req_valid && req_ready) begin
        ops[hold_tag].acc = 1;
        holding = 0;
        // a private read expects what the writes accepted before it left: the
        // rni accepts it only after they all completed (one of them may have
        // come back with an error and not reached memory: pkn says so by now)
        if (!ops[hold_tag].wr && ops[hold_tag].priv) begin
          ops[hold_tag].exp   = pline[ops[hold_tag].la];
          ops[hold_tag].exp_m = pkn[ops[hold_tag].la];
        end
      end
      if (rsp_valid && rsp_ready) complete(int'(rsp_tag), rsp_data, rsp_err);
      if (rsp_valid && !rsp_ready) sb.cov_hit("rni: response held (rsp_ready low)");
      if (holding && !req_ready) begin
        hold_cyc++;
        if (line_open_acc(ops[hold_tag].la, hold_tag)) begin n_same_hold++; sb.cov_hit("rni: request held back by an open request to its line"); end
      end
      // timeouts
      foreach (ops[t]) if (ops[t].v && cyc - ops[t].t0 > sb.op_timeout * 4) begin
        sb.report_timeout(NAME, 12'(t), $sformatf("tag %0d (%s line %0h) not answered in %0d cycles", t, ops[t].wr ? "write" : "read",
                                                   ops[t].la, cyc - ops[t].t0));
        if (ops[t].wr) sb.wr_abort(ops[t].la, ops[t].wp); else sb.rd_end(ops[t].rr, '0, 1, "timeout");
        sb.end_op(ops[t].la, IDX, ops[t].wr ? K_WRITE : K_READ);
        ops[t].v = 0; n_out--;
        if (holding && hold_tag == t) holding = 0;
      end
      // the next request
      if (!holding && budget != 0 && n_out < k_out && rng.chance(k_issue_pct)) begin
        int t;
        if (new_req(t)) begin
          holding  = 1;
          hold_tag = t;
          hold_cyc = 0;
          budget--;
        end
      end
      if (n_out >= 2) sb.cov_hit("rni: 2+ requests in flight");
      req_valid <= #1 holding;
      if (holding) begin
        req_write <= #1 ops[hold_tag].wr;
        req_addr  <= #1 ops[hold_tag].la;
        req_data  <= #1 ops[hold_tag].data;
        req_be    <= #1 ops[hold_tag].be;
        req_tag   <= #1 TAGW'(hold_tag);
      end
      rsp_ready <= #1 rng.chance(k_rsp_pct);
    end
  end

  function automatic bit line_open_acc(addr_t la, int except);
    foreach (ops[t]) if (t != except && ops[t].v && ops[t].acc && ops[t].la == la) return 1;
    return 0;
  endfunction

  // ---------------------------------------------------------------- commands
  task automatic barrier(input int n, input int unsigned ep);
    int unsigned g;
    g = sb.bar_gen;
    sb.bar_cnt++;
    if (sb.bar_cnt >= n) begin sb.bar_cnt = 0; sb.bar_gen++; end
    while (sb.bar_gen == g && ep == sb.epoch) @(posedge clk);
  endtask

  task automatic cmd_loop();
    int unsigned last, ep;
    last = 0;
    forever begin
      while (sb.cmd_seq == last) @(posedge clk);
      last = sb.cmd_seq;
      ep = sb.epoch;
      case (sb.cmd)
        CMD_RANDOM: begin
          budget = sb.cmd_arg * OPS_MULT;
          while ((budget != 0 || n_out != 0 || holding) && ep == sb.epoch) @(posedge clk);
          budget = 0;
        end
        CMD_FLUSH: barrier(sb.num_rnf, ep);
        default: ;
      endcase
      sb.agents_done++;
    end
  endtask

  initial begin
    while (sb == null) @(posedge clk);
    fork cmd_loop(); join_none
  end

endmodule
