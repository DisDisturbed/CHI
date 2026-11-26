`timescale 1ns/1ps
// =============================================================================
// rni - a CHI RN-I: a requester without a cache, for a line-wide engine (the
//       WASP_SoC GPU; also usable for a DMA).
//
// Requester side (valid / ready). One request is a whole 64-byte line:
//   req: write, addr (64 B aligned, physical), data[511:0] and be[63:0]
//        (writes), tag (echoed in the response). Accepted on an edge with
//        req_valid_i && req_ready_o.
//   rsp: write, tag, data (reads), err (the transaction came back with
//        RespErr != OK). Held until rsp_ready_i.
//   idle_o: no transaction open: every write has its Comp. A job's
//        completion is signalled only after this.
//
// CHI side (one node, NODEID): REQ out, RSP in, DAT in and out. No snoop
// channel: the RN-I holds no line, so the HN-F must never snoop it (HN_F
// SNOOPABLE bit 0 for this node). snp_rx never grants a credit, rsp_tx never
// sends.
//   read : ReadOnce, ExpCompAck = 0. CompData (or DataSepResp) x 4 beats,
//          any order (DataID).
//   write: WriteUniqueFull when every byte enable is set, else WriteUniquePtl
//          (also with no byte set), ExpCompAck = 0. DBIDResp / Comp in either
//          order or CompDBIDResp; the data (NonCopyBackWrData x 4, TxnID =
//          DBID, TgtID = the SrcID of the DBIDResp) goes after the DBID.
//   RetryAck: the transaction waits for a PCrdGrant of its PCrdType (granted
//          ones are counted per type, also when they come first) and is sent
//          again with AllowRetry = 0.
//
// Ordering: a request is not accepted while another one to the same line is
// open, so two accesses to one line complete in the order they were
// accepted (a load after a store sees the store). Different lines go out in
// parallel, up to NUM_TRK, and complete in any order.
//
// TxnID = tracker index. Every tracker holds its line (data + byte enables):
// NUM_TRK x 576 flip-flops.
// =============================================================================
module rni
  import chi_pkg::*;
  import common_pkg::*;
#(
  parameter node_id_e NODEID        = 7'h03,
  parameter node_id_e HNID          = 7'h40,
  parameter int       AddrSize      = 39,
  parameter int       NUM_TRK       = 4,      // transactions in flight (GPU_MEM_LINES)
  parameter int       TAGW          = 4,
  parameter int       RX_FIFO_DEPTH = 4,
  parameter int       TX_CREDIT_MAX = 15
) (
  input  wire clk,
  input  wire resetn,

  // requester side
  input  logic                req_valid_i,
  output logic                req_ready_o,
  input  logic                req_write_i,
  input  logic [AddrSize-1:0] req_addr_i,
  input  logic [511:0]        req_data_i,
  input  logic [63:0]         req_be_i,
  input  logic [TAGW-1:0]     req_tag_i,

  output logic                rsp_valid_o,
  input  logic                rsp_ready_i,
  output logic                rsp_write_o,
  output logic [TAGW-1:0]     rsp_tag_o,
  output logic [511:0]        rsp_data_o,
  output logic                rsp_err_o,

  output logic                idle_o,

  // CHI
  chi_req.tx req_tx,
  chi_snp.rx snp_rx,
  chi_rsp.rx rsp_rx,
  chi_rsp.tx rsp_tx,
  chi_dat.rx dat_rx,
  chi_dat.tx dat_tx
);
  import tshr_flit_pkg::*;

  localparam int IW = (NUM_TRK <= 1) ? 1 : $clog2(NUM_TRK);
  localparam int LA = AddrSize - 6;        // line address bits

  initial begin
    if (NUM_TRK < 1 || NUM_TRK > 4096) $fatal(1, "rni: NUM_TRK=%0d: 1..4096 (TxnID = tracker index)", NUM_TRK);
    if (TAGW < 1) $fatal(1, "rni: TAGW=%0d < 1", TAGW);
  end

  // ---------------------------------------------------------------- link layer
  localparam int RSPW = $bits(local_rsp_flit_t);
  localparam int DATW = $bits(local_dat_flit_t);
  localparam int REQW = $bits(local_req_flit_t);

  logic            rxr_v, rxd_v;
  local_rsp_flit_t rxr;
  local_dat_flit_t rxd;
  logic [RSPW-1:0] rxr_raw;
  logic [DATW-1:0] rxd_raw;

  // every flit is taken the cycle it is at the head
  rnf_rx_fifo #(.W(RSPW), .DEPTH(RX_FIFO_DEPTH)) u_rsp_rx (
    .clk(clk), .resetn(resetn), .flitv_i(rsp_rx.flitv == Y), .flit_i(RSPW'(rsp_rx.flit)), .lcrdv_o(rsp_rx.lcrdv),
    .valid_o(rxr_v), .flit_o(rxr_raw), .pop_i(1'b1));
  rnf_rx_fifo #(.W(DATW), .DEPTH(RX_FIFO_DEPTH)) u_dat_rx (
    .clk(clk), .resetn(resetn), .flitv_i(dat_rx.flitv == Y), .flit_i(DATW'(dat_rx.flit)), .lcrdv_o(dat_rx.lcrdv),
    .valid_o(rxd_v), .flit_o(rxd_raw), .pop_i(1'b1));
  assign rxr = local_rsp_flit_t'(rxr_raw);
  assign rxd = local_dat_flit_t'(rxd_raw);

  logic            txq_v, txq_rdy, txd_v, txd_rdy;
  local_req_flit_t txq;
  local_dat_flit_t txd;
  logic            txq_fv, txq_fp, txd_fv, txd_fp;
  logic [REQW-1:0] txq_raw;
  logic [DATW-1:0] txd_raw;

  rnf_tx_port #(.W(REQW), .MaxCredits(TX_CREDIT_MAX)) u_req_tx (
    .clk(clk), .resetn(resetn), .valid_i(txq_v), .flit_i(REQW'(txq)), .ready_o(txq_rdy),
    .lcrdv_i(req_tx.lcrdv), .flitv_o(txq_fv), .flitpend_o(txq_fp), .flit_o(txq_raw));
  rnf_tx_port #(.W(DATW), .MaxCredits(TX_CREDIT_MAX)) u_dat_tx (
    .clk(clk), .resetn(resetn), .valid_i(txd_v), .flit_i(DATW'(txd)), .ready_o(txd_rdy),
    .lcrdv_i(dat_tx.lcrdv), .flitv_o(txd_fv), .flitpend_o(txd_fp), .flit_o(txd_raw));

  assign req_tx.flitv    = txq_fv ? Y : N;
  assign req_tx.flitpend = txq_fp ? Y : N;
  assign req_tx.flit     = txq_raw;
  assign dat_tx.flitv    = txd_fv ? Y : N;
  assign dat_tx.flitpend = txd_fp ? Y : N;
  assign dat_tx.flit     = txd_raw;

  // no snoops, no responses sent
  assign snp_rx.lcrdv    = 1'b0;
  assign rsp_tx.flitv    = N;
  assign rsp_tx.flitpend = N;
  assign rsp_tx.flit     = '0;

  // ---------------------------------------------------------------- trackers
  typedef enum logic [2:0] {
    T_IDLE,    // free
    T_REQ,     // the request flit is to be sent
    T_WAIT,    // waiting for responses
    T_RETRY,   // RetryAck seen: waiting for a PCrdGrant of its type
    T_WDAT,    // write: the data beats are being sent
    T_DONE     // finished: the response waits for rsp_ready_i
  } tstate_e;

  typedef struct packed {
    tstate_e          st;
    logic             write;
    logic [LA-1:0]    line;
    logic [TAGW-1:0]  tag;
    yn_status_e       allowretry;
    logic [3:0]       pcrdtype;
    logic             got_dbid, got_comp, sent;   // write: DBID seen, Comp seen, data sent
    logic [11:0]      dbid;
    node_id_e         tgt;                        // write data TgtID (the DBIDResp's SrcID)
    logic [3:0]       beats;                      // read: beats received
    logic             err;
  } trk_t;

  trk_t          t_q [NUM_TRK], t_d [NUM_TRK];
  logic [511:0]  data_q [NUM_TRK];
  logic [63:0]   be_q   [NUM_TRK];

  // ---------------------------------------------------------------- requester side: accept
  logic          same_line, have_free, accept;
  logic [IW-1:0] free_i;
  always_comb begin
    same_line = 1'b0;
    have_free = 1'b0;
    free_i    = '0;
    for (int k = NUM_TRK - 1; k >= 0; k--) begin
      if (t_q[k].st == T_IDLE) begin have_free = 1'b1; free_i = IW'(k); end
      else if (t_q[k].line == req_addr_i[AddrSize-1:6]) same_line = 1'b1;
    end
  end
  assign req_ready_o = have_free && !same_line;
  assign accept      = req_valid_i && req_ready_o;

  // ---------------------------------------------------------------- REQ channel: one tracker per flit, round robin
  logic [IW-1:0] rq_ptr_q, rq_i;
  logic          rq_any;
  always_comb begin
    rq_any = 1'b0;
    rq_i   = '0;
    for (int n = NUM_TRK - 1; n >= 0; n--) begin
      int k;
      k = (int'(rq_ptr_q) + n) % NUM_TRK;
      if (t_q[k].st == T_REQ) begin rq_any = 1'b1; rq_i = IW'(k); end
    end
  end

  logic wfull;
  always_comb begin
    wfull = (be_q[rq_i] == '1);
    txq            = '0;
    txq.qos        = '0;
    txq.tgtid      = HNID;
    txq.srcid      = NODEID;
    txq.txnid      = 12'(rq_i);
    txq.opcode     = !t_q[rq_i].write ? REQ_READ_ONCE : wfull ? REQ_WRITE_UNIQUE_FULL : REQ_WRITE_UNIQUE_PTL;
    txq.size       = WIDTH_64;
    txq.addr       = {t_q[rq_i].line, 6'b0};
    txq.allowretry = t_q[rq_i].allowretry;
    txq.pcrdttype  = (t_q[rq_i].allowretry == Y) ? 4'h0 : t_q[rq_i].pcrdtype;
    txq.memattr    = MEMATTR_NORMAL_WB;
    txq.expcompack = 1'b0;
  end
  assign txq_v = rq_any;
  wire rq_sent = txq_v && txq_rdy;

  // ---------------------------------------------------------------- DAT channel: one write at a time, 4 beats
  logic          wd_own_q;        // a write is streaming its beats
  logic [IW-1:0] wd_i_q, wd_pick;
  logic [1:0]    wd_beat_q;
  logic          wd_any;
  always_comb begin
    wd_any  = 1'b0;
    wd_pick = '0;
    for (int k = NUM_TRK - 1; k >= 0; k--)
      if (t_q[k].st == T_WDAT) begin wd_any = 1'b1; wd_pick = IW'(k); end
  end
  wire [IW-1:0] wd_i = wd_own_q ? wd_i_q : wd_pick;
  always_comb begin
    txd          = '0;
    txd.tgtid    = t_q[wd_i].tgt;
    txd.srcid    = NODEID;
    txd.txnid    = t_q[wd_i].dbid;
    txd.homenid  = '0;
    txd.opcode   = DAT_NON_COPY_BACK_WR_DATA;
    txd.resp     = RESP_I;
    txd.dataid   = wd_beat_q;
    txd.be       = be_q[wd_i][16 * wd_beat_q +: 16];
    txd.data     = data_q[wd_i][128 * wd_beat_q +: 128];
  end
  assign txd_v = wd_own_q || wd_any;
  wire wd_sent = txd_v && txd_rdy;
  wire wd_last = wd_sent && (wd_beat_q == 2'd3);

  // ---------------------------------------------------------------- P-credits
  logic [4:0]    pcrd_q [16];
  logic          pg_any;
  logic [IW-1:0] pg_i;
  always_comb begin
    pg_any = 1'b0;
    pg_i   = '0;
    for (int k = NUM_TRK - 1; k >= 0; k--)
      if (t_q[k].st == T_RETRY && pcrd_q[t_q[k].pcrdtype] != '0) begin pg_any = 1'b1; pg_i = IW'(k); end
  end
  wire pcrd_in = rxr_v && (rxr.opcode == RSP_PCR_GRANT_ACK);

  // ---------------------------------------------------------------- responses to the requester: round robin over T_DONE
  logic [IW-1:0] rp_ptr_q, rp_i;
  logic          rp_any;
  always_comb begin
    rp_any = 1'b0;
    rp_i   = '0;
    for (int n = NUM_TRK - 1; n >= 0; n--) begin
      int k;
      k = (int'(rp_ptr_q) + n) % NUM_TRK;
      if (t_q[k].st == T_DONE) begin rp_any = 1'b1; rp_i = IW'(k); end
    end
  end
  assign rsp_valid_o = rp_any;
  assign rsp_write_o = t_q[rp_i].write;
  assign rsp_tag_o   = t_q[rp_i].tag;
  assign rsp_data_o  = data_q[rp_i];
  assign rsp_err_o   = t_q[rp_i].err;
  wire rp_taken = rp_any && rsp_ready_i;

  always_comb begin
    idle_o = 1'b1;
    for (int k = 0; k < NUM_TRK; k++) if (t_q[k].st != T_IDLE) idle_o = 1'b0;
  end

  // ---------------------------------------------------------------- tracker next state
  // which tracker an incoming flit belongs to (TxnID = index)
  wire          rxr_trk = rxr_v && (rxr.opcode != RSP_PCR_GRANT_ACK) && (rxr.txnid < 12'(NUM_TRK));
  wire [IW-1:0] rxr_i   = IW'(rxr.txnid);
  wire          rxd_trk = rxd_v && (rxd.txnid < 12'(NUM_TRK));
  wire [IW-1:0] rxd_i   = IW'(rxd.txnid);

  always_comb begin
    for (int k = 0; k < NUM_TRK; k++) begin
      t_d[k] = t_q[k];

      // accept a new request
      if (accept && IW'(k) == free_i) begin
        t_d[k].st         = T_REQ;
        t_d[k].write      = req_write_i;
        t_d[k].line       = req_addr_i[AddrSize-1:6];
        t_d[k].tag        = req_tag_i;
        t_d[k].allowretry = Y;
        t_d[k].pcrdtype   = '0;
        t_d[k].got_dbid   = 1'b0;
        t_d[k].got_comp   = 1'b0;
        t_d[k].sent       = 1'b0;
        t_d[k].dbid       = '0;
        t_d[k].tgt        = HNID;
        t_d[k].beats      = '0;
        t_d[k].err        = 1'b0;
      end

      if (rq_sent && IW'(k) == rq_i) t_d[k].st = T_WAIT;

      // RSP: RetryAck, DBIDResp, Comp, CompDBIDResp (ReadReceipt: nothing to do)
      if (rxr_trk && IW'(k) == rxr_i && t_q[k].st != T_IDLE) begin
        unique case (rxr.opcode)
          RSP_RETRY_ACK: begin
            t_d[k].st       = T_RETRY;
            t_d[k].pcrdtype = rxr.pcrdttype;
          end
          RSP_DBID_RESP, RSP_COMP_DBID_RESP: begin
            t_d[k].got_dbid = 1'b1;
            t_d[k].dbid     = rxr.dbid;
            t_d[k].tgt      = rxr.srcid;
            if (rxr.opcode == RSP_COMP_DBID_RESP) begin
              t_d[k].got_comp = 1'b1;
              t_d[k].err      = t_q[k].err | (rxr.resperr != RESPERR_OK);
            end
          end
          RSP_COMP: begin
            t_d[k].got_comp = 1'b1;
            t_d[k].err      = t_q[k].err | (rxr.resperr != RESPERR_OK);
          end
          default: ;
        endcase
      end

      // DAT: read data
      if (rxd_trk && IW'(k) == rxd_i && t_q[k].st != T_IDLE &&
          (rxd.opcode == DAT_COMP_DATA || rxd.opcode == DAT_DATA_SEP_RESP)) begin
        t_d[k].beats[rxd.dataid] = 1'b1;
        t_d[k].err               = t_d[k].err | (rxd.resperr != RESPERR_OK);
      end

      // a P-credit for a retried transaction: send it again
      if (pg_any && IW'(k) == pg_i) begin
        t_d[k].st         = T_REQ;
        t_d[k].allowretry = N;
      end

      // write data sent
      if (wd_last && IW'(k) == wd_i) t_d[k].sent = 1'b1;

      // where a waiting / streaming transaction goes next
      if (t_d[k].st == T_WAIT || t_d[k].st == T_WDAT) begin
        if (!t_d[k].write) begin
          if (t_d[k].beats == 4'hF) t_d[k].st = T_DONE;
        end else if (t_d[k].sent) begin
          t_d[k].st = t_d[k].got_comp ? T_DONE : T_WAIT;
        end else if (t_d[k].got_dbid) begin
          t_d[k].st = T_WDAT;
        end
      end

      if (rp_taken && IW'(k) == rp_i) t_d[k].st = T_IDLE;
    end
  end

  // ---------------------------------------------------------------- registers
  always_ff @(posedge clk) begin
    for (int k = 0; k < NUM_TRK; k++) begin
      if (accept && IW'(k) == free_i) begin
        data_q[k] <= req_data_i;
        be_q[k]   <= req_write_i ? req_be_i : '0;
      end else if (rxd_trk && IW'(k) == rxd_i && t_q[k].st != T_IDLE && !t_q[k].write &&
                   (rxd.opcode == DAT_COMP_DATA || rxd.opcode == DAT_DATA_SEP_RESP)) begin
        data_q[k][128 * rxd.dataid +: 128] <= rxd.data;
      end
    end
  end

  always_ff @(posedge clk or negedge resetn) begin
    if (!resetn) begin
      for (int k = 0; k < NUM_TRK; k++) t_q[k] <= '0;     // '0 = T_IDLE
      for (int p = 0; p < 16; p++) pcrd_q[p] <= '0;
      rq_ptr_q  <= '0;
      rp_ptr_q  <= '0;
      wd_own_q  <= 1'b0;
      wd_i_q    <= '0;
      wd_beat_q <= '0;
    end else begin
      for (int k = 0; k < NUM_TRK; k++) t_q[k] <= t_d[k];
      for (int p = 0; p < 16; p++)
        pcrd_q[p] <= pcrd_q[p] + 5'(pcrd_in && rxr.pcrdttype == 4'(p))
                               - 5'(pg_any && t_q[pg_i].pcrdtype == 4'(p));
      if (rq_sent)  rq_ptr_q <= IW'((int'(rq_i) + 1) % NUM_TRK);
      if (rp_taken) rp_ptr_q <= IW'((int'(rp_i) + 1) % NUM_TRK);
      if (wd_sent) begin
        wd_beat_q <= wd_beat_q + 1'b1;
        wd_own_q  <= !wd_last;
        wd_i_q    <= wd_i;
      end
    end
  end

  // ---------------------------------------------------------------- checks (simulation)
  // synthesis translate_off
  always_ff @(posedge clk) begin
    if (resetn) begin
      if (req_valid_i && req_addr_i[5:0] != '0)
        $error("[%0t] rni %0h: request address %0h is not 64-byte aligned", $time, NODEID, req_addr_i);
      if (snp_rx.flitv == Y)
        $error("[%0t] rni %0h: a snoop arrived (an RN-I is never snooped: HN_F SNOOPABLE)", $time, NODEID);
      if (rxr_v && rxr.opcode != RSP_PCR_GRANT_ACK && (!rxr_trk || t_q[rxr_i].st == T_IDLE))
        $error("[%0t] rni %0h: %s for TxnID %0d, which is not open", $time, NODEID, rxr.opcode.name(), rxr.txnid);
      if (rxd_v && (!rxd_trk || t_q[rxd_i].st == T_IDLE || t_q[rxd_i].write))
        $error("[%0t] rni %0h: %s for TxnID %0d, which is not an open read", $time, NODEID, rxd.opcode.name(), rxd.txnid);
      if (rxd_v && rxd_trk && t_q[rxd_i].beats[rxd.dataid])
        $error("[%0t] rni %0h: TxnID %0d DataID %0d arrived twice", $time, NODEID, rxd.txnid, rxd.dataid);
      if (rxr_trk && rxr.opcode == RSP_RETRY_ACK && t_q[rxr_i].st != T_WAIT)
        $error("[%0t] rni %0h: RetryAck for TxnID %0d in state %s", $time, NODEID, rxr.txnid, t_q[rxr_i].st.name());
      if (rxr_trk && (rxr.opcode inside {RSP_DBID_RESP, RSP_COMP_DBID_RESP, RSP_COMP}) && !t_q[rxr_i].write)
        $error("[%0t] rni %0h: %s for the read TxnID %0d", $time, NODEID, rxr.opcode.name(), rxr.txnid);
    end
  end
  // synthesis translate_on

endmodule
