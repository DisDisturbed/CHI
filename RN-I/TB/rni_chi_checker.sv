`timescale 1ns/1ps
// =============================================================================
// rni_chi_checker - passive protocol checker on an rni's CHI ports (pins only).
//
//   REQ   only ReadOnce / WriteUniqueFull / WriteUniquePtl, Size 64, aligned,
//         SrcID = NODEID, TgtID = HNID, ExpCompAck = 0; a TxnID is not reused
//         while open (a resend after RetryAck is the same transaction, with
//         AllowRetry = 0 and the PCrdType of the RetryAck); never two open
//         transactions on one line
//   DAT   NonCopyBackWrData only, for a write that got its DBID, TxnID = DBID,
//         TgtID = the DBIDResp's SrcID, each DataID once, BE = the request's
//         (all ones for WriteUniqueFull)
//   RSP/DAT in: every response belongs to an open transaction
//   never a snoop, never an RSP sent
// open_txn: transactions open now (0 at the end of the test).
// =============================================================================
module rni_chi_checker
  import chi_pkg::*;
  import common_pkg::*;
  import tshr_flit_pkg::*;
  import chi_tb_pkg::*;
#(
  parameter node_id_e NODEID = 7'h03,
  parameter node_id_e HNID   = 7'h40,
  parameter string    NAME   = "RNI0"
) (
  input wire clk,
  input wire resetn,
  chi_req    req,       // the rni's REQ out
  chi_snp    snp,       // to the rni (must stay idle)
  chi_rsp    rsp_rx,    // to the rni
  chi_rsp    rsp_tx,    // from the rni (must stay idle)
  chi_dat    dat_rx,    // to the rni
  chi_dat    dat_tx     // from the rni
);
  typedef struct {
    req_opcode_e op;
    addr_t       a;
    bit          retried;      // RetryAck seen, resend not yet
    logic [3:0]  pcrd;
    bit          dbid_v, comp;
    logic [11:0] dbid;
    node_id_e    dtgt;
    logic [3:0]  beats_in, beats_out;
  } txn_t;

  txn_t        open_t [int];
  int unsigned open_txn;
  int unsigned n_req, n_resend, n_dbid_first, n_comp_first, n_cdbid;

  initial begin open_txn = 0; n_req = 0; n_resend = 0; n_dbid_first = 0; n_comp_first = 0; n_cdbid = 0; end

  function automatic void perr(string m);
    if (sb != null) sb.err("PROTOCOL", $sformatf("%s chk: %s", NAME, m));
    else            tb_err("PROTOCOL", $sformatf("%s chk: %s", NAME, m));
  endfunction

  function automatic void maybe_close(int id);
    txn_t t;
    t = open_t[id];
    if (t.op == REQ_READ_ONCE) begin
      if (t.beats_in == 4'hF) open_t.delete(id);
    end else if (t.comp && t.beats_out == 4'hF) begin
      open_t.delete(id);
    end
  endfunction

  always @(posedge clk) begin
    if (!resetn) begin
      open_t.delete();
    end else begin
      // ---- REQ
      if (req.flitv == Y) begin
        local_req_flit_t f;
        int id;
        f  = local_req_flit_t'(req.flit);
        id = int'(f.txnid);
        n_req++;
        if (!(f.opcode inside {REQ_READ_ONCE, REQ_WRITE_UNIQUE_FULL, REQ_WRITE_UNIQUE_PTL}))
          perr($sformatf("REQ opcode %s", f.opcode.name()));
        if (f.size != WIDTH_64) perr($sformatf("REQ size %s, not 64 bytes", f.size.name()));
        if (f.addr[5:0] != '0)  perr($sformatf("REQ address %0h not line aligned", f.addr));
        if (f.srcid != NODEID || f.tgtid != HNID) perr($sformatf("REQ SrcID %0h TgtID %0h", f.srcid, f.tgtid));
        if (f.expcompack)       perr("REQ with ExpCompAck = 1");
        if (open_t.exists(id)) begin
          if (!open_t[id].retried) perr($sformatf("TxnID %0d reused while open", id));
          else begin
            n_resend++;
            if (f.allowretry != N || f.pcrdttype != open_t[id].pcrd || f.opcode != open_t[id].op || line_of(f.addr) != open_t[id].a)
              perr($sformatf("TxnID %0d resent with AllowRetry %s PCrdType %0d (RetryAck gave %0d) or another opcode / address",
                             id, f.allowretry.name(), f.pcrdttype, open_t[id].pcrd));
            open_t[id].retried = 0;
            if (sb != null) sb.cov_hit("rni: request sent again after RetryAck + PCrdGrant");
          end
        end else begin
          txn_t t;
          foreach (open_t[k]) if (open_t[k].a == line_of(f.addr)) perr($sformatf("TxnID %0d on line %0h while TxnID %0d is open on it", id, f.addr, k));
          if (f.allowretry != Y) perr("first send of a request with AllowRetry = 0");
          t.op = f.opcode; t.a = line_of(f.addr); t.retried = 0; t.pcrd = '0;
          t.dbid_v = 0; t.comp = 0; t.dbid = '0; t.dtgt = '0; t.beats_in = '0; t.beats_out = '0;
          open_t[id] = t;
        end
      end
      // ---- RSP in
      if (rsp_rx.flitv == Y) begin
        local_rsp_flit_t f;
        int id;
        f  = local_rsp_flit_t'(rsp_rx.flit);
        id = int'(f.txnid);
        if (f.opcode != RSP_PCR_GRANT_ACK) begin
          if (!open_t.exists(id)) perr($sformatf("%s for TxnID %0d, not open", f.opcode.name(), id));
          else begin
            case (f.opcode)
              RSP_RETRY_ACK: begin open_t[id].retried = 1; open_t[id].pcrd = f.pcrdttype; end
              RSP_DBID_RESP, RSP_COMP_DBID_RESP: begin
                if (open_t[id].op == REQ_READ_ONCE) perr($sformatf("%s for a ReadOnce", f.opcode.name()));
                if (open_t[id].comp && f.opcode == RSP_DBID_RESP) n_comp_first++;
                else if (f.opcode == RSP_DBID_RESP) n_dbid_first++;
                else n_cdbid++;
                open_t[id].dbid_v = 1; open_t[id].dbid = f.dbid; open_t[id].dtgt = f.srcid;
                if (f.opcode == RSP_COMP_DBID_RESP) open_t[id].comp = 1;
              end
              RSP_COMP: begin
                if (open_t[id].op == REQ_READ_ONCE) perr("Comp for a ReadOnce");
                open_t[id].comp = 1;
                maybe_close(id);
              end
              default: ;
            endcase
          end
        end
      end
      // ---- DAT in
      if (dat_rx.flitv == Y) begin
        local_dat_flit_t f;
        int id;
        f  = local_dat_flit_t'(dat_rx.flit);
        id = int'(f.txnid);
        if (!open_t.exists(id) || open_t[id].op != REQ_READ_ONCE) perr($sformatf("%s for TxnID %0d, not an open ReadOnce", f.opcode.name(), id));
        else begin
          if (open_t[id].beats_in[f.dataid]) perr($sformatf("TxnID %0d DataID %0d twice", id, f.dataid));
          open_t[id].beats_in[f.dataid] = 1;
          maybe_close(id);
        end
      end
      // ---- DAT out
      if (dat_tx.flitv == Y) begin
        local_dat_flit_t f;
        int  id;
        bit  found;
        f = local_dat_flit_t'(dat_tx.flit);
        found = 0;
        foreach (open_t[k]) if (!found && open_t[k].dbid_v && open_t[k].dbid == f.txnid && open_t[k].op != REQ_READ_ONCE) begin id = k; found = 1; end
        if (f.opcode != DAT_NON_COPY_BACK_WR_DATA) perr($sformatf("DAT out opcode %s", f.opcode.name()));
        if (f.srcid != NODEID) perr($sformatf("DAT out SrcID %0h", f.srcid));
        if (!found) perr($sformatf("write data with TxnID %0d: no open write has that DBID", f.txnid));
        else begin
          if (f.tgtid != open_t[id].dtgt) perr($sformatf("write data TgtID %0h, the DBIDResp came from %0h", f.tgtid, open_t[id].dtgt));
          if (open_t[id].beats_out[f.dataid]) perr($sformatf("write data TxnID %0d DataID %0d twice", f.txnid, f.dataid));
          if (open_t[id].op == REQ_WRITE_UNIQUE_FULL && f.be != '1) perr("WriteUniqueFull data beat without every byte enable");
          open_t[id].beats_out[f.dataid] = 1;
          maybe_close(id);
        end
      end
      if (snp.flitv == Y)    perr("a snoop was sent to the RN-I");
      if (rsp_tx.flitv == Y) perr("the RN-I sent a response");
    end
    open_txn = open_t.size();
  end

endmodule
