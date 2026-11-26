# RN-I: a CHI requester without a cache

`RTL/rni.sv`: the requester a line-wide engine (the WASP_SoC GPU; later
possibly a DMA) uses to reach coherent memory. It holds no line, so it is
never snooped: the HN-F snoops the RN-Fs for it.

```
 engine ── req / rsp (one 64 B line each) ── rni ── REQ, DAT out / RSP, DAT in ── XP ── HN-F
```

## Requester side

| Signal | Meaning |
|---|---|
| `req_valid_i` / `req_ready_o` | a request is taken on an edge with both high |
| `req_write_i`, `req_addr_i` | read or write of the 64-byte line at a physical, line-aligned address |
| `req_data_i[511:0]`, `req_be_i[63:0]` | write data and byte enables (a warp store with some lanes off: some enables 0) |
| `req_tag_i` | echoed in the response (`TAGW` bits) |
| `rsp_valid_o` / `rsp_ready_i` | one response per request, held until taken; in any order |
| `rsp_write_o`, `rsp_tag_o`, `rsp_data_o`, `rsp_err_o` | `err`: the transaction came back with RespErr (DERR on data, NDERR on Comp) |
| `idle_o` | nothing open: every write has its Comp (a job's completion waits for this) |

Address translation (core view → physical) and the bad-address check are not
here: they belong to the engine (for the GPU, a wrapper written with it).

## CHI side

| Request | When | Responses handled |
|---|---|---|
| `ReadOnce`, ExpCompAck = 0 | read | `CompData` or `DataSepResp`, 4 beats in any order (DataID), beats of several reads interleaved |
| `WriteUniqueFull`, ExpCompAck = 0 | write, every byte enable set | `DBIDResp` and `Comp` in either order, or `CompDBIDResp` |
| `WriteUniquePtl`, ExpCompAck = 0 | any other byte-enable pattern, also none | the same |

* **Write data** (`NonCopyBackWrData` × 4) goes after the DBID, with TxnID =
  DBID and TgtID = the SrcID of the DBIDResp.
* **RetryAck:** the transaction waits for a `PCrdGrant` of its PCrdType and is
  sent again with AllowRetry = 0 and that PCrdType. Grants are banked per type
  (16 counters), also when they arrive before the RetryAck.
* **No snoop channel:** `snp_rx` never grants a credit, `rsp_tx` never sends.
  The HN-F must have this node's bit clear in `SNOOPABLE` (below).
* **TxnID** = tracker index.

## Ordering

A request is not accepted while another one to the same line is open, so two
accesses to one line complete in the order they were accepted: a load after a
store to the same line sees the store. Different lines go out in parallel, up
to `NUM_TRK`, and complete in any order.

## Parameters

| Parameter | Default | |
|---|---|---|
| `NODEID`, `HNID` | 0x03, 0x40 | |
| `NUM_TRK` | 4 | transactions in flight (the GPU's `GPU_MEM_LINES`); each tracker holds a line: `NUM_TRK` × 576 flip-flops |
| `TAGW` | 4 | |
| `RX_FIFO_DEPTH` | 4 | RSP and DAT receive FIFOs (one link credit per entry) |
| `TX_CREDIT_MAX` | 15 | |

## HN-F change: `SNOOPABLE`

`HN_F` and `TSHR` have a new parameter `SNOOPABLE` (one bit per RN index,
default all ones: every existing build is unchanged). A requester with its bit
clear is never snooped, also not with `SF_BROADCAST = 1`, which before snooped
every index (and would have hung on a requester without a snoop channel). The
HN-F also reports an error if such a requester sends anything other than
ReadOnce, WriteUnique\*, ReadNoSnp, WriteNoSnp\*.

## Testbenches

Two, in `sim/` (`make run TB=rni SEED=n`, `make run TB=rni_proto SEED=n`):

| | `TB=rni` (`TB/TB_rni.sv`) | `TB=rni_proto` (`TB/TB_rni_proto.sv`) |
|---|---|---|
| around the RN-I | the RTL HN-F through the XP, an RTL `rnf_dcache` (driven by `rnf_core_driver`), a behavioural `rnf_model`, `snf_model`; `NRNI` = 1 or 2 RN-Is | `rni_home_model`: a behavioural home node, no XP |
| what it tests | coherence: the RN-I reads and writes lines the RN-Fs hold clean or dirty, while they read and write them too | every legal response variant the HN-F never produces: RetryAck + PCrdGrant in both orders, DataSepResp, beats out of order, Comp before DBIDResp or before the data, CompDBIDResp, DBIDResp from another SrcID, DERR / NDERR, slow link credits |

Both use `rni_driver` (requester side, up to 16 requests in flight, random
byte-enable patterns, same-line requests on purpose, rsp_ready held low) and
`rni_chi_checker` (protocol on the CHI pins). Checks: every read returns a
legal value (chi_tb_pkg scoreboard), the RN-I's private lines are read back
byte-exactly (the same-line ordering), memory image at the end, the RN-I is
never snooped, and a coverage list that must be complete.

Results: see the section below.
