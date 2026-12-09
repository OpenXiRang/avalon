package Avalon;

import ConfigReg::*;
import RegIf::*;
import Bus::*;
import Stream::*;
import AvalonCodec::*;

// Avalon Memory-Mapped (Avalon-MM) + Avalon Streaming (Avalon-ST).

interface AvmmSlavePins#(numeric type aw, numeric type dw);
  (* always_ready, always_enabled, prefix = "" *)
  method Action req((* port = "read" *)       Bool               read,
                    (* port = "write" *)      Bool               write,
                    (* port = "address" *)    Bit#(aw)           address,
                    (* port = "writedata" *)  Bit#(dw)           writedata,
                    (* port = "byteenable" *) Bit#(TDiv#(dw, 8)) byteenable);
  (* always_ready, result = "waitrequest" *)   method Bool     waitrequest;
  (* always_ready, result = "readdatavalid" *) method Bool     readdatavalid;
  (* always_ready, result = "readdata" *)      method Bit#(dw) readdata;
  (* always_ready, result = "response" *)      method Bit#(2)  response;
endinterface

module mkAvmmBind#(RegIf#(aw, dw) rf)(AvmmSlavePins#(aw, dw));
  Wire#(Maybe#(RegReq#(aw, dw))) inW <- mkDWire(tagged Invalid);
  Wire#(Bit#(2))                 wrRespW <- mkDWire(0);
  Reg#(Bool)                     rdV     <- mkConfigReg(False);
  Reg#(Bit#(dw))                 rdD     <- mkConfigReg(0);
  Reg#(Bit#(2))                  rdR     <- mkConfigReg(0);

  rule step;
    Bool     nrv = False;
    Bit#(dw) nrd = rdD;
    Bit#(2)  nrr = rdR;
    if (inW matches tagged Valid .q) begin
      let x <- rf.access(q);
      if (q.write) begin
        wrRespW <= avmmEncodeResp(x.err);
      end else begin
        nrv = True;
        nrd = x.rdata;
        nrr = avmmEncodeResp(x.err);
      end
    end
    rdV <= nrv;
    rdD <= nrd;
    rdR <= nrr;
  endrule

  method Action req(Bool read, Bool write, Bit#(aw) address, Bit#(dw) writedata, Bit#(TDiv#(dw, 8)) byteenable);
    inW <= (read || write) ? tagged Valid RegReq { addr: address, write: write, wdata: writedata, wstrb: byteenable }
                           : tagged Invalid;
  endmethod
  method Bool     waitrequest   = False;
  method Bool     readdatavalid = rdV;
  method Bit#(dw) readdata      = rdD;
  method Bit#(2)  response      = rdV ? rdR : wrRespW;
endmodule

module mkAvmmBindT#(RegTarget#(aw, dw) t)(AvmmSlavePins#(aw, dw));
  Reg#(Bit#(2))                  st   <- mkReg(0);  // 0=IDLE, 1=WAIT, 2=DONE
  Reg#(RegReq#(aw, dw))          held <- mkReg(unpack(0));
  Reg#(RegRsp#(dw))              ans  <- mkReg(unpack(0));
  Wire#(Maybe#(RegReq#(aw, dw))) inW  <- mkDWire(tagged Invalid);

  rule send;
    t.req(st == 1, held);
  endrule

  rule step;
    Bit#(2)         nst  = st;
    RegReq#(aw, dw) nhd  = held;
    RegRsp#(dw)     nans = ans;
    if (st == 0) begin
      if (inW matches tagged Valid .q) begin
        nhd = q;
        nst = 1;
      end
    end else if (st == 1) begin
      if (t.rspValid) begin
        nans = t.rsp;
        nst  = 2;
      end
    end else begin
      nst = 0;
    end
    st   <= nst;
    held <= nhd;
    ans  <= nans;
  endrule

  method Action req(Bool read, Bool write, Bit#(aw) address, Bit#(dw) writedata, Bit#(TDiv#(dw, 8)) byteenable);
    inW <= (st == 0 && (read || write)) ? tagged Valid RegReq { addr: address, write: write, wdata: writedata, wstrb: byteenable }
                                        : tagged Invalid;
  endmethod
  method Bool     waitrequest   = st != 2;
  method Bool     readdatavalid = st == 2 && !held.write;
  method Bit#(dw) readdata      = ans.rdata;
  method Bit#(2)  response      = avmmEncodeResp(ans.err);
endmodule

module mkAvmmAdopt#(AvmmSlavePins#(aw, dw) sl)(RegTarget#(aw, dw));
  Reg#(Bit#(2))          st    <- mkReg(0);  // 0=IDLE, 1=ISSUE, 2=WAIT_RD
  Reg#(RegReq#(aw, dw))  held  <- mkReg(unpack(0));
  Reg#(Bool)             ansV  <- mkReg(False);
  Reg#(RegRsp#(dw))      ansX  <- mkReg(unpack(0));
  Wire#(Bool)            takeV <- mkDWire(False);
  Wire#(RegReq#(aw, dw)) takeR <- mkDWire(unpack(0));

  rule send;
    Bool go = st == 1;
    sl.req(go && !held.write, go && held.write, held.addr,
           held.write ? held.wdata : 0, held.write ? held.wstrb : '1);
  endrule

  rule take;
    Bit#(2)         nst = st;
    Bool            nan = False;
    RegRsp#(dw)     nax = ansX;
    RegReq#(aw, dw) nhd = held;
    if (st == 0) begin
      if (takeV) begin nhd = takeR; nst = 1; end
    end else if (st == 1) begin
      if (!sl.waitrequest) begin
        if (held.write) begin
          nst = 0; nan = True;
          nax = RegRsp { rdata: 0, err: avmmDecodeErr(sl.response) };
        end else if (sl.readdatavalid) begin
          nst = 0; nan = True;
          nax = RegRsp { rdata: sl.readdata, err: avmmDecodeErr(sl.response) };
        end else begin
          nst = 2;
        end
      end
    end else if (sl.readdatavalid) begin
      nst = 0; nan = True;
      nax = RegRsp { rdata: sl.readdata, err: avmmDecodeErr(sl.response) };
    end
    st <= nst; held <= nhd; ansV <= nan; ansX <= nax;
  endrule

  method Action req(Bool valid, RegReq#(aw, dw) r);
    if (valid && st == 0 && !ansV) begin
      takeV <= True; takeR <= r;
    end
  endmethod
  method Bool        ready    = st == 0 && !ansV;
  method Bool        rspValid = ansV;
  method RegRsp#(dw) rsp      = ansX;
endmodule

interface AvmmMasterPins#(numeric type aw, numeric type dw);
  (* always_ready, result = "read" *)       method Bool               read;
  (* always_ready, result = "write" *)      method Bool               write;
  (* always_ready, result = "address" *)    method Bit#(aw)           address;
  (* always_ready, result = "writedata" *)  method Bit#(dw)           writedata;
  (* always_ready, result = "byteenable" *) method Bit#(TDiv#(dw, 8)) byteenable;
  (* always_ready, always_enabled, prefix = "" *)
  method Action rsp((* port = "waitrequest" *)   Bool     waitrequest,
                    (* port = "readdatavalid" *) Bool     readdatavalid,
                    (* port = "readdata" *)      Bit#(dw) readdata,
                    (* port = "response" *)      Bit#(2)  response);
endinterface

interface AvmmWire#(numeric type aw, numeric type dw);
  interface AvmmSlavePins#(aw, dw)  slave;
  interface AvmmMasterPins#(aw, dw) master;
endinterface

module mkAvmmWire(AvmmWire#(aw, dw));
  Wire#(Tuple5#(Bool, Bool, Bit#(aw), Bit#(dw), Bit#(TDiv#(dw, 8)))) reqW <- mkDWire(tuple5(False, False, 0, 0, 0));
  Wire#(Tuple4#(Bool, Bool, Bit#(dw), Bit#(2))) rspW <- mkDWire(tuple4(False, False, 0, 0));

  interface AvmmSlavePins slave;
    method Action req(Bool rd, Bool wr, Bit#(aw) adr, Bit#(dw) wd, Bit#(TDiv#(dw, 8)) be);
      reqW <= tuple5(rd, wr, adr, wd, be);
    endmethod
    method Bool     waitrequest   = tpl_1(rspW);
    method Bool     readdatavalid = tpl_2(rspW);
    method Bit#(dw) readdata      = tpl_3(rspW);
    method Bit#(2)  response      = tpl_4(rspW);
  endinterface

  interface AvmmMasterPins master;
    method Bool               read       = tpl_1(reqW);
    method Bool               write      = tpl_2(reqW);
    method Bit#(aw)           address    = tpl_3(reqW);
    method Bit#(dw)           writedata  = tpl_4(reqW);
    method Bit#(TDiv#(dw, 8)) byteenable = tpl_5(reqW);
    method Action rsp(Bool wr, Bool rdv, Bit#(dw) rd, Bit#(2) rs);
      rspW <= tuple4(wr, rdv, rd, rs);
    endmethod
  endinterface
endmodule

interface AvmmManager#(numeric type aw, numeric type dw);
  interface AvmmSlavePins#(aw, dw) pins;
  interface RegManager#(aw, dw)    mgr;
endinterface

module mkAvmmManager(AvmmManager#(aw, dw));
  Reg#(Bit#(2))                  st   <- mkReg(0); // 0=IDLE, 1=BUSY, 2=DONE
  Reg#(RegReq#(aw, dw))          held <- mkReg(unpack(0));
  Reg#(RegRsp#(dw))              rspR <- mkReg(unpack(0));
  Wire#(Bool)                    rspV <- mkDWire(False);
  Wire#(RegRsp#(dw))             rspX <- mkDWire(unpack(0));
  Wire#(Maybe#(RegReq#(aw, dw))) inW  <- mkDWire(tagged Invalid);

  rule step;
    Bit#(2) nst = st;
    RegReq#(aw, dw) nh = held;
    RegRsp#(dw) nrx = rspR;
    if (st == 0) begin
      if (inW matches tagged Valid .q) begin nst = 1; nh = q; end
    end else if (st == 1) begin
      if (rspV) begin nst = 2; nrx = rspX; end
    end else begin
      nst = 0;
    end
    st <= nst; held <= nh; rspR <= nrx;
  endrule

  interface AvmmSlavePins pins;
    method Action req(Bool rd, Bool wr, Bit#(aw) adr, Bit#(dw) wd, Bit#(TDiv#(dw, 8)) be);
      if (st == 0 && (rd || wr))
        inW <= tagged Valid RegReq { addr: adr, write: wr, wdata: wd, wstrb: be };
    endmethod
    method Bool     waitrequest   = st != 2;
    method Bool     readdatavalid = st == 2 && !held.write;
    method Bit#(dw) readdata      = rspR.rdata;
    method Bit#(2)  response      = avmmEncodeResp(rspR.err);
  endinterface

  interface RegManager mgr;
    method Bool            valid = st == 1;
    method RegReq#(aw, dw) req   = held;
    method Action ready(Bool r); noAction; endmethod
    method Action resp(Bool v, RegRsp#(dw) x);
      rspV <= v; rspX <= x;
    endmethod
  endinterface
endmodule

instance Bus#(AvmmSlavePins#(aw, dw), aw, dw);
  function Module#(AvmmSlavePins#(aw, dw)) bindT(RegTarget#(aw, dw) t) = mkAvmmBindT(t);
  function Module#(RegTarget#(aw, dw)) adopt(AvmmSlavePins#(aw, dw) p) = mkAvmmAdopt(p);
endinstance

// Flat 32-bit BVI blackbox adapters
interface AvmmMgrPins;
  (* always_ready *) method Bit#(1)  read;
  (* always_ready *) method Bit#(1)  write;
  (* always_ready *) method Bit#(32) address;
  (* always_ready *) method Bit#(32) writedata;
  (* always_ready *) method Bit#(4)  byteenable;
  (* always_ready, always_enabled *) method Action waitrequest(Bit#(1) v);
  (* always_ready, always_enabled *) method Action readdatavalid(Bit#(1) v);
  (* always_ready, always_enabled *) method Action readdata(Bit#(32) v);
  (* always_ready, always_enabled *) method Action response(Bit#(2) v);
endinterface

module mkAvmmMgr#(AvmmMgrPins p)(RegManager#(32, 32));
  Reg#(Bit#(2))         st   <- mkReg(0);
  Reg#(RegReq#(32, 32)) held <- mkReg(unpack(0));
  Reg#(RegRsp#(32))     rspR <- mkReg(unpack(0));
  Wire#(Bool)           rspV <- mkDWire(False);
  Wire#(RegRsp#(32))    rspX <- mkDWire(unpack(0));

  rule step;
    Bit#(2) nst = st;
    RegReq#(32, 32) nh = held;
    RegRsp#(32) nrx = rspR;
    if (st == 0) begin
      if (p.read == 1 || p.write == 1) begin
        nst = 1;
        nh = RegReq { addr: p.address, write: p.write == 1, wdata: p.writedata, wstrb: p.byteenable };
      end
    end else if (st == 1) begin
      if (rspV) begin nst = 2; nrx = rspX; end
    end else begin
      nst = 0;
    end
    p.waitrequest(pack(st != 2));
    p.readdatavalid(pack(st == 2 && !held.write));
    p.readdata(rspR.rdata);
    p.response(avmmEncodeResp(rspR.err));
    st <= nst; held <= nh; rspR <= nrx;
  endrule

  method Bool            valid = st == 1;
  method RegReq#(32, 32) req   = held;
  method Action ready(Bool r); noAction; endmethod
  method Action resp(Bool v, RegRsp#(32) x);
    rspV <= v; rspX <= x;
  endmethod
endmodule

interface AvmmTgtPins;
  (* always_ready, always_enabled *) method Action read(Bit#(1) v);
  (* always_ready, always_enabled *) method Action write(Bit#(1) v);
  (* always_ready, always_enabled *) method Action address(Bit#(32) v);
  (* always_ready, always_enabled *) method Action writedata(Bit#(32) v);
  (* always_ready, always_enabled *) method Action byteenable(Bit#(4) v);
  (* always_ready *) method Bit#(1)  waitrequest;
  (* always_ready *) method Bit#(1)  readdatavalid;
  (* always_ready *) method Bit#(32) readdata;
  (* always_ready *) method Bit#(2)  response;
endinterface

module mkAvmmTgtAdopt#(AvmmTgtPins p)(RegTarget#(32, 32));
  Reg#(Bit#(2))          st    <- mkReg(0);
  Reg#(RegReq#(32, 32))  held  <- mkReg(unpack(0));
  Reg#(Bool)             ansV  <- mkReg(False);
  Reg#(RegRsp#(32))      ansX  <- mkReg(unpack(0));
  Wire#(Bool)            takeV <- mkDWire(False);
  Wire#(RegReq#(32, 32)) takeR <- mkDWire(unpack(0));

  rule send;
    Bool go = st == 1;
    p.read(pack(go && !held.write));
    p.write(pack(go && held.write));
    p.address(held.addr);
    p.writedata(held.write ? held.wdata : 0);
    p.byteenable(held.write ? held.wstrb : 4'hF);
  endrule

  rule take;
    Bit#(2)         nst = st;
    Bool            nan = False;
    RegRsp#(32)     nax = ansX;
    RegReq#(32, 32) nhd = held;
    if (st == 0) begin
      if (takeV) begin nhd = takeR; nst = 1; end
    end else if (st == 1) begin
      if (p.waitrequest == 0) begin
        if (held.write) begin
          nst = 0; nan = True;
          nax = RegRsp { rdata: 0, err: avmmDecodeErr(p.response) };
        end else if (p.readdatavalid == 1) begin
          nst = 0; nan = True;
          nax = RegRsp { rdata: p.readdata, err: avmmDecodeErr(p.response) };
        end else begin
          nst = 2;
        end
      end
    end else if (p.readdatavalid == 1) begin
      nst = 0; nan = True;
      nax = RegRsp { rdata: p.readdata, err: avmmDecodeErr(p.response) };
    end
    st <= nst; held <= nhd; ansV <= nan; ansX <= nax;
  endrule

  method Action req(Bool valid, RegReq#(32, 32) r);
    if (valid && st == 0 && !ansV) begin
      takeV <= True; takeR <= r;
    end
  endmethod
  method Bool        ready    = st == 0 && !ansV;
  method Bool        rspValid = ansV;
  method RegRsp#(32) rsp      = ansX;
endmodule

// Avalon Streaming (Avalon-ST) adapters bridging hwcore StreamSrc / StreamSnk.
interface AvstMasterPins#(numeric type dw, numeric type kw);
  (* always_ready, result = "valid" *)         method Bool     valid;
  (* always_ready, result = "data" *)          method Bit#(dw) data;
  (* always_ready, result = "startofpacket" *) method Bool     sop;
  (* always_ready, result = "endofpacket" *)   method Bool     eop;
  (* always_ready, result = "empty" *)         method Bit#(8)  empty;
  (* always_ready, always_enabled, prefix = "" *)
  method Action ready((* port = "ready" *) Bool r);
endinterface

interface AvstSlavePins#(numeric type dw, numeric type kw);
  (* always_ready, always_enabled, prefix = "" *)
  method Action s_in((* port = "valid" *)         Bool     v,
                     (* port = "data" *)          Bit#(dw) d,
                     (* port = "startofpacket" *) Bool     sop,
                     (* port = "endofpacket" *)   Bool     eop,
                     (* port = "empty" *)         Bit#(8)  empty);
  (* always_ready, result = "ready" *) method Bool ready;
endinterface

module mkAvstBind#(StreamSrc#(dw, kw) s)(AvstMasterPins#(dw, kw));
  Reg#(Bool) inPkt <- mkReg(False);
  Wire#(Bool) rW   <- mkDWire(False);

  rule step (s.valid && rW);
    inPkt <= !s.data.last;
  endrule

  method Bool     valid = s.valid;
  method Bit#(dw) data  = s.data.data;
  method Bool     sop   = s.valid && !inPkt;
  method Bool     eop   = s.data.last;
  method Bit#(8)  empty = s.data.last ? avstKeepToEmpty(s.data.keep) : 0;
  method Action ready(Bool r);
    rW <= r;
    s.ready(r);
  endmethod
endmodule

module mkAvstAdopt#(StreamSnk#(dw, kw) d)(AvstSlavePins#(dw, kw));
  method Action s_in(Bool v, Bit#(dw) dat, Bool sop, Bool eop, Bit#(8) emp);
    d.beat(v, Beat { data: dat, keep: avstEmptyToKeep(eop, emp), last: eop });
  endmethod
  method Bool ready = d.ready;
endmodule

endpackage
