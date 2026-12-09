package AvalonTb;

import AvalonCfg::*;
import StmtFSM::*;
import ConfigReg::*;
import RegIf::*;
import Stream::*;
import AvalonCodec::*;
import Avalon::*;

module mkAvPeriph(RegIf#(AW, DW));
  Reg#(Bit#(DW)) v <- mkReg(0);
  method ActionValue#(RegRsp#(DW)) access(RegReq#(AW, DW) r);
    Bool er = r.addr == 'h0C;
    if (r.write && !er && r.addr == 'h04)
      v <= applyStrb(v, r.wdata, r.wstrb);
    return RegRsp { rdata: er ? 0 : v, err: er };
  endmethod
endmodule

module mkAvSlow#(Integer w)(RegTarget#(AW, DW));
  Reg#(Bit#(8))         cnt[2]  <- mkCReg(2, 0);
  Reg#(Bool)            busy[2] <- mkCReg(2, False);
  Reg#(Bool)            ansV[2] <- mkCReg(2, False);
  Reg#(RegReq#(AW, DW)) q[2]    <- mkCReg(2, unpack(0));
  Reg#(RegRsp#(DW))     ans[2]  <- mkCReg(2, unpack(0));
  Reg#(Bit#(DW))        v       <- mkReg(0);

  rule tick;
    if (busy[0] && cnt[0] == 0) begin
      let r = q[0];
      Bool er = r.addr == 'h0C;
      busy[0] <= False;
      ansV[0] <= True;
      ans[0]  <= RegRsp { rdata: er ? 0 : v, err: er };
      if (r.write && !er && r.addr == 'h04)
        v <= applyStrb(v, r.wdata, r.wstrb);
    end else begin
      if (busy[0]) cnt[0] <= cnt[0] - 1;
      ansV[0] <= False;
    end
  endrule

  method Action req(Bool valid, RegReq#(AW, DW) r);
    if (valid && !busy[1] && !ansV[1]) begin
      busy[1] <= True;
      cnt[1]  <= fromInteger(w);
      q[1]    <= r;
    end
  endmethod
  method Bool        ready    = !busy[1] && !ansV[1];
  method Bool        rspValid = ansV[1];
  method RegRsp#(DW) rsp      = ans[1];
endmodule

(* synthesize *)
module mkAvalonTb(Empty);
  RegIf#(AW, DW)        fastDev <- mkAvPeriph;
  RegTarget#(AW, DW)    slowDev <- mkAvSlow(2);
  AvmmSlavePins#(AW, DW) sa     <- mkAvmmBind(fastDev);
  AvmmSlavePins#(AW, DW) sbRaw  <- mkAvmmBindT(slowDev);
  RegTarget#(AW, DW)    sbAdp   <- mkAvmmAdopt(sbRaw);
  AvmmSlavePins#(AW, DW) sb     <- mkAvmmBindT(sbAdp);

  // Stream bridge test
  Reg#(Bool)               stV <- mkConfigReg(False);
  Reg#(Beat#(32, 4))       stB <- mkConfigReg(unpack(0));
  Reg#(Bool)               gotSt <- mkConfigReg(False);
  Reg#(Beat#(32, 4))       rxB <- mkConfigReg(unpack(0));

  StreamSrc#(32, 4) sSrc = interface StreamSrc;
    method Bool valid = stV;
    method Beat#(32, 4) data = stB;
    method Action ready(Bool r); noAction; endmethod
  endinterface;
  StreamSnk#(32, 4) sSnk = interface StreamSnk;
    method Action beat(Bool v, Beat#(32, 4) b);
      if (v) begin gotSt <= True; rxB <= b; end
    endmethod
    method Bool ready = True;
  endinterface;
  AvstMasterPins#(32, 4) stM <- mkAvstBind(sSrc);
  AvstSlavePins#(32, 4)  stS <- mkAvstAdopt(sSnk);

  AvmmMgrPins amStub = interface AvmmMgrPins;
    method Bit#(1)  read       = 0;
    method Bit#(1)  write      = 0;
    method Bit#(32) address    = 0;
    method Bit#(32) writedata  = 0;
    method Bit#(4)  byteenable = 0;
    method Action waitrequest(Bit#(1) v); noAction; endmethod
    method Action readdatavalid(Bit#(1) v); noAction; endmethod
    method Action readdata(Bit#(32) v); noAction; endmethod
    method Action response(Bit#(2) v); noAction; endmethod
  endinterface;
  RegManager#(32, 32) _amgr <- mkAvmmMgr(amStub);

  AvmmTgtPins atStub = interface AvmmTgtPins;
    method Action read(Bit#(1) v); noAction; endmethod
    method Action write(Bit#(1) v); noAction; endmethod
    method Action address(Bit#(32) v); noAction; endmethod
    method Action writedata(Bit#(32) v); noAction; endmethod
    method Action byteenable(Bit#(4) v); noAction; endmethod
    method Bit#(1)  waitrequest   = 0;
    method Bit#(1)  readdatavalid = 0;
    method Bit#(32) readdata      = 0;
    method Bit#(2)  response      = 0;
  endinterface;
  RegTarget#(32, 32) _atgt <- mkAvmmTgtAdopt(atStub);

  rule wireAvst;
    stS.s_in(stM.valid, stM.data, stM.sop, stM.eop, stM.empty);
    stM.ready(stS.ready);
  endrule

  Reg#(Bool) useB <- mkConfigReg(False);
  Reg#(Bool) rdPend <- mkConfigReg(False);
  Reg#(Bool) done <- mkConfigReg(False);
  Reg#(Bit#(DW)) gotD <- mkConfigReg(0);
  Reg#(Bit#(2))  gotR <- mkConfigReg(0);
  Reg#(Bool) fsmGo <- mkConfigReg(False);
  Reg#(Bool) reqW  <- mkConfigReg(False);
  Reg#(Bit#(AW)) reqA <- mkConfigReg(0);
  Reg#(Bit#(DW)) reqD <- mkConfigReg(0);
  Reg#(Bit#(TDiv#(DW, 8))) reqBe <- mkConfigReg(0);

  rule drive_req;
    sa.req(fsmGo && !useB && !reqW, fsmGo && !useB && reqW, reqA, reqD, reqBe);
    sb.req(fsmGo && useB  && !reqW, fsmGo && useB  && reqW, reqA, reqD, reqBe);
  endrule

  rule drive_rsp;
    let wreq = useB ? sb.waitrequest   : sa.waitrequest;
    let rdv  = useB ? sb.readdatavalid : sa.readdatavalid;
    let rda  = useB ? sb.readdata      : sa.readdata;
    let rsp  = useB ? sb.response      : sa.response;

    if (fsmGo && !wreq) begin
      fsmGo <= False;
      if (reqW) begin
        done <= True;
        gotR <= rsp;
      end else if (rdv) begin
        done <= True;
        gotD <= rda;
        gotR <= rsp;
      end else begin
        rdPend <= True;
      end
    end else if (rdPend && rdv) begin
      rdPend <= False;
      done   <= True;
      gotD   <= rda;
      gotR   <= rsp;
    end
  endrule

  function Stmt xfer(Bool b, Bool w, Bit#(AW) a, Bit#(DW) d, Bit#(TDiv#(DW, 8)) be);
    return seq
      action
        useB <= b; reqW <= w; reqA <= a; reqD <= d; reqBe <= be;
        done <= False; rdPend <= False; fsmGo <= True;
      endaction
      await(done);
    endseq;
  endfunction

  Reg#(Bit#(16)) wdCyc <- mkConfigReg(0);

  rule watchdog;
    wdCyc <= wdCyc + 1;
    if (wdCyc > 500) begin
      $display("FAIL TIMEOUT");
      $finish(1);
    end
  endrule

  mkAutoFSM(seq
    // Codec check
    if (avstEmptyToKeep(True, 8'd1) != 4'b0111 || avstKeepToEmpty(4'b0011) != 8'd2) action
      $display("FAIL avst codec");
      $finish(1);
    endaction
    // Stream round-trip
    action
      stV <= True;
      stB <= Beat { data: 32'hCAFE1234, keep: 4'b0011, last: True };
    endaction
    await(gotSt);
    action stV <= False; endaction
    if (rxB.data != 32'hCAFE1234 || rxB.keep != 4'b0011 || !rxB.last) action
      $display("FAIL avst stream data=%h keep=%b", rxB.data, rxB.keep);
      $finish(1);
    endaction
    // Fast bind
    xfer(False, True, 'h04, 'h55667788, '1);
    if (gotR != 0) action $display("FAIL fast wr resp=%b", gotR); $finish(1); endaction
    xfer(False, False, 'h04, 0, '1);
    if (gotD[31:0] != 32'h55667788 || gotR != 0) action $display("FAIL fast rd=%h", gotD); $finish(1); endaction
    xfer(False, False, 'h0C, 0, '1);
    if (!avmmDecodeErr(gotR)) action $display("FAIL fast expected SLAVEERROR"); $finish(1); endaction
    // Slow round-trip bindT -> adopt -> bindT
    xfer(True, True, 'h04, 'h13572468, '1);
    xfer(True, False, 'h04, 0, '1);
    if (gotD[31:0] != 32'h13572468 || gotR != 0) action $display("FAIL slow rd=%h", gotD); $finish(1); endaction
    xfer(True, True, 'h0C, 'h1, '1);
    if (!avmmDecodeErr(gotR)) action $display("FAIL slow wr err expected"); $finish(1); endaction
    $display("PASS AvalonTb");
  endseq);
endmodule

endpackage
