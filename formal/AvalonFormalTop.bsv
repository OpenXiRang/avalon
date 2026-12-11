package AvalonFormalTop;

import RegIf::*;
import Avalon::*;

interface AvalonFormalIfc;
  (* always_ready, always_enabled *)
  method Action avReq(Bool rd, Bool wr, Bit#(8) addr, Bit#(32) wdata, Bit#(4) be);
  (* always_ready *) method Bool     avWaitReq;
  (* always_ready *) method Bool     avRdValid;
  (* always_ready *) method Bit#(32) avRdData;
  (* always_ready *) method Bit#(2)  avResp;
endinterface

(* synthesize *)
module mkAvalonFormalTop(AvalonFormalIfc);
  Reg#(Bit#(32)) word <- mkReg(32'h0);

  RegIf#(8, 32) rf = interface RegIf;
      method ActionValue#(RegRsp#(32)) access(RegReq#(8, 32) r);
        if (r.addr != 0)
          return regErr;
        else begin
          if (r.write)
            word <= applyStrb(word, r.wdata, r.wstrb);
          return regOk(word);
        end
      endmethod
    endinterface;

  AvmmSlavePins#(8, 32) sl <- mkAvmmBind(rf);

  method Action avReq(Bool rd, Bool wr, Bit#(8) addr, Bit#(32) wdata, Bit#(4) be) =
    sl.req(rd, wr, addr, wdata, be);
  method Bool     avWaitReq = sl.waitrequest;
  method Bool     avRdValid = sl.readdatavalid;
  method Bit#(32) avRdData  = sl.readdata;
  method Bit#(2)  avResp    = sl.response;
endmodule

endpackage
