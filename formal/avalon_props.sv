module avalon_props (
  input logic        clk,
  input logic        rst_n,
  input logic        av_rd,
  input logic        av_wr,
  input logic [7:0]  av_addr,
  input logic [31:0] av_wdata,
  input logic [3:0]  av_be
);
  logic        av_waitreq, av_rdvalid;
  logic [31:0] av_rddata;
  logic [1:0]  av_resp;
  logic [2:0]  cyc;
  logic [31:0] shadow_word, exp_rd;
  logic        exp_rv;
  logic [1:0]  exp_resp;

  mkAvalonFormalTop dut (
    .CLK(clk),
    .RST_N(rst_n),
    .avReq_rd(av_rd),
    .avReq_wr(av_wr),
    .avReq_addr(av_addr),
    .avReq_wdata(av_wdata),
    .avReq_be(av_be),
    .avWaitReq(av_waitreq),
    .avRdValid(av_rdvalid),
    .avRdData(av_rddata),
    .avResp(av_resp)
  );

  function automatic logic [31:0] apply_strb(logic [31:0] o, logic [31:0] n, logic [3:0] s);
    apply_strb[7:0]   = s[0] ? n[7:0]   : o[7:0];
    apply_strb[15:8]  = s[1] ? n[15:8]  : o[15:8];
    apply_strb[23:16] = s[2] ? n[23:16] : o[23:16];
    apply_strb[31:24] = s[3] ? n[31:24] : o[31:24];
  endfunction

  initial cyc = 3'd0;
  always @(*) begin
    assume (rst_n == (cyc != 3'd0));
    assume (!(av_rd && av_wr));
  end

  always @(posedge clk) begin
    cyc <= (cyc == 3'd7) ? 3'd7 : (cyc + 3'd1);
    if (!rst_n) begin
      shadow_word <= 32'd0;
      exp_rd      <= 32'd0;
      exp_rv      <= 1'b0;
      exp_resp    <= 2'b00;
    end else begin
      if (av_rd) begin
        exp_rv   <= 1'b1;
        exp_rd   <= shadow_word;
        exp_resp <= (av_addr == 8'h00) ? 2'b00 : 2'b10;
      end else begin
        exp_rv <= 1'b0;
        if (av_wr && av_addr == 8'h00) begin
          shadow_word <= apply_strb(shadow_word, av_wdata, av_be);
        end
      end
    end
  end

  always @(posedge clk) if (rst_n) begin
    p_no_wait:      assert (av_waitreq == 1'b0);
    p_rdvalid:      assert (av_rdvalid == exp_rv);
    if (av_wr && !av_rd && !av_rdvalid) begin
      p_unmapped_err_resp: assert ((av_addr == 8'h00) ? (av_resp == 2'b00) : (av_resp == 2'b10));
    end
    if (av_rdvalid) begin
      p_rd_resp: assert (av_resp == exp_resp);
      if (exp_resp == 2'b00) p_rd_data: assert (av_rddata == exp_rd);
    end
  end
endmodule
