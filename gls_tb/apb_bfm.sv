//-----------------------------------------------------------------------------
// apb_bfm : simple APB4 master BFM (thread safe through a semaphore, shared by
//           the CPU threads and the DMAC model of the testbench)
//-----------------------------------------------------------------------------
`timescale 1ns/1ps
module apb_bfm (
  input  logic        clk,
  output logic        psel,
  output logic        penable,
  output logic        pwrite,
  output logic [11:0] paddr,
  output logic [31:0] pwdata,
  output logic [3:0]  pstrb,
  input  logic [31:0] prdata,
  input  logic        pready,
  input  logic        pslverr
);

  semaphore lock;

  initial begin
    lock    = new(1);
    psel    = 1'b0;
    penable = 1'b0;
    pwrite  = 1'b0;
    paddr   = '0;
    pwdata  = '0;
    pstrb   = '0;
  end

  task automatic xfer(input bit w, input logic [11:0] a, input logic [31:0] d,
                      input logic [3:0] s, output logic [31:0] r, output bit err);
    lock.get(1);
    @(posedge clk); #1;
    psel    = 1'b1;
    penable = 1'b0;
    pwrite  = w;
    paddr   = a;
    pwdata  = w ? d : 32'h0;
    pstrb   = w ? s : 4'h0;
    @(posedge clk); #1;
    penable = 1'b1;
    do @(negedge clk); while (pready !== 1'b1);
    r   = prdata;
    err = pslverr;
    @(posedge clk); #1;
    psel    = 1'b0;
    penable = 1'b0;
    pwrite  = 1'b0;
    lock.put(1);
  endtask

  task automatic wr(input logic [11:0] a, input logic [31:0] d);
    logic [31:0] r; bit e;
    xfer(1'b1, a, d, 4'hF, r, e);
  endtask

  task automatic wr_s(input logic [11:0] a, input logic [31:0] d, input logic [3:0] s,
                      output bit e);
    logic [31:0] r;
    xfer(1'b1, a, d, s, r, e);
  endtask

  task automatic wr_e(input logic [11:0] a, input logic [31:0] d, output bit e);
    logic [31:0] r;
    xfer(1'b1, a, d, 4'hF, r, e);
  endtask

  task automatic rd(input logic [11:0] a, output logic [31:0] d);
    bit e;
    xfer(1'b0, a, 32'h0, 4'h0, d, e);
  endtask

  task automatic rd_e(input logic [11:0] a, output logic [31:0] d, output bit e);
    xfer(1'b0, a, 32'h0, 4'h0, d, e);
  endtask

  // (added for tb_power) n back-to-back APB transfers to ANOTHER slave of a
  // shared bus: PADDR / PWDATA / PSTRB / PWRITE / PENABLE toggle, PSEL of this
  // slave stays 0 (exercises the operand isolation of the IP)
  task automatic foreign(input int n);
    lock.get(1);
    repeat (n) begin
      @(posedge clk); #1;
      psel    = 1'b0;
      penable = 1'b0;
      pwrite  = $urandom;
      paddr   = $urandom;
      pwdata  = $urandom;
      pstrb   = $urandom;
      @(posedge clk); #1;
      penable = 1'b1;
    end
    @(posedge clk); #1;
    penable = 1'b0;
    pwrite  = 1'b0;
    paddr   = '0;
    pwdata  = '0;
    pstrb   = '0;
    lock.put(1);
  endtask

endmodule
