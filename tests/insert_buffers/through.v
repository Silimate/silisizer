module child (input clk, input i, output o);
  assign o = i;
  DFF r3 (.CK(clk), .D(i));
endmodule

module block (input clk, input d, output o);
  wire n;
  DFF r1 (.CK(clk), .D(d), .Q(n));
  child c (.clk(clk), .i(n), .o(o));
endmodule

module top (input clk, input a);
  wire m;
  block b (.clk(clk), .d(a), .o(m));
  DFF r2 (.CK(clk), .D(m));
endmodule
