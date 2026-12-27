module child (input clk, input i, output o);
  assign o = i;
  DFF r3 (.CK(clk), .D(i));
endmodule

module block (input clk, input d, output o);
  wire n;
  DFF r1 (.CK(clk), .D(d), .Q(n));
  child c (.clk(clk), .i(n), .o(o));
endmodule

module wrap (input clk, input d, output o);
  block b (.clk(clk), .d(d), .o(o));
endmodule

module top (input clk, input a);
  wire x;
  wrap w (.clk(clk), .d(a), .o(x));
  DFF r2 (.CK(clk), .D(x));
endmodule
