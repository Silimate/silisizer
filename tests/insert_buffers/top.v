module child (input i, output o, output p);
  BUF u1 (.A(i), .Y(o));
  BUF u2 (.A(o), .Y(p));
endmodule

module top (input clk, input a, output z, output y);
  wire q, w;
  DFF r1 (.CK(clk), .D(a), .Q(q));
  child c (.i(q), .o(z), .p(y));
  BUF g1 (.A(z), .Y(w));
  DFF r2 (.CK(clk), .D(w));
endmodule
