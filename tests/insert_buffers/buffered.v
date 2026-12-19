module child (input i, input n, output o, output p);
  BUF u1 (.A(i), .Y(o));
  BUF u2 (.A(n), .Y(p));
endmodule

module top (input clk, input a, output z, output y);
  wire q, w, tbuf_0_net, tbuf_1_net, tbuf_2_net;
  DFF r1 (.CK(clk), .D(a), .Q(q));
  BUF tbuf_2 (.A(q), .Y(tbuf_2_net));
  child c (.i(tbuf_2_net), .n(tbuf_0_net), .o(tbuf_1_net), .p(y));
  BUF tbuf_0 (.A(tbuf_1_net), .Y(tbuf_0_net));
  BUF tbuf_1 (.A(tbuf_0_net), .Y(z));
  BUF g1 (.A(z), .Y(w));
  DFF r2 (.CK(clk), .D(w));
endmodule
