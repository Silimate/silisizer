module top (input clk, input a, output x, output y, output w);
  wire n, d;
  BUF u1 (.A(a), .Y(n));
  BUF u2 (.A(n), .Y(x));
  BUF u3 (.A(n), .Y(d));
  BUF u4 (.A(d), .Y(y));
  BUF u5 (.A(d), .Y(w));
endmodule
