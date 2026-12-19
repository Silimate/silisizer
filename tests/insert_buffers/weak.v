module top (input clk, input a, input b, output x, output y, output z);
  wire m, n;
  BUF u0 (.A(a), .Y(m));
  BUF u1 (.A(m), .Y(n));
  BUF u2 (.A(n), .Y(x));
  BUF u3 (.A(n), .Y(y));
  BUF u4 (.A(b), .Y(z));
endmodule
