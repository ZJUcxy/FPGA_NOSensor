// -----------------------------------------------------------------------------
// spd_mul.v : 32x32 有符号乘法器（4 级流水，256 MHz 友好）
//
// 为什么不用 prod <= a*b：
//   Kintex-7 的 DSP48E1 是 25x18，32 位 B 必须拆成两片并在 DSP 内部级联，
//   实测 "A -> PCOUT" 单条路径 2.88 ns，加上走线和时钟偏斜就超 3.9 ns。
//   这里把 a、b 都拆成 16 位，4 个 16x16 乘法各自落在 1 片 DSP 里（无级联），
//   再把 4 个积在 fabric 里分两级相加。
//
//   a = ah*2^16 + al,  b = bh*2^16 + bl
//   a*b = ah*bh*2^32 + (ah*bl + al*bh)*2^16 + al*bl
//       = x1*2^32 + s*2^16 + x4
//
// 流水：
//   S1  x1..x4 <= 4 个 16x16 积（DSP，P 寄存器）
//   S2  s  <= x2 + x3
//   S3  t  <= x1<<32 + s<<16
//   S4  p  <= t + x4
//
// 从 a/b 稳定到 p 有效：4 拍。FSM 用 SET -> WAIT(4 拍) -> USE 取结果。
// -----------------------------------------------------------------------------
`timescale 1ns / 1ps

module spd_mul (
    input  wire               clk_i,
    input  wire signed [31:0] a_i,
    input  wire signed [31:0] b_i,
    output wire signed [63:0] p_o
);
    wire signed [15:0] ah = a_i[31:16];
    wire        [15:0] al = a_i[15:0];
    wire signed [15:0] bh = b_i[31:16];
    wire        [15:0] bl = b_i[15:0];

    wire signed [31:0] bl_s = $signed({1'b0, bl});
    wire signed [31:0] al_s = $signed({1'b0, al});

    reg signed [31:0] x1, x2, x3;
    reg        [31:0] x4;
    reg signed [32:0] s;
    reg signed [63:0] t64, p64;

    always @(posedge clk_i) begin
        // S1：4 个 16x16，各 1 片 DSP
        x1 <= ah * bh;
        x2 <= ah * bl_s;
        x3 <= al_s * bh;
        x4 <= al * bl;
        // S2：中间项
        s  <= x2 + x3;
        // S3：x1<<32 + s<<16
        t64 <= ({{32{x1[31]}}, x1} <<< 32) + ({{31{s[32]}}, s} <<< 16);
        // S4：加上最低项
        p64 <= t64 + {32'd0, x4};
    end

    assign p_o = p64;

endmodule
