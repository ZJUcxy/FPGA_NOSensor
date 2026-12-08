// -----------------------------------------------------------------------------
// speed_ctrl.v : 速度环顶层（PI / LADRC 二选一，输出 dq 电流给定）
//
// 接口约定
//   clk_256m_i   256 MHz（3.906 ns）
//   tick_25k_i   电流环"发波完成"（25 kHz）。按上升沿触发，单拍或宽脉冲都可以，
//                每个载波周期只算一次。脉冲须已同步到 clk_256m_i。
//   enable_i     速度环使能；为 0 时清输出、电流环使能拉低
//   mode_i       0 = PI，1 = LADRC
//   spd_ref/fb   rpm，Q16.16（例：1000 rpm -> 65 536 000）
//   iq_ref_q31_o 电流给定，Q1.31 标幺（1.0 = I_base，默认 25 A）
//   id_ref_q31_o 固定 0（表贴式 id*=0；如需弱磁由上层叠加）
//   cur_en_o     电流环使能，与 iq_ref 同时有效
//
// 两个调节器同时运行（每个 tick 都更新），mode 只选择输出：
// 这样切换算法时积分/ESO 状态都是"热"的，输出不会跳变。
// -----------------------------------------------------------------------------
`timescale 1ns / 1ps

module speed_ctrl #(
    parameter signed [31:0] TS_Q31 = 32'sd85899        // 40 us，Q1.31
) (
    input  wire               clk_256m_i,
    input  wire               rst_n_i,
    input  wire               tick_25k_i,
    input  wire               enable_i,
    input  wire               mode_i,
    input  wire signed [31:0] spd_ref_q16_i,
    input  wire signed [31:0] spd_fb_q16_i,

    // PI 参数
    input  wire signed [31:0] kp_q16_i,
    input  wire signed [31:0] ki_q16_i,
    input  wire signed [31:0] int_lim_q16_i,

    // LADRC 参数
    input  wire signed [31:0] lc_wc_q16_i,
    input  wire signed [31:0] lc_wo_q16_i,
    input  wire signed [31:0] lc_b0_q16_i,
    input  wire signed [31:0] lc_inv_b0_q31_i,
    input  wire signed [31:0] lc_z2_lim_q16_i,

    // 公共
    input  wire signed [31:0] out_lim_q16_i,
    input  wire               int_clr_i,

    output reg  signed [31:0] id_ref_q31_o,
    output reg  signed [31:0] iq_ref_q31_o,
    output reg                cur_en_o,
    output reg                busy_o,
    output reg                done_o,
    output wire [3:0]         state_o
);
`include "spd_pkg.vh"

    localparam [1:0] ST_IDLE = 2'd0;
    localparam [1:0] ST_RUN  = 2'd1;

    reg [1:0] st;
    reg       start;
    reg       pi_ok, lc_ok;
    reg       tick_q;
    reg       clr_hold;           // 与本次 start 对齐的积分/ESO 清除
    reg signed [31:0] u_app;      // 上一拍实际施加的电流 pu（Q16.16），供 LADRC 的 ESO 使用
    wire      tick_rise = tick_25k_i & ~tick_q;
    wire      pi_done, lc_done;
    wire signed [31:0] pi_u, lc_u;

    wire pi_busy, lc_busy;

    assign state_o = {2'b00, st};

    spd_pi #(.TS_Q31(TS_Q31)) u_pi (
        .clk_i         (clk_256m_i),
        .rst_n_i       (rst_n_i),
        .start_i       (start),
        .ref_q16_i     (spd_ref_q16_i),
        .fb_q16_i      (spd_fb_q16_i),
        .kp_q16_i      (kp_q16_i),
        .ki_q16_i      (ki_q16_i),
        .out_lim_q16_i (out_lim_q16_i),
        .int_lim_q16_i (int_lim_q16_i),
        .integ_clr_i   (clr_hold),
        .u_q16_o       (pi_u),
        .done_o        (pi_done),
        .busy_o        (pi_busy)
    );

    spd_ladrc #(.TS_Q31(TS_Q31)) u_lc (
        .clk_i         (clk_256m_i),
        .rst_n_i       (rst_n_i),
        .start_i       (start),
        .ref_q16_i     (spd_ref_q16_i),
        .fb_q16_i      (spd_fb_q16_i),
        .u_prev_q16_i  (u_app),
        .wc_q16_i      (lc_wc_q16_i),
        .wo_q16_i      (lc_wo_q16_i),
        .b0_q16_i      (lc_b0_q16_i),
        .inv_b0_q31_i  (lc_inv_b0_q31_i),
        .z2_lim_q16_i  (lc_z2_lim_q16_i),
        .out_lim_q16_i (out_lim_q16_i),
        .integ_clr_i   (clr_hold),
        .u_q16_o       (lc_u),
        .done_o        (lc_done),
        .busy_o        (lc_busy)
    );

    // 选中的调节器输出 -> Q1.31
    wire signed [31:0] u_sel = mode_i ? lc_u : pi_u;
    wire signed [31:0] iq_c  = spd_q16_to_q31(u_sel);

    always @(posedge clk_256m_i or negedge rst_n_i) begin
        if (!rst_n_i) begin
            st            <= ST_IDLE;
            start         <= 1'b0;
            pi_ok         <= 1'b0;
            lc_ok         <= 1'b0;
            u_app         <= 32'sd0;
            id_ref_q31_o  <= 32'sd0;
            iq_ref_q31_o  <= 32'sd0;
            cur_en_o      <= 1'b0;
            busy_o        <= 1'b0;
            done_o        <= 1'b0;
            tick_q        <= 1'b0;
            clr_hold      <= 1'b0;
        end else begin
            tick_q <= tick_25k_i;
            start  <= 1'b0;
            done_o <= 1'b0;

            if (!enable_i) begin
                st           <= ST_IDLE;
                pi_ok        <= 1'b0;
                lc_ok        <= 1'b0;
                iq_ref_q31_o <= 32'sd0;
                u_app        <= 32'sd0;
                cur_en_o     <= 1'b0;
                busy_o       <= 1'b0;
                clr_hold     <= 1'b0;
            end else begin
                case (st)
                    ST_IDLE: begin
                        busy_o <= 1'b0;
                        if (tick_rise) begin
                            start    <= 1'b1;
                            clr_hold <= int_clr_i;
                            pi_ok    <= 1'b0;
                            lc_ok  <= 1'b0;
                            busy_o <= 1'b1;
                            st     <= ST_RUN;
                        end
                    end
                    ST_RUN: begin
                        if (pi_done) pi_ok <= 1'b1;
                        if (lc_done) lc_ok <= 1'b1;
                        if ((pi_ok | pi_done) && (lc_ok | lc_done)) begin
                            iq_ref_q31_o <= iq_c;
                            id_ref_q31_o <= 32'sd0;
                            u_app        <= u_sel;
                            cur_en_o     <= 1'b1;
                            done_o       <= 1'b1;
                            busy_o       <= 1'b0;
                            clr_hold     <= 1'b0;
                            pi_ok        <= 1'b0;
                            lc_ok        <= 1'b0;
                            st           <= ST_IDLE;
                        end
                    end
                    default: st <= ST_IDLE;
                endcase
            end
        end
    end

endmodule
