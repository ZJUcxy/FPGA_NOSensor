// -----------------------------------------------------------------------------
// tb_speed_ctrl.v : speed_ctrl 自检 testbench
//
// 覆盖：
//   T0  PI   单拍手算值（bit 级）
//   T1  LADRC 单拍手算值
//   T2  PI   0->1000 rpm 阶跃：稳态误差、超调
//   T3  LADRC 同阶跃
//   T4  PI   负载扰动（0.3 pu）恢复
//   T5  LADRC 负载扰动恢复
//   T6  PI   输出限幅 + 抗积分饱和（限幅 0.2 pu，3000 rpm 指令后回落）
//   T7  模式热切换（PI->LADRC）输出不跳变
//   T8  真实 25 kHz 节拍（10240 clk/tick）下计算延迟与余量
//
// 被控对象（离散）：ω[k+1] = ω[k] + Ts*(b0*u[k] - TL)
//   ω rpm Q16.16，u pu Q16.16，b0 = 15040 (rpm/s)/pu（300V/25A 电机）
// -----------------------------------------------------------------------------
`timescale 1ns / 1ps

module tb_speed_ctrl;

    // ---------------- 时钟 ----------------
    reg clk = 1'b0;
    always #1.953125 clk = ~clk;             // 256 MHz

    // ---------------- DUT 端口 ----------------
    reg               rst_n;
    reg               tick;
    reg               enable;
    reg               mode;                  // 0=PI 1=LADRC
    reg  signed [31:0] spd_ref;
    reg  signed [31:0] spd_fb;
    reg  signed [31:0] kp, ki, int_lim;
    reg  signed [31:0] lc_wc, lc_wo, lc_b0, lc_ib0, lc_z2lim;
    reg  signed [31:0] out_lim;
    reg               int_clr;

    wire signed [31:0] id_ref, iq_ref;
    wire               cur_en, busy, done;
    wire [3:0]         state;

    localparam signed [31:0] TS_Q31 = 32'sd85899;   // 40 us

    speed_ctrl #(.TS_Q31(TS_Q31)) dut (
        .clk_256m_i     (clk),
        .rst_n_i        (rst_n),
        .tick_25k_i     (tick),
        .enable_i       (enable),
        .mode_i         (mode),
        .spd_ref_q16_i  (spd_ref),
        .spd_fb_q16_i   (spd_fb),
        .kp_q16_i       (kp),
        .ki_q16_i       (ki),
        .int_lim_q16_i  (int_lim),
        .lc_wc_q16_i    (lc_wc),
        .lc_wo_q16_i    (lc_wo),
        .lc_b0_q16_i    (lc_b0),
        .lc_inv_b0_q31_i(lc_ib0),
        .lc_z2_lim_q16_i(lc_z2lim),
        .out_lim_q16_i  (out_lim),
        .int_clr_i      (int_clr),
        .id_ref_q31_o   (id_ref),
        .iq_ref_q31_o   (iq_ref),
        .cur_en_o       (cur_en),
        .busy_o         (busy),
        .done_o         (done),
        .state_o        (state)
    );

    // ---------------- 参数（Q16.16） ----------------
    localparam signed [31:0] P_KP      = 32'd686;            // 0.01047 pu/rpm  (=2.5 A/(rad/s))
    localparam signed [31:0] P_KI      = 32'd32942;          // 0.5026 pu/(rpm*s) (=120 A/(rad/s)/s)
    localparam signed [31:0] P_INTLIM  = 32'd98304;          // 1.5 pu
    localparam signed [31:0] P_OUTLIM  = 32'd65536;          // 1.0 pu
    localparam signed [31:0] P_WC      = 32'd8235496;        // 2pi*20 rad/s
    localparam signed [31:0] P_WO      = 32'd41177481;       // 2pi*100 rad/s
    localparam signed [31:0] P_B0      = 32'd985661440;      // 15040 (rpm/s)/pu
    localparam signed [31:0] P_IB0     = 32'd142784;         // 2^31/15040
    localparam signed [31:0] P_Z2LIM   = 32'd1971322880;     // 2*b0

    localparam signed [31:0] RPM1000   = 32'd65536000;       // 1000 rpm Q16.16
    localparam signed [31:0] RPM3000   = 32'd196608000;

    // ---------------- 对象模型 ----------------
    reg signed [31:0] omega;          // rpm Q16.16
    reg signed [31:0] tl_q16;         // 负载 rpm/s Q16.16
    reg signed [31:0] b0_plant;

    integer errors = 0;
    integer i;

    // 一次节拍：拉高一个周期，等 DUT 算完
    task do_tick;
        integer w;
        begin
            @(negedge clk); tick = 1'b1;
            spd_fb = omega;
            @(negedge clk); tick = 1'b0;
            // 最多等 64 拍
            w = 0;
            while (busy && w < 200) begin @(posedge clk); w = w + 1; end
            if (w >= 200) begin
                $display("[FAIL] busy timeout at t=%0t", $time);
                errors = errors + 1;
            end
            @(posedge clk);
        end
    endtask

    // 一步对象积分
    task plant_step;
        reg signed [63:0] acc, dw;
        begin
            acc = (b0_plant * (iq_ref >>> 15)) >>> 16;   // rpm/s Q16.16
            acc = acc - tl_q16;
            dw  = (acc * TS_Q31) >>> 31;                 // rpm Q16.16
            omega = omega + dw;
        end
    endtask

    task run_ticks(input integer n);
        begin
            for (i = 0; i < n; i = i + 1) begin
                do_tick;
                plant_step;
            end
        end
    endtask

    task check_near(input signed [31:0] got, input signed [31:0] exp,
                    input signed [31:0] tol, input [255:0] name);
        begin
            if ((got - exp > tol) || (exp - got > tol)) begin
                $display("[FAIL] %0s: got %0d exp %0d tol %0d", name, got, exp, tol);
                errors = errors + 1;
            end else
                $display("[ ok ] %0s: %0d (exp %0d +-%0d)", name, got, exp, tol);
        end
    endtask

    task check_range(input signed [31:0] got, input signed [31:0] lo,
                     input signed [31:0] hi, input [255:0] name);
        begin
            if (got < lo || got > hi) begin
                $display("[FAIL] %0s: got %0d not in [%0d,%0d]", name, got, lo, hi);
                errors = errors + 1;
            end else
                $display("[ ok ] %0s: %0d in [%0d,%0d]", name, got, lo, hi);
        end
    endtask

    integer peak;
    integer settle;
    reg signed [31:0] err;

    initial begin
        $display("==== tb_speed_ctrl start ====");
        rst_n   = 1'b0;
        tick    = 1'b0;
        enable  = 1'b0;
        mode    = 1'b0;
        spd_ref = 0;
        spd_fb  = 0;
        kp      = P_KP;
        ki      = P_KI;
        int_lim = P_INTLIM;
        out_lim = P_OUTLIM;
        lc_wc   = P_WC;
        lc_wo   = P_WO;
        lc_b0   = P_B0;
        lc_ib0  = P_IB0;
        lc_z2lim= P_Z2LIM;
        int_clr = 1'b0;
        omega   = 0;
        tl_q16  = 0;
        b0_plant= P_B0;

        repeat (10) @(posedge clk);
        rst_n = 1'b1;
        repeat (5) @(posedge clk);

        // ---------------------------------------------------------------
        // T0: PI 单拍手算
        //   e=10 rpm -> p=6860 (Q16.16)，积分本拍不进入输出
        //   iq = 6860 << 15 = 224788480
        // ---------------------------------------------------------------
        $display("-- T0 PI unit step --");
        enable  = 1'b1;
        mode    = 1'b0;
        spd_ref = 32'd655360;      // 10 rpm
        omega   = 0;
        int_clr = 1'b0;
        do_tick;
        check_near(iq_ref, 32'd224788480, 32'd64, "T0 PI iq");
        check_near(id_ref, 32'sd0, 32'sd0, "T0 id=0");
        if (cur_en !== 1'b1) begin
            $display("[FAIL] T0 cur_en");
            errors = errors + 1;
        end else
            $display("[ ok ] T0 cur_en=1");

        // ---------------------------------------------------------------
        // T0b: 负误差，检验 16x16 有符号乘法
        // ---------------------------------------------------------------
        $display("-- T0b PI negative error --");
        rst_n = 1'b0; repeat (4) @(posedge clk); rst_n = 1'b1;
        enable = 1'b1; mode = 1'b0;
        spd_ref = 0;
        omega   = 32'd655360;      // fb=10 rpm, e=-10
        do_tick;
        check_near(iq_ref, -32'sd224788480, 32'sd64, "T0b PI iq");

        // ---------------------------------------------------------------
        // T1: LADRC 单拍手算
        //   清状态后 e=10 rpm。wc*inv_b0 先收成 547 (Q16.16 pu/rpm)
        //   u = 547*10 = 5470 -> iq = 5470<<15 = 179240960
        // ---------------------------------------------------------------
        $display("-- T1 LADRC unit step --");
        rst_n = 1'b0; repeat (4) @(posedge clk); rst_n = 1'b1;
        enable  = 1'b1;
        mode    = 1'b1;
        spd_ref = 0;
        omega   = 0;
        int_clr = 1'b1;
        do_tick;                    // 清 ESO（指令为 0，输出 0，u_prev 归零）
        int_clr = 1'b0;
        spd_ref = 32'd655360;       // 10 rpm
        do_tick;
        check_near(iq_ref, 32'd179240960, 32'd64, "T1 LADRC iq");

        // ---------------------------------------------------------------
        // T2: PI 0 -> 1000 rpm
        // ---------------------------------------------------------------
        $display("-- T2 PI 0->1000 rpm --");
        rst_n = 1'b0; repeat (4) @(posedge clk); rst_n = 1'b1;
        enable = 1'b1; mode = 1'b0; omega = 0; tl_q16 = 0;
        spd_ref = RPM1000;
        peak = 0;
        settle = -1;
        for (i = 0; i < 3200; i = i + 1) begin
            do_tick;
            plant_step;
            if (omega > peak) peak = omega;
            if (settle < 0 && (omega > RPM1000 - 32'd655360) && (iq_ref < 32'd4000000))
                settle = i;
        end
        err = RPM1000 - omega;
        check_range(err, -32'sd327680, 32'sd327680, "T2 final err <5rpm");
        check_range(peak, RPM1000 - 32'sd65536, RPM1000 + 32'sd6553600, "T2 overshoot <10%");
        $display("       settle tick=%0d, peak=%0d rpm", settle, peak / 65536);

        // ---------------------------------------------------------------
        // T3: LADRC 0 -> 1000 rpm
        // ---------------------------------------------------------------
        $display("-- T3 LADRC 0->1000 rpm --");
        rst_n = 1'b0; repeat (4) @(posedge clk); rst_n = 1'b1;
        enable = 1'b1; mode = 1'b1; omega = 0; tl_q16 = 0;
        spd_ref = RPM1000;
        peak = 0;
        for (i = 0; i < 3200; i = i + 1) begin
            do_tick;
            plant_step;
            if (omega > peak) peak = omega;
        end
        err = RPM1000 - omega;
        check_range(err, -32'sd655360, 32'sd655360, "T3 final err <10rpm");
        check_range(peak, RPM1000 - 32'sd65536, RPM1000 + 32'sd13107200, "T3 overshoot <20%");
        $display("       peak=%0d rpm", peak / 65536);

        // ---------------------------------------------------------------
        // T4: PI 负载扰动 0.3 pu
        // ---------------------------------------------------------------
        $display("-- T4 PI load step 0.3pu --");
        rst_n = 1'b0; repeat (4) @(posedge clk); rst_n = 1'b1;
        enable = 1'b1; mode = 1'b0; omega = 0; tl_q16 = 0;
        spd_ref = RPM1000;
        run_ticks(2200);
        tl_q16 = 32'sd295698432;          // 0.3*b0  rpm/s
        run_ticks(2200);
        err = RPM1000 - omega;
        check_range(err, -32'sd983040, 32'sd983040, "T4 recover <15rpm");
        tl_q16 = 0;

        // ---------------------------------------------------------------
        // T5: LADRC 负载扰动 0.3 pu
        // ---------------------------------------------------------------
        $display("-- T5 LADRC load step 0.3pu --");
        rst_n = 1'b0; repeat (4) @(posedge clk); rst_n = 1'b1;
        enable = 1'b1; mode = 1'b1; omega = 0; tl_q16 = 0;
        spd_ref = RPM1000;
        run_ticks(2200);
        tl_q16 = 32'sd295698432;
        run_ticks(2200);
        err = RPM1000 - omega;
        $display("       v=%0d rpm iq=%0d z1=%0d z2=%0d tl=%0d",
                 omega / 65536, iq_ref, dut.u_lc.z1, dut.u_lc.z2, tl_q16);
        check_range(err, -32'sd983040, 32'sd983040, "T5 recover <15rpm");
        tl_q16 = 0;

        // ---------------------------------------------------------------
        // T6: 输出限幅 + 抗积分饱和
        //   限幅 0.2 pu，指令 3000 rpm 持续 300 拍后回 0
        // ---------------------------------------------------------------
        $display("-- T6 PI saturation / anti-windup --");
        rst_n = 1'b0; repeat (4) @(posedge clk); rst_n = 1'b1;
        enable = 1'b1; mode = 1'b0; omega = 0; tl_q16 = 0;
        out_lim = 32'sd13107;               // 0.2 pu
        spd_ref = RPM3000;
        run_ticks(800);
        check_near(iq_ref, 32'sd13107 <<< 15, 32'sd65536, "T6 iq=limit");
        spd_ref = 0;
        run_ticks(1200);
        check_range(iq_ref, -32'sd21500000, 32'sd21500000, "T6 unwind: iq ~0");
        out_lim = P_OUTLIM;

        // ---------------------------------------------------------------
        // T7: 模式热切换（PI -> LADRC），输出不应跳变
        // ---------------------------------------------------------------
        $display("-- T7 mode switch --");
        rst_n = 1'b0; repeat (4) @(posedge clk); rst_n = 1'b1;
        enable = 1'b1; mode = 1'b0; omega = 0; tl_q16 = 0;
        spd_ref = RPM1000;
        run_ticks(2200);
        begin : sw
            reg signed [31:0] iq_pi, iq_lc;
            iq_pi = iq_ref;
            mode  = 1'b1;
            do_tick;
            iq_lc = iq_ref;
            $display("       iq PI=%0d  LADRC=%0d  diff=%0d", iq_pi, iq_lc, iq_lc - iq_pi);
            check_range(iq_lc - iq_pi, -32'sd644245094, 32'sd644245094, "T7 bump <30%FS");
        end

        // ---------------------------------------------------------------
        // T8: 真实 25 kHz 节拍下的延迟与余量
        // ---------------------------------------------------------------
        $display("-- T8 real 25 kHz tick timing --");
        rst_n = 1'b0; repeat (4) @(posedge clk); rst_n = 1'b1;
        enable = 1'b1; mode = 1'b0; omega = 0; spd_fb = 0; spd_ref = RPM1000;
        begin : tm
            integer cyc;
            @(negedge clk); tick = 1'b1;
            @(negedge clk); tick = 1'b0;
            cyc = 0;
            while (!done && cyc < 10240) begin @(posedge clk); cyc = cyc + 1; end
            $display("       latency = %0d clk (budget 10240)", cyc);
            if (cyc >= 10240 || cyc > 160) begin
                $display("[FAIL] T8 latency too long");
                errors = errors + 1;
            end else
                $display("[ ok ] T8 latency %0d < 160", cyc);
            check_near(iq_ref, 32'sd2147483647, 32'sd0, "T8 iq saturated");
        end

        // ---------------------------------------------------------------
        // T9: 发波完成是宽脉冲时，每个上升沿只算一次
        // ---------------------------------------------------------------
        $display("-- T9 wide tick --");
        rst_n = 1'b0; repeat (4) @(posedge clk); rst_n = 1'b1;
        enable = 1'b1; mode = 1'b0; omega = 0; spd_fb = 0; spd_ref = RPM1000;
        begin : wide
            integer dones;
            dones = 0;
            @(negedge clk); tick = 1'b1;
            repeat (220) begin
                @(posedge clk);
                #0.1;
                if (done) dones = dones + 1;
            end
            tick = 1'b0;
            $display("       dones while tick held = %0d", dones);
            if (dones != 1) begin
                $display("[FAIL] T9 expected 1 update, got %0d", dones);
                errors = errors + 1;
            end else
                $display("[ ok ] T9 single update on wide tick");
        end

        // ---------------------------------------------------------------
        // T10: int_clr 只与 tick 对齐一拍，积分必须被清掉
        //   连续两拍后 u = 6873；清除拍回到纯 P 项 6860
        // ---------------------------------------------------------------
        $display("-- T10 clr pulse --");
        rst_n = 1'b0; repeat (4) @(posedge clk); rst_n = 1'b1;
        enable = 1'b1; mode = 1'b0; omega = 0; int_clr = 1'b0;
        spd_ref = 32'd655360;
        do_tick;
        do_tick;
        check_near(iq_ref, 32'd225214464, 32'd64, "T10 iq with I");
        @(negedge clk);
        int_clr = 1'b1;
        tick    = 1'b1;
        spd_fb  = omega;
        @(negedge clk);
        tick    = 1'b0;
        int_clr = 1'b0;
        begin : clrwait
            integer w;
            w = 0;
            while (busy && w < 200) begin @(posedge clk); w = w + 1; end
            @(posedge clk);
        end
        check_near(iq_ref, 32'd224788480, 32'd64, "T10 iq after clr");

        // ---------------------------------------------------------------
        // T11: 关闭速度环，电流给定与电流环使能同时撤销
        // ---------------------------------------------------------------
        $display("-- T11 disable --");
        enable = 1'b0;
        repeat (4) @(posedge clk);
        check_near(iq_ref, 32'sd0, 32'sd0, "T11 iq=0");
        check_near(id_ref, 32'sd0, 32'sd0, "T11 id=0");
        if (cur_en !== 1'b0) begin
            $display("[FAIL] T11 cur_en");
            errors = errors + 1;
        end else
            $display("[ ok ] T11 cur_en=0");

        // ---------------------------------------------------------------
        $display("==== done: %0d errors ====", errors);
        if (errors == 0) $display("SIM PASS");
        else             $display("SIM FAIL");
        $finish;
    end

    // 看门狗
    initial begin
        #50_000_000;
        $display("[FAIL] watchdog timeout");
        $display("SIM FAIL");
        $finish;
    end

endmodule
