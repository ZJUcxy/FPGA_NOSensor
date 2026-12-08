// -----------------------------------------------------------------------------
// spd_pkg.vh : 速度环公共定点运算函数
// 注意：本文件按"模块内 include"使用（函数是模块作用域），不要加 include guard，
// 否则同一编译单元里后续模块会因宏已定义而拿不到函数。
// 约定：
//   * 速度     rpm, Q16.16（1000 rpm = 65 536 000）
//   * 电流     Q1.31 标幺（1.0 = I_base，默认 25 A）
//   * 时间     秒，Q1.31（40 us = 85 899）
//   * 全部乘法 int32 x int32 -> int64，右移后饱和到 int32
// -----------------------------------------------------------------------------

// 64 位 -> 32 位饱和
function signed [31:0] spd_sat64;
    input signed [63:0] v;
    begin
        if (v > 64'sd2147483647)
            spd_sat64 = 32'sh7fffffff;
        else if (v < -64'sd2147483648)
            spd_sat64 = 32'sh80000000;
        else
            spd_sat64 = v[31:0];
    end
endfunction

// 32 + 32 饱和（33 位中间和）
function signed [31:0] spd_add;
    input signed [31:0] a;
    input signed [31:0] b;
    reg signed [32:0] s;
    begin
        s = {a[31], a} + {b[31], b};
        if (s > 33'sd2147483647)
            spd_add = 32'sh7fffffff;
        else if (s < -33'sd2147483648)
            spd_add = 32'sh80000000;
        else
            spd_add = s[31:0];
    end
endfunction

// 32 - 32 饱和（33 位中间差）
function signed [31:0] spd_sub;
    input signed [31:0] a;
    input signed [31:0] b;
    reg signed [32:0] s;
    begin
        s = {a[31], a} - {b[31], b};
        if (s > 33'sd2147483647)
            spd_sub = 32'sh7fffffff;
        else if (s < -33'sd2147483648)
            spd_sub = 32'sh80000000;
        else
            spd_sub = s[31:0];
    end
endfunction

// 对称限幅 ±lim（lim 为负按 0 处理）
function signed [31:0] spd_clamp;
    input signed [31:0] v;
    input signed [31:0] lim;
    begin
        if (lim <= 0)
            spd_clamp = 32'sd0;
        else if (v > lim)
            spd_clamp = lim;
        else if (v < -lim)
            spd_clamp = -lim;
        else
            spd_clamp = v;
    end
endfunction

// Q16.16 -> Q1.31（左移 15，饱和）
function signed [31:0] spd_q16_to_q31;
    input signed [31:0] v;
    reg signed [63:0] t;
    begin
        t = {{32{v[31]}}, v} <<< 15;
        spd_q16_to_q31 = spd_sat64(t);
    end
endfunction

// 输出越限且误差方向一致（条件积分抗饱和）
function spd_push_out;
    input signed [31:0] y;
    input signed [31:0] lim;
    input signed [31:0] e;
    begin
        spd_push_out = ((y > lim) && (e > 0)) || ((y < -lim) && (e < 0));
    end
endfunction
