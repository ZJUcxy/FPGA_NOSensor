# -----------------------------------------------------------------------------
# synth_speed_ctrl.tcl : 速度环 256 MHz 时序收敛验证（Vivado 2022.2）
#
# 用法：
#   vivado -mode batch -source scripts/synth_speed_ctrl.tcl
#
# 产物：build/spd_timing/（工程）、timing_summary.rpt、utilization.rpt、wns.txt
# 判据：WNS >= 0（256 MHz，周期 3.90625 ns）
# -----------------------------------------------------------------------------
set origin [file normalize [file join [file dirname [info script]] ..]]
set build  [file join $origin build spd_timing]
file delete -force $build
file mkdir $build

create_project spd_timing $build -part xc7k325tffg900-2 -force
set_property target_language Verilog [current_project]

add_files [list \
    [file join $origin rtl spd spd_mul.v] \
    [file join $origin rtl spd spd_pi.v] \
    [file join $origin rtl spd spd_ladrc.v] \
    [file join $origin rtl spd speed_ctrl.v] ]
set_property include_dirs [list [file join $origin rtl spd]] [current_fileset]
set_property top speed_ctrl [current_fileset]
add_files -fileset constrs_1 [file join $origin constraints spd_timing.xdc]
update_compile_order -fileset sources_1

# ---- 综合 / 实现 ----
synth_design -directive PerformanceOptimized
opt_design
place_design
phys_opt_design
route_design

report_timing_summary -delay_type max -max_paths 10 -file [file join $build timing_summary.rpt]
report_utilization      -file [file join $build utilization.rpt]
report_clocks           -file [file join $build clocks.rpt]

set wns [get_property SLACK [get_timing_paths -delay_type max -max_paths 1]]
set whs [get_property SLACK [get_timing_paths -delay_type min -max_paths 1]]
set fh  [open [file join $build wns.txt] w]
puts $fh "WNS $wns"
puts $fh "WHS $whs"
close $fh
puts "SPD_TIMING WNS=$wns WHS=$whs"
exit 0
