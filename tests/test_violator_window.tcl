# A violating path with eligible cells must still be upsized when more than
# 10000 worse, unfixable violators in its path group crowd it out of the paths
# the timer reports per group.
set workdir [file normalize [file join [pwd] violator_window_tmp]]
file delete -force $workdir
file mkdir $workdir

# 10001 FIXED_X1 paths miss the 1 ns period by 9 ns and have nothing to upsize;
# the BUF_sp0_X1 chain misses it by 4 ns and meets it once every buffer is sp1.
set crowd 10001
set netlist [file join $workdir violator_window.v]
set stream [open $netlist w]
puts $stream "module violator_window(input a, input b, output \[[expr {$crowd - 1}]:0\] fixed_y, output opt_y);"
for {set i 0} {$i < $crowd} {incr i} {
    puts $stream "  FIXED_X1 fixed_$i (.A(a), .Y(fixed_y\[$i\]));"
}
set prev b
for {set i 0} {$i < 10} {incr i} {
    set next [expr {$i == 9 ? "opt_y" : "n$i"}]
    puts $stream "  BUF_sp0_X1 opt_path_$i (.A($prev), .Y($next));"
    set prev $next
}
puts $stream "endmodule"
close $stream

# Run silisize with the given flags on a fresh design and return its resize count.
proc resize_count {flags} {
    global workdir netlist
    file delete -force [file join $workdir data]
    file mkdir [file join $workdir data]

    read_liberty wns_policy/wns_policy.lib
    read_verilog $netlist
    link_design violator_window

    create_clock -name test_clk -period 1.0
    set_input_delay 0.0 -clock test_clk [get_ports {a b}]
    set_output_delay 0.0 -clock test_clk [get_ports {fixed_y[*] opt_y}]

    if {[catch {sta::silisize {*}$flags $workdir} result] || $result != 0} {
        error "silisize $flags: $result"
    }
    set transforms [open [file join $workdir data resized_cells.tsv] r]
    set lines [split [string trim [read $transforms]] "\n"]
    close $transforms
    sta::clear_sta
    return [expr {[llength $lines] - 1}]
}

# -wns stops after three passes on the unfixable WNS, so it upsizes 1, 2, then
# 4 buffers; the pass that widens to every violator resizes nothing and must not
# count toward those three.
set failures {}
foreach {flags expected} {{} 10 {-wns} 7} {
    if {[catch {resize_count $flags} count]} {
        lappend failures $count
    } elseif {$count != $expected} {
        lappend failures "flags {$flags}: expected $expected resizes, got $count"
    }
}
file delete -force $workdir

if {[llength $failures]} {
    puts "VIOLATOR_WINDOW_TEST: FAIL ([join $failures {; }])"
    exit 1
}

puts "VIOLATOR_WINDOW_TEST: PASS"
