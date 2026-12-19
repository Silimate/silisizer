# insert_buffers must fix what it can with the fewest buffers, write the ones it kept, and leave
# timing a clean load of the same buffers reproduces.
source load.tcl

set workdir [file normalize [file join [pwd] work_insert_buffers]]
set tsv [file join $workdir data inserted_buffers.tsv]
set header "Module\tInstance\tCell\tNet\tResistor\tFraction"
set failures {}

proc check {passed what} {
    if {!$passed} { lappend ::failures $what }
}

proc read_lines {path} {
    set stream [open $path r]
    set lines [split [string trim [read $stream]] "\n"]
    close $stream
    return $lines
}

# Each pin a signal gets to and when it last rises there, in ps
proc arrivals {} {
    set times {}
    foreach pin [get_pins -hierarchical *] {
        set time [get_property $pin arrival_max_rise]
        if {$time ne "-INF"} { lappend times [list [get_full_name $pin] $time] }
    }
    return [concat {*}[lsort $times]]
}

proc same_arrivals {a b} {
    foreach {pin x} $a {other y} $b {
        if {$pin ne $other || abs($x - $y) > 0.001} { return 0 }
    }
    return 1
}

file delete -force $workdir

# Both long nets fail, and the one nearer the endpoint cannot be fixed alone. The clock net fails
# too and must be left alone.
load_design top.v top.spef 250
check [expr {[sta::worst_slack_cmd max] < -1e-10}] "the design should fail first"
sta::insert_buffers $workdir BUF
check [expr {[read_lines $tsv] eq [list $header \
    "top\ttbuf_0\tBUF\tz\t1\t0.5" \
    "top\ttbuf_1\tBUF\tz\t2\t0.5" \
    "top\ttbuf_2\tBUF\tq\t1\t0.5"]}] "buffers kept: [read_lines $tsv]"
check [expr {[get_full_name [get_nets -of_objects [get_pins tbuf_1/Y]]] eq "z"}] \
    "the port should keep its net"
check [expr {[sta::worst_slack_cmd max] >= 0}] "the design should meet setup"
set live [arrivals]
sta::clear_sta

load_design buffered.v buffered.spef 250
set reloaded [arrivals]
check [same_arrivals $live $reloaded] "arrivals $live, reloaded $reloaded"
sta::clear_sta

# Nothing fails, so nothing is inserted
load_design top.v top.spef 400
set before [arrivals]
sta::insert_buffers $workdir BUF
check [expr {[read_lines $tsv] eq [list $header]}] "a design that meets setup should get no buffers"
check [expr {[arrivals] eq $before}] "a design that meets setup should not change"

# Buffers on z would take its loads out from behind the module's pin
foreach constraint {"set_false_path -through" "set_case_analysis 0"} {
    sta::clear_sta
    load_design top.v top.spef 200
    eval $constraint c/o
    sta::insert_buffers $workdir BUF
    check [expr {[read_lines $tsv] eq [list $header \
        "top\ttbuf_0\tBUF\tq\t1\t0.5" \
        "top\ttbuf_1\tBUF\tq\t2\t0.5"]}] "buffers with $constraint: [read_lines $tsv]"
}

# A buffer on m and one on n speed x up by 0.3 and 0.1 ps, too little to keep them. The one on n
# stays if y fails without it, and both stay if x is near the worst slack.
foreach {y_delay z_delay count} {0 189 0  42.1 189 1  0 110.5 2} {
    sta::clear_sta
    load_design weak.v weak.spef 100
    set_output_delay 39.4 -clock clk [get_ports x]
    set_output_delay $y_delay -clock clk [get_ports y]
    set_output_delay $z_delay -clock clk [get_ports z]
    sta::insert_buffers $workdir BUF
    set what "output delays $y_delay $z_delay"
    check [expr {[llength [read_lines $tsv]] == $count + 1}] "$what: [read_lines $tsv]"
    check [expr {[get_property [get_ports y] slack_max] >= 0}] "$what: y should still meet setup"
}

# Without the resistor to u3, the wire of n misses a load, so n is left alone
set stream [open weak.spef r]
set spef [string map [list "3 n:1 u3:A 0.001\n" ""] [read $stream]]
close $stream
set floating [file join $workdir floating.spef]
set stream [open $floating w]
puts -nonewline $stream $spef
close $stream
sta::clear_sta
load_design weak.v $floating 100
set_output_delay 39.4 -clock clk [get_ports x]
set_output_delay 42.1 -clock clk [get_ports y]
set_output_delay 189 -clock clk [get_ports z]
sta::insert_buffers $workdir BUF
check [expr {[lsearch [read_lines $tsv] "*\tn\t*"] < 0}] "a wire that misses a load: [read_lines $tsv]"

# Every path fails, but with no wire there is nothing to split
sta::clear_sta
load_design top.v "" 10
set before [sta::worst_slack_cmd max]
sta::insert_buffers $workdir BUF
check [expr {[read_lines $tsv] eq [list $header]}] "nets with no wire should get no buffers"
check [expr {[sta::worst_slack_cmd max] == $before}] "a design with no wire should not change"

check [catch {sta::insert_buffers $workdir DFF}] "a cell that is no buffer should be refused"
file delete -force $workdir

if {[llength $failures]} {
    puts "INSERT_BUFFERS_TEST: FAIL"
    foreach failure $failures { puts "  $failure" }
    exit 1
}
puts "INSERT_BUFFERS_TEST: PASS"
