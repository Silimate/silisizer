# insert_buffers must fix what it can with the fewest buffers, write the ones it kept, and leave
# timing a clean load of the same buffers reproduces.
source load.tcl

set workdir [file normalize [file join [pwd] work_insert_buffers]]
set tsv [file join $workdir data inserted_buffers.tsv]
set header "Module\tInstance\tCell\tNet\tResistor\tPosition\tWire"
set failures {}

proc check {passed what} {
    if {!$passed} { lappend ::failures $what }
}

proc read_text {path} {
    set stream [open $path r]
    set text [read $stream]
    close $stream
    return $text
}

proc read_lines {path} {
    return [split [string trim [read_text $path]] "\n"]
}

# Write a file in the work directory and return its path
proc write_work {name text} {
    file mkdir $::workdir
    set path [file join $::workdir $name]
    set stream [open $path w]
    puts -nonewline $stream $text
    close $stream
    return $path
}

# The net and resistor of each buffer kept
proc kept {} {
    set kept {}
    foreach line [lrange [read_lines $::tsv] 1 end] {
        lassign [split $line "\t"] module instance cell net resistor
        lappend kept $net:$resistor
    }
    return $kept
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

proc slacks {pins} {
    return [lmap pin $pins { get_property [get_pins $pin] slack_max }]
}

# Insert buffers in weak.v's design, with these output delays on y and z
proc insert_weak {verilog spef y_delay z_delay} {
    sta::clear_sta
    load_design $verilog $spef 100
    set_output_delay 39.4 -clock clk [get_ports x]
    set_output_delay $y_delay -clock clk [get_ports y]
    set_output_delay $z_delay -clock clk [get_ports z]
    check [expr {[get_property [get_ports z] slack_max] < 0}] "z should fail before buffering"
    sta::insert_buffers $::workdir BUF
}

file delete -force $workdir

# A work directory that cannot be written stops the command before the design changes
load_design top.v top.spef 250
check [catch {sta::insert_buffers [file join [pwd] load.tcl] BUF}] "an unwritable work directory"
check [expr {[get_cells -quiet tbuf_*] eq ""}] "an unwritable work directory should change nothing"

# Both long nets fail, and the one nearer the endpoint cannot be fixed alone
check [expr {[sta::worst_slack_cmd max] < -1e-10}] "the design should fail first"
check [expr {[sta::insert_buffers $workdir BUF] == 3}] "it should return the number of buffers"
check [expr {[read_lines $tsv] eq [list $header \
    "top\ttbuf_0\tBUF\tz\t1\t0.5\tz" \
    "top\ttbuf_1\tBUF\tz\t2\t0.5\tz" \
    "top\ttbuf_2\tBUF\tq\t1\t0.5\tq"]}] "buffers kept: [read_lines $tsv]"
check [expr {[get_full_name [get_nets -of_objects [get_pins tbuf_1/Y]]] eq "z"}] \
    "the port should keep its net"
check [expr {[sta::worst_slack_cmd max] >= 0}] "the design should meet setup"
set live [arrivals]
# The written netlist loads back: c gets a port for each part its pins move to
write_verilog [file join $workdir buffered.v]
sta::clear_sta

load_design [file join $workdir buffered.v] buffered.spef 250
set reloaded [arrivals]
check [same_arrivals $live $reloaded] "arrivals $live, reloaded $reloaded"

# A net in c that has the new net's name already stays apart from it
set clash [string map {"BUF u2 (.A(o), .Y(p));"
    "BUF u2 (.A(o), .Y(p));\n  BUF u3 (.A(1'b0), .Y(tbuf_0_net));"} [read_text top.v]]
sta::clear_sta
load_design [write_work clash.v $clash] top.spef 250
sta::insert_buffers $workdir BUF
check [expr {[get_full_name [get_nets -of_objects [get_pins c/u2/A]]] ne \
             [get_full_name [get_nets -of_objects [get_pins c/u3/Y]]]}] "a name c has already"

# Buffers on z would take its loads out from behind the module's pin
foreach constraint {"set_false_path -through" "set_case_analysis 0" "set_logic_zero" \
                        "set_disable_timing"} {
    sta::clear_sta
    load_design top.v top.spef 200
    eval $constraint c/o
    sta::insert_buffers $workdir BUF
    check [expr {[kept] eq {q:1 q:2}}] "buffers with $constraint: [kept]"
    # clear_sta keeps a hierarchical pin's disabled wires in the SDC, so lift them here
    if {$constraint eq "set_disable_timing"} { unset_disable_timing c/o }
}

# As an inout port, z is a second driver of its net, which a buffer could cut off
sta::clear_sta
load_design [write_work top.v [string map {"output z" "inout z"} [read_text top.v]]] top.spef 250
sta::insert_buffers $workdir BUF
check [expr {[lsearch [kept] z:*] < 0}] "a net with two drivers: [kept]"

# m's buffer saves x 11.6 ps and always stays. n's buffer on resistor 2 saves it 0.55 ps, more than
# the search's 0.35 ps allowance but less than the trim's 0.71, which counts n's long wire to u3. It
# stays only if y fails without it.
foreach {y_delay z_delay buffers} {-60 189 {m:1}  -31.1 189 {m:1 n:2}} {
    insert_weak weak.v weak.spef $y_delay $z_delay
    set what "output delays $y_delay $z_delay"
    check [expr {[kept] eq $buffers}] "$what: [kept]"
    check [expr {[get_property [get_ports y] slack_max] >= 0}] "$what: y should still meet setup"
}

# A net a port drives gets buffers too, with or without a resistance driving the port
set port_spef [read_text weak.spef]
append port_spef "\n*D_NET a 30\n*CONN\n*P a I\n*I u0:A I\n*CAP\n1 a 1\n2 a:1 10\n3 a:2 10\n" \
    "4 u0:A 9\n*RES\n1 a a:1 4000\n2 a:1 a:2 4000\n3 a:2 u0:A 4000\n*END\n"
foreach drive {"" "set_drive 1000 [get_ports a]"} {
    sta::clear_sta
    load_design weak.v [write_work port.spef $port_spef] 240
    eval $drive
    check [expr {[sta::worst_slack_cmd max] < 0}] "a port's net should fail before buffering"
    sta::insert_buffers $workdir BUF
    check [expr {[lsearch [kept] a:*] >= 0}] "a port's net, $drive: [kept]"
    check [expr {[sta::worst_slack_cmd max] >= 0}] "a port's net should meet setup, $drive"
}

# The timing left must match timing the whole design again. The AND's b is too late to fix, so the
# trim takes a's buffers out, and n's leave w its assigned delay. The latch's own delay follows the
# load n's buffers take off it, and the data check makes u/A due just before v switches.
set gate_spef [read_text weak.spef]
set gate_spef [string range $gate_spef 0 [string first "*D_NET" $gate_spef]-1]
append gate_spef "*D_NET a 30\n*CONN\n*P a I\n*I u:A I\n*CAP\n1 a 15\n2 u:A 15\n*RES\n" \
    "1 a u:A 12000\n*END\n\n*D_NET n 31\n*CONN\n*I g:Y O\n*I v:A I\n*I w:A I\n*CAP\n1 g:Y 1\n" \
    "2 v:A 28\n3 w:A 2\n*RES\n1 g:Y w:A 100\n2 w:A v:A 12000\n*END\n"
foreach {gate b period constraint buffers} {
    AND b 100 "set_assigned_delay -net 40 -from g/Y -to w/A" {n:2 n:2 n:2 n:2}
    LATCH clk 300 "set_data_check -from v/Y -to u/A -setup 5" {n:2 n:2}
} {
    set gate_verilog "module top (input clk, input a, input b, output y, output z);\n"
    append gate_verilog "  wire m, n;\n  BUF u (.A(a), .Y(m));\n" \
        "  $gate g (.A(m), .B($b), .Y(n));\n  BUF v (.A(n), .Y(y));\n  BUF w (.A(n), .Y(z));\n" \
        "endmodule\n"
    sta::clear_sta
    load_design [write_work gate.v $gate_verilog] [write_work gate.spef $gate_spef] $period
    set_input_delay 900 -clock clk [get_ports b]
    eval $constraint
    sta::insert_buffers $workdir BUF
    check [expr {[kept] eq $buffers}] "buffers around the $gate: [kept]"
    set live [slacks {u/A g/Y w/A}]
    sta::delays_invalid
    foreach pin {u/A g/Y w/A} x $live y [slacks {u/A g/Y w/A}] {
        check [expr {abs($x - $y) < 0.001}] "$pin around the $gate: slack $x, not $y"
    }
}

# A clock net a cell drives fails with the path it launches, but buffers would move the clock
set clock_spef [read_text weak.spef]
set clock_spef [string range $clock_spef 0 [string first "*D_NET" $clock_spef]-1]
append clock_spef "*D_NET ck 21\n*CONN\n*I cb:Y O\n*I r1:CK I\n*I r2:CK I\n*CAP\n1 cb:Y 1\n" \
    "2 ck:1 10\n3 r1:CK 5\n4 r2:CK 5\n*RES\n1 cb:Y ck:1 4000\n2 ck:1 r1:CK 4000\n" \
    "3 ck:1 r2:CK 4000\n*END\n\n*D_NET q 16\n*CONN\n*I r1:Q O\n*I r2:D I\n*CAP\n1 r1:Q 1\n" \
    "2 q:1 10\n3 r2:D 5\n*RES\n1 r1:Q q:1 8000\n2 q:1 r2:D 8000\n*END\n"
set clock_verilog "module top (input clk, input a);\n  wire ck, q;\n  BUF cb (.A(clk), .Y(ck));\n"
append clock_verilog "  DFF r1 (.CK(ck), .D(a), .Q(q));\n  DFF r2 (.CK(ck), .D(q));\nendmodule\n"
sta::clear_sta
load_design [write_work clock.v $clock_verilog] [write_work clock.spef $clock_spef] 100
sta::insert_buffers $workdir BUF
check [expr {[lsearch [kept] ck:*] < 0}] "a clock net a cell drives: [kept]"

# Inside a module, the buffers go in the module; n's stays because x is near the worst slack
set inner [string map {"module top" "module inner"} [read_text weak.v]]
append inner "module top (input clk, input a, input b, output x, output y, output z);\n" \
    "  inner w (.clk(clk), .a(a), .b(b), .x(x), .y(y), .z(z));\nendmodule\n"
set inner_spef [string map {"*D_NET m" "*D_NET w/m" "*D_NET n" "*D_NET w/n" "n:1" "w/n:1" \
                                "u0:" "w/u0:" "u1:" "w/u1:" "u2:" "w/u2:" "u3:" "w/u3:"} \
                    [read_text weak.spef]]
insert_weak [write_work inner.v $inner] [write_work inner.spef $inner_spef] -60 126
check [expr {[read_lines $tsv] eq [list $header \
    "inner\ttbuf_0\tBUF\tw/m\t1\t0.5\tw/m" \
    "inner\ttbuf_1\tBUF\tw/n\t2\t0.5\tw/n"]}] "buffers in a module: [read_lines $tsv]"

# The wire from r1 goes through c to r2, so it has a net in w/b and one in top, and OpenSTA keeps
# its RC under the first by name. Either way its buffers go in top and time as in the design flat.
set flat_verilog "module top (input clk, input a);\n  wire n;\n  DFF r1 (.CK(clk), .D(a), .Q(n));\n"
append flat_verilog "  DFF r2 (.CK(clk), .D(n));\n  DFF r3 (.CK(clk), .D(n));\nendmodule\n"
set flat_spef [string map {"w/b/c/" "" "w/b/" ""} [read_text through.spef]]
sta::clear_sta
load_design [write_work flat.v $flat_verilog] [write_work flat.spef $flat_spef] 100
sta::insert_buffers $workdir BUF
set flat [slacks {r2/D r3/D}]
foreach {net wire} {x w/b/n  a_n a_n} {
    sta::clear_sta
    load_design [write_work through.v [string map "(x) ($net) {wire x} {wire $net}" \
                                           [read_text through.v]]] \
        [write_work through.spef [string map [list w/b/n $wire] [read_text through.spef]]] 100
    sta::insert_buffers $workdir BUF
    check [expr {[read_lines $tsv] eq [list $header \
        "top\ttbuf_0\tBUF\t$net\t2\t0.5\t$wire" \
        "top\ttbuf_1\tBUF\t$net\t3\t0.5\t$wire" \
        "top\ttbuf_2\tBUF\t$net\t4\t0.5\t$wire" \
        "top\ttbuf_3\tBUF\t$net\t2\t0.75\t$wire" \
        "top\ttbuf_4\tBUF\t$net\t4\t0.75\t$wire"]}] "a wire through a module: [read_lines $tsv]"
    set got [slacks {r2/D w/b/c/r3/D}]
    check [expr {$got eq $flat}] "a wire through a module, RC under $wire: $got, flat $flat"
}

# u2 and u4 share a module, which can't get n's buffer for u2 alone; m's still goes in
set shared [string map {"BUF u2 (.A(n), .Y(x))" "pair u2 (.i(n), .o(x))" \
                            "BUF u4 (.A(b), .Y(z))" "pair u4 (.i(b), .o(z))"} [read_text weak.v]]
append shared "module pair (input i, output o);\n  BUF u (.A(i), .Y(o));\nendmodule\n"
set shared_spef [string map {"u2:" "u2/u:"} [read_text weak.spef]]
insert_weak [write_work shared.v $shared] [write_work shared.spef $shared_spef] -60 126
check [expr {[kept] eq {m:1}}] "a module with two instances: [kept]"

# Each of these leaves n alone: only a tree that reaches every pin can be split and rebuilt
foreach {what map} {
    "a pin missing from the RC" {"*I u3:A I\n" "" "4 u3:A 0.5\n" "" "3 n:1 u3:A 60000\n" ""}
    "a loop" {"3 n:1 u3:A 60000\n" "3 n:1 u3:A 60000\n4 u2:A u3:A 100000\n"}
    "a node off the tree" {"4 u3:A 0.5\n" "4 u3:A 0.5\n5 n:2 0.3\n"}
} {
    insert_weak weak.v [write_work edited.spef [string map $map [read_text weak.spef]]] -60 126
    check [expr {[kept] eq {m:1}}] "$what: [kept]"
}

# Pin caps already in the RC would count twice
sta::clear_sta
load_design top.v "" 250
read_spef -pin_cap_included top.spef
sta::insert_buffers $workdir BUF
check [expr {[kept] eq {}}] "a SPEF that includes pin caps: [kept]"

# n's second buffer, on resistor 4, saves x, the worst path, 0.44 ps. d's buffer saves y 0.6 ps and
# goes, which d's long wire to w lets y afford, but x must not end slower for it.
sta::clear_sta
load_design side.v side.spef 100
set_output_delay 46.25 -clock clk [get_ports x]
set_output_delay 47.5 -clock clk [get_ports y]
sta::insert_buffers $workdir BUF
check [expr {[kept] eq {n:3 n:4}}] "a side branch's loss: [kept]"

# y's output delay is on its rise, the buffer's faster edge, but the search charges each buffer its
# slower edge. y is still late, so the trim holds it to the arrival walk 1 gave it, which the search
# then finds y's buffer 1 ps short of. Walk 1's buffers stay, without a fourth on resistor 5, which
# would also have brought y from -24 to -18 ps. x and y stay late, so round 2 adds two, round 3 one.
set rise_spef [read_text weak.spef]
set rise_spef [string range $rise_spef 0 [string first "*D_NET" $rise_spef]-1]
append rise_spef "*D_NET n 11\n*CONN\n*I u1:Y O\n*I u2:A I\n*I u3:A I\n*CAP\n1 u1:Y 1\n" \
    "2 n:1 2\n3 n:2 2\n4 u2:A 2\n5 n:3 2\n6 u3:A 2\n*RES\n1 u1:Y n:1 8000\n2 n:1 n:2 8000\n" \
    "3 n:2 u2:A 8000\n4 n:1 n:3 8000\n5 n:3 u3:A 8000\n*END\n"
sta::clear_sta
load_design weak.v [write_work rise.spef $rise_spef] 100
set_output_delay 40 -clock clk [get_ports x]
set_output_delay -rise 20 -clock clk [get_ports y]
sta::insert_buffers $workdir BUF
check [expr {[kept] eq {n:2 n:3 n:4 n:4 n:5 n:4}}] "a late rise: [kept]"

# A round cuts a segment once, so a long one takes three: 1 buffer, then 2, then 4. Each must time
# the wire the last one left, though its load is in c. The wire ends up as 8 parts of 15 ps (5000
# ohms into 3 fF) and 7 buffers of 10 ps, after r1's 20 ps.
set long_spef [read_text weak.spef]
set long_spef [string range $long_spef 0 [string first "*D_NET" $long_spef]-1]
append long_spef "*D_NET q 40\n*CONN\n*I r1:Q O\n*I c/u1:A I\n*CAP\n1 r1:Q 20\n2 c/u1:A 20\n" \
    "*RES\n1 r1:Q c/u1:A 40000\n*END\n"
sta::clear_sta
load_design top.v [write_work long.spef $long_spef] 100
sta::insert_buffers $workdir BUF
set rows [lmap line [lrange [read_lines $tsv] 1 end] {lrange [split $line "\t"] 3 5}]
check [expr {$rows eq [list {q 1 0.5} {q 1 0.25} {q 1 0.75} \
    {q 1 0.125} {q 1 0.625} {q 1 0.375} {q 1 0.875}]}] "a long wire: $rows"
set time [get_property [get_pins c/u1/A] arrival_max_rise]
check [expr {abs($time - 210) < 0.001}] "a long wire: $time ps to its load"

# Every path fails, but with no wire there is nothing to split
sta::clear_sta
load_design top.v "" 10
set before [sta::worst_slack_cmd max]
sta::insert_buffers $workdir BUF
check [expr {[read_lines $tsv] eq [list $header]}] "nets with no wire should get no buffers"
check [expr {[sta::worst_slack_cmd max] == $before}] "a design with no wire should not change"

check [catch {sta::insert_buffers $workdir DFF}] "a cell that is no buffer should be refused"
check [catch {sta::insert_buffers $workdir HALF}] "a buffer with no fall delay should be refused"
file delete -force $workdir

if {[llength $failures]} {
    puts "INSERT_BUFFERS_TEST: FAIL"
    foreach failure $failures { puts "  $failure" }
    exit 1
}
puts "INSERT_BUFFERS_TEST: PASS"
