# clear_sta keeps libraries, so the tests read theirs once
read_liberty insert_buffers.lib
# Load the small design these tests share, with the given clock period in ps
proc load_design {verilog spef period} {
    read_verilog $verilog
    link_design top
    if {$spef ne ""} { read_spef $spef }
    create_clock -name clk -period $period [get_ports clk]
    set_propagated_clock clk
    set_input_delay 0 -clock clk [all_inputs -no_clocks]
    set_output_delay 0 -clock clk [all_outputs]
}
