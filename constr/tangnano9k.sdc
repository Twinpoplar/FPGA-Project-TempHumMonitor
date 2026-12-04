// ============================================================================
//  File   : tangnano9k.sdc
//  Board  : Sipeed Tang Nano 9K  (GW1NR-LV9QN88PC6/I5)
//  Project: Smart Environmental Monitor
//
//  The only clock of this design is the 27 MHz on-board oscillator, that is
//  a period of 37.037 ns.  Telling the tool about it lets the timing analyser
//  check that every path is fast enough.
// ============================================================================

create_clock -name clk -period 37.037 [get_ports {clk}]
