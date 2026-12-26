# Safety net for Vivado 2023.2 post_route_phys_opt_design AggressiveExplore:
# Occasionally leaves 1-2 nets unrouted (DRC RTSTAT-1) after closing timing.
# Re-route only any unrouted/partially-routed nets while preserving all routed timing.
set _unrouted [get_nets -quiet -hierarchical -filter {ROUTE_STATUS == UNROUTED || ROUTE_STATUS == PARTIALLY_ROUTED}]
if {[llength $_unrouted] > 0} {
    puts "DVB-T pre-bitstream hook: repairing [llength $_unrouted] unrouted/partial net(s) via route_design -preserve"
    route_design -preserve
}
