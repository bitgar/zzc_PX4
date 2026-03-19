px4_add_module(
    MODULE examples__zzc_circular_flight
    MAIN zzc_circular_flight
    STACK_MAIN 2000
    SRCS
        zzc_circular_flight.cpp
    DEPENDS
    )
