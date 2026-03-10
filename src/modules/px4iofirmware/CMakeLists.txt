option(PX4IO_PERF "Enable px4io perf counters" OFF)

add_library(px4iofirmware
	adc.cpp
	controls.cpp
	mixer.cpp
	px4io.cpp
	registers.c
	safety.cpp
	serial.cpp
)

set_property(GLOBAL APPEND PROPERTY PX4_MODULE_LIBRARIES px4iofirmware)
target_link_libraries(px4iofirmware
	PUBLIC
		arch_io_pins
		arch_watchdog_iwdg
		nuttx_apps
		nuttx_arch
		nuttx_c
		nuttx_mm
		rc
)

if(PX4IO_PERF)
	target_compile_definitions(px4iofirmware PRIVATE PX4IO_PERF)
	target_link_libraries(px4iofirmware PRIVATE perf)
endif()
