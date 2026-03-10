px4_add_module(
	MODULE modules__dataman
	MAIN dataman
	COMPILE_FLAGS
		-Wno-cast-align # TODO: fix and enable
	SRCS
		dataman.cpp
	)
