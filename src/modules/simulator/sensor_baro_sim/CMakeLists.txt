px4_add_module(
	MODULE modules__simulator__sensor_baro_sim
	MAIN sensor_baro_sim
	COMPILE_FLAGS
	SRCS
		SensorBaroSim.cpp
		SensorBaroSim.hpp
	DEPENDS
		geo
		px4_work_queue
	)
