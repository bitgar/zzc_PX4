px4_add_module(
	MODULE modules__fake_imu
	MAIN fake_imu
	COMPILE_FLAGS
		${MAX_CUSTOM_OPT_LEVEL}
	SRCS
		FakeImu.cpp
		FakeImu.hpp
	DEPENDS
		drivers_accelerometer
		drivers_gyroscope
		px4_work_queue
)
