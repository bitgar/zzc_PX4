px4_add_module(
	MODULE drivers__imu__invensense__mpu6000
	MAIN mpu6000
	COMPILE_FLAGS
	SRCS
		MPU6000.cpp
		MPU6000.hpp
		mpu6000_main.cpp
		InvenSense_MPU6000_registers.hpp
	DEPENDS
		drivers_accelerometer
		drivers_gyroscope
		px4_work_queue
	)
