add_subdirectory(data_validator)

include_directories(${CMAKE_CURRENT_SOURCE_DIR})
add_subdirectory(vehicle_acceleration)
add_subdirectory(vehicle_angular_velocity)
add_subdirectory(vehicle_air_data)
add_subdirectory(vehicle_gps_position)
add_subdirectory(vehicle_imu)
add_subdirectory(vehicle_magnetometer)

px4_add_module(
	MODULE modules__sensors
	MAIN sensors
	SRCS
		sensors.cpp
		voted_sensors_update.cpp
		voted_sensors_update.h
	MODULE_CONFIG
		module.yaml
	DEPENDS
		airspeed
		conversion
		data_validator
		mathlib
		sensor_calibration
		vehicle_acceleration
		vehicle_angular_velocity
		vehicle_air_data
		vehicle_gps_position
		vehicle_imu
		vehicle_magnetometer
	)
