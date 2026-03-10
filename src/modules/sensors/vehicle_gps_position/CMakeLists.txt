px4_add_library(vehicle_gps_position
	VehicleGPSPosition.cpp
	VehicleGPSPosition.hpp
	gps_blending.cpp
	gps_blending.hpp
)
target_link_libraries(vehicle_gps_position
	PRIVATE
		geo
		px4_work_queue
)

px4_add_unit_gtest(SRC gps_blending_test.cpp LINKLIBS vehicle_gps_position)
