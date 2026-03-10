px4_add_module(
	MODULE drivers__magnetometer__qmc5883l
	MAIN qmc5883l
	COMPILE_FLAGS
	SRCS
		QMC5883L.cpp
		QMC5883L.hpp
		qmc5883l_main.cpp
		QST_QMC5883L_registers.hpp
	DEPENDS
		drivers_magnetometer
		px4_work_queue
	)
