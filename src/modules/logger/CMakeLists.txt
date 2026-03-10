px4_add_module(
	MODULE modules__logger
	MAIN logger
	PRIORITY "SCHED_PRIORITY_MAX-30"
	COMPILE_FLAGS
		${MAX_CUSTOM_OPT_LEVEL}
		-Wno-cast-align # TODO: fix and enable
	SRCS
		logged_topics.cpp
		logger.cpp
		log_writer.cpp
		log_writer_file.cpp
		log_writer_mavlink.cpp
		util.cpp
		watchdog.cpp
	DEPENDS
		version
	)
