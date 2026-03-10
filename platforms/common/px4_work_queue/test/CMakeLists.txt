px4_add_module(
	MODULE lib__work_queue__test__wqueue_test
	MAIN wqueue_test
	SRCS
		wqueue_main.cpp
		wqueue_scheduled_test.cpp
		wqueue_start.cpp
		wqueue_test.cpp
	DEPENDS
		px4_work_queue
	)
