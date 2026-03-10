#include "wqueue_test.h"

#include <drivers/drv_hrt.h>
#include <px4_platform_common/log.h>
#include <px4_platform_common/time.h>

#include <unistd.h>
#include <stdio.h>
#include <inttypes.h>

using namespace px4;

AppState WQueueTest::appState;

void WQueueTest::Run()
{
	//PX4_INFO("iter: %d elapsed: %" PRId64 " us", _iter, hrt_elapsed_time(&_qtime));

	if (_iter > 10000) {
		appState.requestExit();

	} else {
		ScheduleNow();
	}

	_iter++;
}

int WQueueTest::main()
{
	appState.setRunning(true);

	_iter = 0;

	// Put work in the work queue
	ScheduleNow();

	// Wait for work to finsh
	while (!appState.exitRequested()) {
		px4_usleep(5000);
	}

	PX4_INFO("WQueueTest finished");

	//print_status();

	px4_sleep(2);

	return 0;
}
