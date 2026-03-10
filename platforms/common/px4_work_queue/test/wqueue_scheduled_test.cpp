#include "wqueue_scheduled_test.h"

#include <drivers/drv_hrt.h>
#include <px4_platform_common/log.h>
#include <px4_platform_common/time.h>

#include <unistd.h>
#include <stdio.h>
#include <inttypes.h>

using namespace px4;

AppState WQueueScheduledTest::appState;

void WQueueScheduledTest::Run()
{
	//PX4_INFO("iter: %d elapsed: %" PRId64 " us", _iter, hrt_elapsed_time(&_qtime));

	if (_iter > 1000) {
		appState.requestExit();
	}

	_iter++;
}

int WQueueScheduledTest::main()
{
	appState.setRunning(true);

	_iter = 0;

	// Put work in the work queue
	ScheduleOnInterval(4000);

	// Wait for work to finsh
	while (!appState.exitRequested()) {
		px4_usleep(10000);
	}

	PX4_INFO("WQueueScheduledTest finished");

	//print_status();

	px4_sleep(2);

	return 0;
}
