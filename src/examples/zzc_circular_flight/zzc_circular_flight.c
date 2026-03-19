#include <px4_platform_common/px4_config.h>
#include <px4_platform_common/log.h>
#include <px4_platform_common/tasks.h>
#include <px4_platform_common/posix.h>
#include <unistd.h>
#include <stdio.h>
#include <math.h>

#include <uORB/uORB.h>
#include <uORB/topics/offboard_control_mode.h>
#include <uORB/topics/vehicle_local_position_setpoint.h>
#include <uORB/topics/vehicle_command.h>

__EXPORT int zzc_circular_flight_main(int argc, char *argv[]);

int zzc_circular_flight_main(int argc, char *argv[])
{
    PX4_INFO("Starting circular flight in OFFBOARD mode...");
    return 0;
}
