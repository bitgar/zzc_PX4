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
#include <uORB/topics/vehicle_status.h>

extern "C" __EXPORT int zzc_circular_flight_main(int argc, char *argv[]);

static bool thread_should_exit = false;
static bool thread_running = false;
static int daemon_task;

int zzc_circular_flight_thread_main(int argc, char *argv[])
{
    thread_running = true;
    PX4_INFO("Starting zzc_circular_flight loop...");

    // Publishers
    orb_advert_t offboard_control_mode_pub = orb_advertise(ORB_ID(offboard_control_mode), nullptr);
    orb_advert_t trajectory_setpoint_pub = orb_advertise(ORB_ID(trajectory_setpoint), nullptr);
    orb_advert_t vehicle_command_pub = orb_advertise(ORB_ID(vehicle_command), nullptr);

    float radius = 5.0f;
    float omega = 0.5f; // rad/s (angular velocity)
    float altitude = 5.0f; // 5 meters high (NED Z is negative)
    float theta = 0.0f;
    
    int iteration = 0;

    // We must publish offboard setpoints before switching to OFFBOARD mode.
    while (!thread_should_exit) {
        // Publish offboard control mode
        offboard_control_mode_s ocm{};
        ocm.position = true;
        ocm.velocity = false;
        ocm.acceleration = false;
        ocm.attitude = false;
        ocm.body_rate = false;
        ocm.timestamp = hrt_absolute_time();
        orb_publish(ORB_ID(offboard_control_mode), offboard_control_mode_pub, &ocm);

        // Publish trajectory setpoint
        vehicle_local_position_setpoint_s sp{};
        sp.x = radius * cosf(theta);
        sp.y = radius * sinf(theta);
        sp.z = -altitude;
        sp.yaw = theta + M_PI_2_F; // Facing tangent to the circle
        sp.vx = NAN;
        sp.vy = NAN;
        sp.vz = NAN;
        sp.acceleration[0] = NAN;
        sp.acceleration[1] = NAN;
        sp.acceleration[2] = NAN;
        sp.jerk[0] = NAN;
        sp.jerk[1] = NAN;
        sp.jerk[2] = NAN;
        sp.timestamp = hrt_absolute_time();
        orb_publish(ORB_ID(trajectory_setpoint), trajectory_setpoint_pub, &sp);

        if (iteration == 20) { // After 1 second of streaming
            vehicle_command_s cmd_arm{};
            cmd_arm.command = vehicle_command_s::VEHICLE_CMD_COMPONENT_ARM_DISARM;
            cmd_arm.param1 = 1.0f; // Arm
            cmd_arm.target_system = 1;
            cmd_arm.target_component = 1;
            cmd_arm.source_system = 1;
            cmd_arm.source_component = 1;
            cmd_arm.confirmation = 0;
            cmd_arm.from_external = false;
            cmd_arm.timestamp = hrt_absolute_time();
            orb_publish(ORB_ID(vehicle_command), vehicle_command_pub, &cmd_arm);
            PX4_INFO("Armed.");
        }

        if (iteration == 40) { // After 2 seconds of streaming
            vehicle_command_s cmd_mode{};
            cmd_mode.command = vehicle_command_s::VEHICLE_CMD_DO_SET_MODE;
            cmd_mode.param1 = 1.0f; // MAV_MODE_FLAG_CUSTOM_MODE_ENABLED
            cmd_mode.param2 = 6.0f; // PX4_CUSTOM_MAIN_MODE_OFFBOARD
            cmd_mode.target_system = 1;
            cmd_mode.target_component = 1;
            cmd_mode.source_system = 1;
            cmd_mode.source_component = 1;
            cmd_mode.confirmation = 0;
            cmd_mode.from_external = false;
            cmd_mode.timestamp = hrt_absolute_time();
            orb_publish(ORB_ID(vehicle_command), vehicle_command_pub, &cmd_mode);
            PX4_INFO("Switched to OFFBOARD mode.");
        }

        // Only start moving the circle after switching mode
        if (iteration > 40) {
            theta += omega * 0.05f; // 50ms step => 20Hz
            if (theta > 2.0f * M_PI_F) {
                theta -= 2.0f * M_PI_F;
            }
        }
        
        iteration++;
        usleep(50000); // 20Hz
    }

    PX4_INFO("zzc_circular_flight exited.");
    thread_running = false;
    return 0;
}

int zzc_circular_flight_main(int argc, char *argv[])
{
    if (argc > 1 && strcmp(argv[1], "stop") == 0) {
        if (!thread_running) {
            PX4_WARN("zzc_circular_flight is not running.");
            return 0;
        }
        thread_should_exit = true;
        PX4_INFO("Stopping zzc_circular_flight...");
        return 0;
    }

    if (thread_running) {
        PX4_WARN("zzc_circular_flight is already running.");
        return 0;
    }

    thread_should_exit = false;
    PX4_INFO("Starting zzc_circular_flight daemon...");

    daemon_task = px4_task_spawn_cmd("zzc_circular_flight",
                                     SCHED_DEFAULT,
                                     SCHED_PRIORITY_DEFAULT,
                                     2000,
                                     zzc_circular_flight_thread_main,
                                     (char *const *)argv);

    return 0;
}
