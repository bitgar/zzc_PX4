/**
 * @file px4_simple_app.c
 * Minimal application example for PX4 autopilot
 *
 * @author Example User <mail@example.com>
 */

#include <px4_platform_common/log.h>

__EXPORT int zzc_px4_simple_app_main(int argc, char *argv[]);

int zzc_px4_simple_app_main(int argc, char *argv[])
{
   PX4_INFO("I am Zhu Zicheng! I will become a great one someday!");
   return OK;
}
