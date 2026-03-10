#include "MPU6000.hpp"

#include <px4_platform_common/getopt.h>
#include <px4_platform_common/module.h>

void MPU6000::print_usage()
{
	PRINT_MODULE_USAGE_NAME("mpu6000", "driver");
	PRINT_MODULE_USAGE_SUBCATEGORY("imu");
	PRINT_MODULE_USAGE_COMMAND("start");
	PRINT_MODULE_USAGE_PARAMS_I2C_SPI_DRIVER(false, true);
	PRINT_MODULE_USAGE_PARAM_INT('R', 0, 0, 35, "Rotation", true);
	PRINT_MODULE_USAGE_DEFAULT_COMMANDS();
}

extern "C" int mpu6000_main(int argc, char *argv[])
{
	int ch;
	using ThisDriver = MPU6000;
	BusCLIArguments cli{false, true};
	cli.default_spi_frequency = SPI_SPEED;

	// getOpt函数解析了传入的argv数组中存储的配置指令和非配置指令，
	// 同时根据配置指令对BusCLIArguments实例中的成员进行了初始化配置。
	while ((ch = cli.getOpt(argc, argv, "R:")) != EOF) {
		switch (ch) {
		case 'R':
			cli.rotation = (enum Rotation)atoi(cli.optArg());
			break;
		}
	}

	// 此时.optArg找到的是argv中的非配置指令。这部分的程序我没仔细推敲，
	// 但是我推测是start/stop/status之类的指令。
	const char *verb = cli.optArg();

	if (!verb) {
		ThisDriver::print_usage();
		return -1;
	}

	printf("Mr Zhu,MODULE NAME is:\n");
	printf(MODULE_NAME);
	printf("\n");
	BusInstanceIterator iterator(MODULE_NAME, cli, DRV_IMU_DEVTYPE_MPU6000);

	// strcmp对比前后两个字符串，如果两个字符串相同，那么返回0。
	// 从这里来看，如果cli中获取的非配置指令是start，那么进入下面的分支。
	if (!strcmp(verb, "start")) {
		return ThisDriver::module_start(cli, iterator);
	}

	if (!strcmp(verb, "stop")) {
		return ThisDriver::module_stop(iterator);
	}

	if (!strcmp(verb, "status")) {
		return ThisDriver::module_status(iterator);
	}

	ThisDriver::print_usage();
	return -1;
}
