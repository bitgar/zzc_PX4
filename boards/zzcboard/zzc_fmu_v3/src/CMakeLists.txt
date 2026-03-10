# 生成一个叫drivers_board的库，可以在项目中使用这个库
# 后面的can.c到manifest.c等文件是为了生成这个库所需要的文件
add_library(drivers_board
	can.c
	i2c.cpp
	init.c
	led.c
	spi.cpp
	timer_config.cpp
	usb.c
	manifest.c
)

# drivers_board库会链接到arch_spi到px4_layer等库，private表示
# 链接操作只会影响到drivers_board，而不会影响到后面的这些库
# 这意味着在drivers_board中可以使用后面那些库中的函数或者命令
target_link_libraries(drivers_board
	PRIVATE
		arch_spi
		drivers__led # drv_led_start
		nuttx_arch # sdio
		nuttx_drivers # sdio
		px4_layer
)

#在这个上下文中，“sdio”很可能代表 Secure Digital Input/Output，
# 即安全数字输入/输出。SDIO 是一种用于在微控制器和外部设备之间进行
# 高速数据传输的接口标准。在嵌入式系统中，SDIO 通常用于连接外部设备，
# 比如 SD 卡、Wi-Fi 模块、蓝牙模块等，以实现数据的读写和通信功能。
# 因此，在你的代码中，nuttx_arch 和 nuttx_drivers 库可能包含了与 SDIO 相关的
# 驱动程序或功能，用于处理与 SDIO 接口设备的通信和操作。
