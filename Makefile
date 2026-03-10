# Enforce the presence of the GIT repository
#
# We depend on our submodules, so we have to prevent attempts to
# compile without it being present.
# 这条语句在判断当前路径下是否存在.git类型的文件，ifeq在作判断，wildcard是一个函数
# 可以看成是个筛选器，筛选.git类型的文件。如果不存在.git类型的文件，那么会输出报错信息。
ifeq ($(wildcard .git),)
    $(error YOU HAVE TO USE GIT TO DOWNLOAD THIS REPOSITORY. ABORTING.)
endif

# Help
# --------------------------------------------------------------------
# Don't be afraid of this makefile, it is just passing
# arguments to cmake to allow us to keep the wiki pages etc.
# that describe how to build the px4 firmware
# the same even when using cmake instead of make.
#
# Example usage:
#
# make px4_fmu-v2_default 			(builds)
# make px4_fmu-v2_default upload 	(builds and uploads)
# make px4_fmu-v2_default test 		(builds and tests)
#
# This tells cmake to build the nuttx px4_fmu-v2 default config in the
# directory build/px4_fmu-v2_default and then call make
# in that directory with the target upload.

# 这个Makefile“只”往cmake中传递参数，这能够让这个项目保持与维基页面上指导人们如何构建
# PX4固件的过程一致。
# the same even when using cmake instead of make的意思是PX4项目用了cmake来构建项目，而不
# 是传统的，全部按采用make来构建项目。它的意思应该是，传统的make构建项目，是在Makefile中
# 阐明源文件的内在逻辑，各种依赖关系，而cmake则是在CMakelists.txt文件中处理了这些内容。
# 然后它给了一个示例用法。值的注意的是，如果用了make px4_fmu-v2_default upload语句，那么
# 这是告诉cmake，要在build/px4_fmu-v2_default中构建文件，在构建完成后，需要在这个路径中
# 调用make命令来做upload，也就是固件的刷写。

# explicity set default build target
all: px4_sitl_default
# all在Makefile中是一个特殊的目标。当没有其他的任何配置说明时，默认构建all这个目标。
# explicity是指显示地设置构建目标。
# 这里把all目标，即默认目标设置成了px4_sitl_default。

# define a space character to be able to explicitly find it in strings
space := $(subst ,, )
# 这里定义了一个叫space的变量，这个变量的值是空格

define make_list
     $(shell [ -f .github/workflows/compile_${1}.yml ] && cat .github/workflows/compile_${1}.yml | sed -E 's|[[:space:]]+(.*),|check_\1|g' | grep check_${2})
endef
# 这段代码定义了一个名为 make_list 的宏，用于读取一个指定的 YAML 文件，处理其中的文本内容，
# 然后查找包含指定字符串的行，并将结果返回
# define后面是定义了一个叫做make_list的宏，这个定义直到endef结束。
# $(shell ...)是一个Makefile中的命令，用于在shell中执行命令并返回结果
# []是Makefile中条件执行命令的语法，在shell中执行命令，并返回结果。
# cat命令用于读取变量${1}指定的文件内容
# sed用于对文本内容进行替换操作，把其中的一些文本模式替换成'check_'开头的字符串
# grep check_${2}执行了一个grep命令，用于在处理完后的文本中查找check_开头的字符串
# endef结束宏定义

# Parsing
# --------------------------------------------------------------------
# assume 1st argument passed is the main target, the
# rest are arguments to pass to the makefile generated
# by cmake in the subdirectory
FIRST_ARG := $(firstword $(MAKECMDGOALS))
ARGS := $(wordlist 2,$(words $(MAKECMDGOALS)),$(MAKECMDGOALS))
# 这里在阐述怎么解析命令行输入的命令。假设第一个参数是主要目标，剩余的全部参数传递给了
# 由cmake在次级目录中生成的Makefile。
# FIRST_ARG := $(firstword $(MAKECMDGOALS))获取了变量MAKECMDGOALS中的第一个单词。
# 变量MAKECMDGOALS包含了用户在命令行中传递给Makefile的所有目标，不包含make命令本身。
# ARGS是一个被定义的变量，它通过wordlist函数获取了变量MAKECMDGOALS中从第二个单词到
# 最后的所有单词，这些就是除了第一个目标以外的所有目标。


# Get -j or --jobs argument as suggested in:
# https://stackoverflow.com/a/33616144/8548472
MAKE_PID := $(shell echo $$PPID)
j := $(shell ps T | sed -n 's|.*$(MAKE_PID).*$(MAKE).* \(-j\|--jobs\) *\([0-9][0-9]*\).*|\2|p')
# 这两行代码在获取Makefile中的并行作业数量（jobs number）
# 获取Makefile的父进程id，$$PPID是用于在Makefile中获取父进程id的方式，这为下一行执行ps
# 筛选出与Makefile有关的所有进程。
# ps T列出了所有的，正在运行的进程。
# sed在筛选这些列出来的进程。它要筛选出与Makefile有关的所有进程，并提取出-j或者--jobs所
# 指定的并行作业数量，然后保存在变量j中。j:=是在定义这个待保存的变量。

# Default j for clang-tidy
j_clang_tidy := $(or $(j),4)
# 如果上面那两行代码没有获取到并行作业数量，那么就直接设置默认值为4，用于在clang_tidy这个
# 静态代码分析工具中使用。默认的并行作业数量是4。

NINJA_BIN := ninja
# 定义一个叫NINJA_BIN的变量，并把它的值置为ninja
# chatgpt说NINJA_BIN是构建的可执行文件

ifndef NO_NINJA_BUILD
	NINJA_BUILD := $(shell $(NINJA_BIN) --version 2>/dev/null)

	ifndef NINJA_BUILD
		NINJA_BIN := ninja-build
		NINJA_BUILD := $(shell $(NINJA_BIN) --version 2>/dev/null)
	endif
endif
# 这是条件语句。如果不存在NO_NINJA_BUILD，那么定义一个叫作NINJA_BUILD的变量。
# 通过$(NINJA_BIN) --version命令来获取版本信息，并赋值给NINJA_BUILD这个变量。
# 2>/dev/null的意思是把标准错误输出（不知道是什么意思）重定向到/dev/null中，这样
# 如果ninja不存在或者命令执行失败，那么标准错误输出将会被丢弃。
#再判断NINJA_BUILD是否存在，也就是看条件语句中的第一句代码是否执行成功。
# 如果不存在，那么就把ninja-build赋值给NINJA_BIN这个变量。ninja-build是另一个可能的
# 可执行文件。再次尝试通过$(NINJA_BIN) --version获取版本信息。


ifdef NINJA_BUILD
	PX4_CMAKE_GENERATOR := Ninja
	PX4_MAKE := $(NINJA_BIN)

	ifdef VERBOSE
		PX4_MAKE_ARGS := -v
	else
		PX4_MAKE_ARGS :=
	endif

	# Only override ninja default if -j is set.
	ifneq ($(j),)
		PX4_MAKE_ARGS := $(PX4_MAKE_ARGS) -j$(j)
	endif
else
	ifdef SYSTEMROOT
		# Windows
		PX4_CMAKE_GENERATOR := "MSYS\ Makefiles"
	else
		PX4_CMAKE_GENERATOR := "Unix\ Makefiles"
	endif

	# For non-ninja builds we default to -j4
	j := $(or $(j),4)
	PX4_MAKE = $(MAKE)
	PX4_MAKE_ARGS = -j$(j) --no-print-directory
endif
#1.  如果NINJA_BUILD存在，那么将变量PX4_CMAKE_GENERATOR的值设置为Ninja，即指定
# Ninja作为构建生成器。
# 2. 将变量PX4_MAKE设置为$(NINJA_BIN)，即将Ninja的可执行文件的路径。
# 3. 检查是否定义了VERBOSE，如果定义了，那么将PX4_MAKE_ARGS的值设置为-v，也就是
# 启用详细输出。（这里的意思可能是能够打印详细的信息）
# 4. 检查是否已定义并行作业数量j。如果定义了，那么添加到变量PX4_MAKE_ARGS中，以便传给构建命令
# 5. 如果定义了变量SYSTEMROOT，那么说明操作系统是windows的，将变量PX4_CMAKE_GENERATOR
# 设置成MSYS\ Makefiles。这是MSYS环境下的生成器。如果没有定义变量SYSTEMROOT，那么就把变量
# PX4_CMAKE_GENERATOR设置成Unix\ Makefiles，这是Unix环境下的生成器。
# 当非ninja构建的时候，默认并行作业数量为4。
# 把PX4_MAKE设置成$(MAKE)（chatgpt说是设置成了make命令）。往PX4_MAKE_ARGS里添加
# 并行作业数量j，也就是4。 --no-print-directory表示不打印子目录的输出（这个不打印输出我
# 其实不是很理解）。
# 奇怪，难道上面写了一大堆，最后直接不采用ninja了？不对，它在设置j的值的时候用了or。另外，
# 它这个写法，我不能确定PX4_MAKE里到底是添加了$(MAKE)，还是设置成了$(MAKE)。

SRC_DIR := $(shell dirname "$(realpath $(lastword $(MAKEFILE_LIST)))")
# $(MAKEFILE_LIST)是按照Makefile的读取顺序排列的一个表
# lastword表示获取表里的最后一个Makefile，也就是当前的Makefile。表里的其他Makefile都是被
# 当前的Makefile包含的文件。
# realpath表示获取当前Makefile的绝对路径。
# dirname是用来获取路径所在目录的一个命令。
# shell是用来执行shell命令，并返回结果的一个命令
# 这句话是在获取当前Makefile的路径，并赋值给了变量SRC_DIR

# check if replay env variable is set & set build dir accordingly
ifdef replay
	BUILD_DIR_SUFFIX := _replay
else
	BUILD_DIR_SUFFIX :=
endif
# 如果定义了replay这个环境变量，那么定义BUILD_DIR_SUFFIX并将其赋值为_replay。
# 这意味着构建目录的后缀是_replay。
# 如果没有定义replay这个环境变量，那么定义BUILD_DIR_SUFFIX，而它的值是一个空字符。
# 这意味着构建目录没有_replay的后缀。


# additional config parameters passed to cmake
# 这里将额外的配置参数传递给了cmake
ifdef EXTERNAL_MODULES_LOCATION
	CMAKE_ARGS += -DEXTERNAL_MODULES_LOCATION:STRING=$(EXTERNAL_MODULES_LOCATION)
endif
# 条件语句，检查是否定义了EXTERNAL_MODULES_LOCATION变量。如果定义了这个变量，
# 那么把后面那一长串添加到CMAKE_ARGS这个变量里。后面那一长串指明了外部模块所在的位置。

ifdef PX4_CMAKE_BUILD_TYPE
	CMAKE_ARGS += -DCMAKE_BUILD_TYPE=${PX4_CMAKE_BUILD_TYPE}
	# 如果定义了PX4_CMAKE_BUILD_TYPE这个变量，就把后面的一长串添加到CMAKE_ARGS这个
	# 变量里。它指明了cmake的构建类型。
else
	# 如果没有定义PX4_CMAKE_BUILD_TYPE这个变量，那么就检查下面那些变量有没有被定义。
	# 如果下面那些变量被定义了的话，那么就把那些变量添加到CMAKE_ARGS里，以便指明
	# cmake的构建类型。

	# "Sanitizer" 是一种用于检测和诊断软件中潜在错误的工具。它们通常用于 C 和 C++ 等编程
	# 语言，以帮助开发人员发现内存错误、线程错误、未定义的行为等问题。

	# Address Sanitizer
	ifdef PX4_ASAN
		CMAKE_ARGS += -DCMAKE_BUILD_TYPE=AddressSanitizer
	endif

	# Memory Sanitizer
	ifdef PX4_MSAN
		CMAKE_ARGS += -DCMAKE_BUILD_TYPE=MemorySanitizer
	endif

	# Thread Sanitizer
	ifdef PX4_TSAN
		CMAKE_ARGS += -DCMAKE_BUILD_TYPE=ThreadSanitizer
	endif

	# Undefined Behavior Sanitizer
	ifdef PX4_UBSAN
		CMAKE_ARGS += -DCMAKE_BUILD_TYPE=UndefinedBehaviorSanitizer
	endif

	# Fuzz Testing
	ifdef PX4_FUZZ
		CMAKE_ARGS += -DCMAKE_BUILD_TYPE=FuzzTesting
	endif

endif

# Pick up specific Python path if set
ifdef PYTHON_EXECUTABLE
	CMAKE_ARGS += -DPYTHON_EXECUTABLE=${PYTHON_EXECUTABLE}
endif
# 如果存在可执行的python程序，那么就添加到CMAKE_ARGS中。这告诉cmake
# 采用指定的python可执行文件来进行构建。

# Check if the microRTPS agent is to be built
ifdef BUILD_MICRORTPS_AGENT
  CMAKE_ARGS += -DBUILD_MICRORTPS_AGENT=ON
endif
# 这里在告诉CMake，是否 构建 microRTPS 代理。
# microRTPS（Micro Real-Time Publish-Subscribe）是一种用于资源受限设备的轻量级
# 实时通信协议。它是在ROS 2（Robot Operating System 2）中开发的，旨在满足嵌入式系统的
# 需求，如无人机、机器人和其他嵌入式系统。

#microRTPS代理是指一种软件组件，用于在ROS 2（Robot Operating System 2）和微控制器（如
# 微型控制器或嵌入式系统）之间建立通信连接。该代理充当ROS 2系统与嵌入式设备之间的中间层，
# 使得ROS 2节点可以与嵌入式设备进行通信，而无需直接连接到ROS 2中。

# microRTPS代理与uORB很像。我怀疑microRTPS代理是用来和gazebo做通信用的，也就是在ROS2
# 开发环境里做通信和数据交换用的。uORB是PX4飞控里做数据交换用的。

# Functions
# --------------------------------------------------------------------
# describe how to build a cmake config
define cmake-build
	$(eval CMAKE_ARGS += -DCONFIG=$(1))
	@$(eval BUILD_DIR = "$(SRC_DIR)/build/$(1)")
	@# check if the desired cmake configuration matches the cache then CMAKE_CACHE_CHECK stays empty
	@$(call cmake-cache-check)
	@# make sure to start from scratch when switching from GNU Make to Ninja
	@if [ $(PX4_CMAKE_GENERATOR) = "Ninja" ] && [ -e $(BUILD_DIR)/Makefile ]; then rm -rf $(BUILD_DIR); fi
	@# make sure to start from scratch if ninja build file is missing
	@if [ $(PX4_CMAKE_GENERATOR) = "Ninja" ] && [ ! -f $(BUILD_DIR)/build.ninja ]; then rm -rf $(BUILD_DIR); fi
	@# only excplicitly configure the first build, if cache file already exists the makefile will rerun cmake automatically if necessary
	@if [ ! -e $(BUILD_DIR)/CMakeCache.txt ] || [ $(CMAKE_CACHE_CHECK) ]; then \
		mkdir -p $(BUILD_DIR) \
		&& cd $(BUILD_DIR) \
		&& cmake "$(SRC_DIR)" -G"$(PX4_CMAKE_GENERATOR)" $(CMAKE_ARGS) \
		|| (rm -rf $(BUILD_DIR)); \
	fi
	@# run the build for the specified target
	@cmake --build $(BUILD_DIR) -- $(PX4_MAKE_ARGS) $(ARGS)
endef
# 1. 定义了一个叫作cmake-build的函数。
# 2. 在CMake中，-D的意思是定义一个cmake变量。这里的意思是定一个了一个叫CONFIG的变量，并添加
# 给了CMAKE_ARGS。$(1)表示将传入函数的第一个参数赋值给了CONFIG。
# 3. 根据cmake-build传入的第一个参数确定BUILD_DIR的值，指定了构建目录的路径。
# 4. 再然后调用了名为cmake-cache-check的函数，对cmake的缓存进行检查。这个函数应该是在其他地方定义的。
# 5. @# ......这句话是一个注释，不会参与构建/编译的过程。
# 6. 检查生成器是否是Ninja，并且是否存在Makefile。如果不是，那么删除构建目录，以便从头开始构建。
# 7. 检查生成器是否是Ninja，并且是否存在build.ninja。如果不是，那么删除构建目录，以便从头开始构建。
# 8. 如果构建目录里不存在CMakeCache.txt，或者CMAKE_CACHE_CHECK为真，那么执行后面的语句。
# 9. 创建构建目录，进入构建目录，执行cmake配置。如果配置失败，删除构建目录。
# 10. 运行构建。其中，使用了之前设置的构建目录，构建参数和一些其他参数。



# check if the options we want to build with in CMAKE_ARGS match the ones which are already configured in the cache inside BUILD_DIR
define cmake-cache-check
	@# change to build folder which fails if it doesn't exist and CACHED_CMAKE_OPTIONS stays empty
	@# fetch all previously configured and cached options from the build folder and transform them into the OPTION=VALUE format without type (e.g. :BOOL)
	@$(eval CACHED_CMAKE_OPTIONS = $(shell cd $(BUILD_DIR) 2>/dev/null && cmake -L 2>/dev/null | sed -n 's|\([^[:blank:]]*\):[^[:blank:]]*\(=[^[:blank:]]*\)|\1\2|gp' ))
	@# transform the options in CMAKE_ARGS into the OPTION=VALUE format without -D
	@$(eval DESIRED_CMAKE_OPTIONS = $(shell echo $(CMAKE_ARGS) | sed -n 's|-D\([^[:blank:]]*=[^[:blank:]]*\)|\1|gp' ))
	@# find each currently desired option in the already cached ones making sure the complete configured string value is the same
	@$(eval VERIFIED_CMAKE_OPTIONS = $(foreach option,$(DESIRED_CMAKE_OPTIONS),$(strip $(findstring $(option)$(space),$(CACHED_CMAKE_OPTIONS)))))
	@# if the complete list of desired options is found in the list of verified options we don't need to reconfigure and CMAKE_CACHE_CHECK stays empty
	@$(eval CMAKE_CACHE_CHECK = $(if $(findstring $(DESIRED_CMAKE_OPTIONS),$(VERIFIED_CMAKE_OPTIONS)),,y))
endef
# 定义了一个叫cmake-cache-check的函数。这个函数被cmake-build函数调用了。
# 这个函数用于检查CMAKE_ARGS中的选项，是否和构建目录里的cache中保存的配置相匹配。
# 1. 进入构建目录。执行cmake -L命令，列出已配置的选项。把结果保存在CACHED_CMAKE_OPTIONS中。
# 2. 把CMAKE_ARGS中的选项转换成OPTION=VALUE格式，并且不带-D。
# 3. 检查期望配置和现有的配置是否是一致的，将检查结果保存在VERIFIED_CMAKE_OPTIONS 中。
# 4.  如果期望配置和现有的配置是一致的，那么CMAKE_CACHE_CHECK 设置成空值。

COLOR_BLUE = \033[0;94m
NO_COLOR   = \033[m
# 这两行代码定义了两个ANSI转义码。从字面上猜测，COLOR_BLUE是设置文本的颜色是蓝色。
# NO_COLOR是设置文本颜色为默认颜色，即取消文本配置颜色。

define colorecho
+@echo -e '${COLOR_BLUE}${1} ${NO_COLOR}'
endef
# define colorecho 开始定义一个叫作colorecho的宏
# +表示在宏展开的时候保留换行符（宏展开又是什么意思？）
# @echo -e是一个用于输出文本的命令，-e表示启用转义字符的解析
# '${COLOR_BLUE}和${NO_COLOR}表示预定义的颜色代码
# ${1}表示宏的第一个参数，也就是要输出的文本内容
# endef表示宏定义结束
# 总而言之，当在Makfile中调用colorecho这个宏的时候，
# 会输出带有蓝色文本的信息。（绝了，chatgpt是怎么知道文本颜色是蓝色的？哦，它是看到了
# COLOR_BLUE这个单词猜的）

# Get a list of all config targets boards/*/*.px4board
# 获取所有的配置目标的列表。这些配置目标在boards文件夹下，并且可能在boards文件夹下还有
# 子文件夹，这些子文件夹中的.px4board就是所要找的配置目标。
ALL_CONFIG_TARGETS := $(shell find boards -maxdepth 3 -mindepth 3 -name '*.px4board' -print | sed -e 's|boards\/||' | sed -e 's|\.px4board||' | sed -e 's|\/|_|g' | sort)
# 执行shell命令find，来寻找叫作*.px4board的文件。
# -maxdepth 3 指的是搜索的最大深度为3，-mindepth 3指的是搜索的最小深度为3。合起来，意思就是
# 在第3级子文件夹下搜索文件。boards算一级，/*算一级，.px4board所在文件夹算一级，一共3级。
# print指的是打印搜索到的文件的路径。
# 把路径中的boards\前缀去除。把.px4board后缀去除。把/换成_。sort对得到的结果进行排序，得到列表。

# ADD CONFIGS HERE
# 在这里添加配置
# --------------------------------------------------------------------
#  Do not put any spaces between function arguments.
# 不要在函数的参数之间添加空格

# All targets.
# 这里定义了一系列的目标，和构建这些目标的规则
$(ALL_CONFIG_TARGETS):
	@$(call cmake-build,$@$(BUILD_DIR_SUFFIX))

# Filter for only default targets to allow omiting the "_default" postfix
CONFIG_TARGETS_DEFAULT := $(patsubst %_default,%,$(filter %_default,$(ALL_CONFIG_TARGETS)))
$(CONFIG_TARGETS_DEFAULT):
	@$(call cmake-build,$@_default$(BUILD_DIR_SUFFIX))

all_config_targets: $(ALL_CONFIG_TARGETS)
all_default_targets: $(CONFIG_TARGETS_DEFAULT)

updateconfig:
	@./Tools/kconfig/updateconfig.py

# board reorganization deprecation warnings (2018-11-22)
define deprecation_warning
	$(warning $(1) has been deprecated and will be removed, please use $(2)!)
endef

# All targets with just dependencies but no recipe must either be marked as phony (or have the special @: as recipe).
.PHONY: all px4_sitl_default all_config_targets all_default_targets

# Other targets
# --------------------------------------------------------------------

.PHONY: qgc_firmware px4fmu_firmware misc_qgc_extra_firmware check_rtps

# QGroundControl flashable NuttX firmware
qgc_firmware: px4fmu_firmware misc_qgc_extra_firmware
# 定义了一个叫qgc_firmware的目标。这个目标依赖于px4fmu_firmware和misc_qgc_extra_firmware
# 这两个目标。qgc_firmware这个目标可以生成能让qgc刷写的nuttx固件

# px4fmu NuttX firmware
px4fmu_firmware: \
	check_px4_io-v2_default \
	check_px4_fmu-v2_default \
	check_px4_fmu-v3_default \
	check_px4_fmu-v4_default \
	check_px4_fmu-v4pro_default \
	check_px4_fmu-v5_default \
	check_px4_fmu-v5x_default \
	sizes
# 定义了名为px4fmu_firmware的目标。它依赖于后面一长串的依赖项。\是续行符。

misc_qgc_extra_firmware: \
	check_nxp_fmuk66-v3_default \
	check_nxp_fmurt1062-v1_default \
	check_mro_x21_default \
	check_bitcraze_crazyflie_default \
	check_bitcraze_crazyflie21_default \
	check_airmind_mindpx-v2_default \
	sizes

# builds with RTPS
check_rtps: \
	check_px4_fmu-v3_rtps \
	check_px4_fmu-v4_rtps \
	check_px4_fmu-v4pro_rtps \
	check_px4_sitl_rtps \
	sizes

.PHONY: sizes check quick_check check_rtps uorb_graphs

sizes:
	@-find build -name *.elf -type f | xargs size 2> /dev/null || :

# All default targets that don't require a special build environment
check: check_px4_sitl_default px4fmu_firmware misc_qgc_extra_firmware tests check_format

# quick_check builds a single nuttx and SITL target, runs testing, and checks the style
quick_check: check_px4_sitl_test check_px4_fmu-v5_default tests check_format

check_%:
	@echo
	$(call colorecho,'Building' $(subst check_,,$@))
	@$(MAKE) --no-print-directory $(subst check_,,$@)
	@echo

all_variants_%:
	@echo 'Building all $(subst all_variants_,,$@) variants:'  $(filter $(subst all_variants_,,$@)_%, $(ALL_CONFIG_TARGETS))
	@echo
	$(foreach a,$(filter $(subst all_variants_,,$@)_%, $(ALL_CONFIG_TARGETS)), $(call cmake-build,$(a)$(BUILD_DIR_SUFFIX)))

uorb_graphs:
	@./Tools/uorb_graph/create.py --src-path src --exclude-path src/examples --exclude-path src/lib/parameters --merge-depends --file Tools/uorb_graph/graph_full
	@./Tools/uorb_graph/create.py --src-path src --exclude-path src/examples --exclude-path src/lib/parameters --exclude-path src/modules/mavlink --merge-depends --file Tools/uorb_graph/graph_full_no_mavlink
	@$(MAKE) --no-print-directory px4_fmu-v2_default uorb_graph
	@$(MAKE) --no-print-directory px4_fmu-v4_default uorb_graph
	@$(MAKE) --no-print-directory px4_fmu-v5_default uorb_graph
	@$(MAKE) --no-print-directory px4_sitl_default uorb_graph

px4io_update: px4_io-v2_default cubepilot_io-v2_default
	# px4_io-v2_default
	cp build/px4_io-v2_default/px4_io-v2_default.bin boards/holybro/durandal-v1/extras/px4_io-v2_default.bin
	cp build/px4_io-v2_default/px4_io-v2_default.bin boards/holybro/pix32v5/extras/px4_io-v2_default.bin
	cp build/px4_io-v2_default/px4_io-v2_default.bin boards/mro/x21-777/extras/px4_io-v2_default.bin
	cp build/px4_io-v2_default/px4_io-v2_default.bin boards/px4/fmu-v2/extras/px4_io-v2_default.bin
	cp build/px4_io-v2_default/px4_io-v2_default.bin boards/px4/fmu-v3/extras/px4_io-v2_default.bin
	cp build/px4_io-v2_default/px4_io-v2_default.bin boards/px4/fmu-v4pro/extras/px4_io-v2_default.bin
	cp build/px4_io-v2_default/px4_io-v2_default.bin boards/px4/fmu-v5/extras/px4_io-v2_default.bin
	cp build/px4_io-v2_default/px4_io-v2_default.bin boards/px4/fmu-v5x/extras/px4_io-v2_default.bin
	cp build/px4_io-v2_default/px4_io-v2_default.bin boards/px4/fmu-v6x/extras/px4_io-v2_default.bin
	cp build/px4_io-v2_default/px4_io-v2_default.bin boards/px4/fmu-v6c/extras/px4_io-v2_default.bin
	# cubepilot_io-v2_default
	cp build/cubepilot_io-v2_default/cubepilot_io-v2_default.bin boards/cubepilot/cubeorange/extras/cubepilot_io-v2_default.bin
	cp build/cubepilot_io-v2_default/cubepilot_io-v2_default.bin boards/cubepilot/cubeyellow/extras/cubepilot_io-v2_default.bin
	git status

bootloaders_update: cuav_nora_bootloader cuav_x7pro_bootloader cubepilot_cubeorange_bootloader holybro_durandal-v1_bootloader holybro_kakuteh7_bootloader matek_h743-slim_bootloader modalai_fc-v2_bootloader mro_ctrl-zero-classic_bootloader mro_ctrl-zero-h7_bootloader mro_ctrl-zero-h7-oem_bootloader mro_pixracerpro_bootloader px4_fmu-v6c_bootloader px4_fmu-v6u_bootloader px4_fmu-v6x_bootloader
	git status

.PHONY: coverity_scan

coverity_scan: px4_sitl_default

# Documentation
# --------------------------------------------------------------------
.PHONY: parameters_metadata airframe_metadata module_documentation extract_events px4_metadata doxygen

parameters_metadata:
	@$(MAKE) --no-print-directory px4_sitl_default metadata_parameters ver_gen

airframe_metadata:
	@$(MAKE) --no-print-directory px4_sitl_default metadata_airframes ver_gen

module_documentation:
	@$(MAKE) --no-print-directory px4_sitl_default metadata_module_documentation

extract_events:
	@$(MAKE) --no-print-directory px4_sitl_default metadata_extract_events ver_gen

px4_metadata: parameters_metadata airframe_metadata module_documentation extract_events

doxygen:
	@mkdir -p "$(SRC_DIR)"/build/doxygen
	@cd "$(SRC_DIR)"/build/doxygen && cmake "$(SRC_DIR)" $(CMAKE_ARGS) -G"$(PX4_CMAKE_GENERATOR)" -DCONFIG=px4_sitl_default -DBUILD_DOXYGEN=ON
	@$(PX4_MAKE) -C "$(SRC_DIR)"/build/doxygen
	@touch "$(SRC_DIR)"/build/doxygen/Documentation/.nojekyll

# Astyle
# --------------------------------------------------------------------
.PHONY: check_format format

check_format:
	$(call colorecho,'Checking formatting with astyle')
	@"$(SRC_DIR)"/Tools/astyle/check_code_style_all.sh
	@cd "$(SRC_DIR)" && git diff --check

format:
	$(call colorecho,'Formatting with astyle')
	@"$(SRC_DIR)"/Tools/astyle/check_code_style_all.sh --fix

# Testing
# --------------------------------------------------------------------
.PHONY: tests tests_coverage tests_mission tests_mission_coverage tests_offboard tests_avoidance
.PHONY: rostest python_coverage

tests:
	$(eval CMAKE_ARGS += -DTESTFILTER=$(TESTFILTER))
	$(eval ARGS += test_results)
	$(eval ASAN_OPTIONS += color=always:check_initialization_order=1:detect_stack_use_after_return=1)
	$(eval UBSAN_OPTIONS += color=always)
	$(call cmake-build,px4_sitl_test)

tests_coverage:
	@$(MAKE) clean
	@$(MAKE) --no-print-directory tests PX4_CMAKE_BUILD_TYPE=Coverage
	@mkdir -p coverage
	@lcov --directory build/px4_sitl_test --base-directory build/px4_sitl_test --gcov-tool gcov --capture -o coverage/lcov.info


rostest: px4_sitl_default
	@$(MAKE) --no-print-directory px4_sitl_default sitl_gazebo

tests_integration: px4_sitl_default
	@$(MAKE) --no-print-directory px4_sitl_default sitl_gazebo
	@$(MAKE) --no-print-directory px4_sitl_default mavsdk_tests
	@"$(SRC_DIR)"/test/mavsdk_tests/mavsdk_test_runner.py --speed-factor 20 test/mavsdk_tests/configs/sitl.json

tests_integration_coverage:
	@$(MAKE) clean
	@$(MAKE) --no-print-directory px4_sitl_default PX4_CMAKE_BUILD_TYPE=Coverage
	@$(MAKE) --no-print-directory px4_sitl_default sitl_gazebo
	@$(MAKE) --no-print-directory px4_sitl_default mavsdk_tests
	@"$(SRC_DIR)"/test/mavsdk_tests/mavsdk_test_runner.py --speed-factor 20 test/mavsdk_tests/configs/sitl.json
	@mkdir -p coverage
	@lcov --directory build/px4_sitl_default --base-directory build/px4_sitl_default --gcov-tool gcov --capture -o coverage/lcov.info

tests_mission: rostest
	@"$(SRC_DIR)"/test/rostest_px4_run.sh mavros_posix_tests_missions.test

rostest_run: px4_sitl_default
	@$(MAKE) --no-print-directory px4_sitl_default sitl_gazebo
	@"$(SRC_DIR)"/test/rostest_px4_run.sh $(TEST_FILE) mission:=$(TEST_MISSION) vehicle:=$(TEST_VEHICLE)

tests_mission_coverage:
	@$(MAKE) clean
	@$(MAKE) --no-print-directory px4_sitl_default PX4_CMAKE_BUILD_TYPE=Coverage
	@$(MAKE) --no-print-directory px4_sitl_default sitl_gazebo PX4_CMAKE_BUILD_TYPE=Coverage
	@"$(SRC_DIR)"/test/rostest_px4_run.sh mavros_posix_test_mission.test mission:=VTOL_mission_1 vehicle:=standard_vtol
	@$(MAKE) --no-print-directory px4_sitl_default generate_coverage

tests_offboard: rostest
	@"$(SRC_DIR)"/test/rostest_px4_run.sh mavros_posix_tests_offboard_attctl.test
	@"$(SRC_DIR)"/test/rostest_px4_run.sh mavros_posix_tests_offboard_posctl.test
	@"$(SRC_DIR)"/test/rostest_px4_run.sh mavros_posix_tests_offboard_rpyrt_ctl.test

tests_avoidance: rostest
	@"$(SRC_DIR)"/test/rostest_avoidance_run.sh mavros_posix_test_avoidance.test
	@"$(SRC_DIR)"/test/rostest_avoidance_run.sh mavros_posix_test_safe_landing.test

python_coverage:
	@mkdir -p "$(SRC_DIR)"/build/python_coverage
	@cd "$(SRC_DIR)"/build/python_coverage && cmake "$(SRC_DIR)" $(CMAKE_ARGS) -G"$(PX4_CMAKE_GENERATOR)" -DCONFIG=px4_sitl_default -DPYTHON_COVERAGE=ON
	@$(PX4_MAKE) -C "$(SRC_DIR)"/build/python_coverage
	@$(PX4_MAKE) -C "$(SRC_DIR)"/build/python_coverage metadata_airframes
	@$(PX4_MAKE) -C "$(SRC_DIR)"/build/python_coverage metadata_parameters
	#@$(PX4_MAKE) -C "$(SRC_DIR)"/build/python_coverage module_documentation # TODO: fix within coverage.py
	@coverage combine `find . -name .coverage\*`
	@coverage report -m


# static analyzers (scan-build, clang-tidy, cppcheck)
# --------------------------------------------------------------------
.PHONY: scan-build px4_sitl_default-clang clang-tidy clang-tidy-fix clang-tidy-quiet
.PHONY: cppcheck shellcheck_all validate_module_configs

scan-build:
	@export CCC_CC=clang
	@export CCC_CXX=clang++
	@rm -rf "$(SRC_DIR)"/build/px4_sitl_default-scan-build
	@rm -rf "$(SRC_DIR)"/build/scan-build/report_latest
	@mkdir -p "$(SRC_DIR)"/build/px4_sitl_default-scan-build
	@cd "$(SRC_DIR)"/build/px4_sitl_default-scan-build && scan-build cmake "$(SRC_DIR)" -GNinja -DCONFIG=px4_sitl_default
	@scan-build -o "$(SRC_DIR)"/build/scan-build cmake --build "$(SRC_DIR)"/build/px4_sitl_default-scan-build
	@find "$(SRC_DIR)"/build/scan-build -maxdepth 1 -mindepth 1 -type d -exec cp -r "{}" "$(SRC_DIR)"/build/scan-build/report_latest \;

px4_sitl_default-clang:
	@mkdir -p "$(SRC_DIR)"/build/px4_sitl_default-clang
	@cd "$(SRC_DIR)"/build/px4_sitl_default-clang && cmake "$(SRC_DIR)" $(CMAKE_ARGS) -G"$(PX4_CMAKE_GENERATOR)" -DCONFIG=px4_sitl_default -DCMAKE_C_COMPILER=clang -DCMAKE_CXX_COMPILER=clang++
	@$(PX4_MAKE) -C "$(SRC_DIR)"/build/px4_sitl_default-clang

clang-tidy: px4_sitl_default-clang
	@cd "$(SRC_DIR)"/build/px4_sitl_default-clang && "$(SRC_DIR)"/Tools/run-clang-tidy.py -header-filter=".*\.hpp" -j$(j_clang_tidy) -p .

# to automatically fix a single check at a time, eg modernize-redundant-void-arg
#  % run-clang-tidy-4.0.py -fix -j4 -checks=-\*,modernize-redundant-void-arg -p .
clang-tidy-fix: px4_sitl_default-clang
	@cd "$(SRC_DIR)"/build/px4_sitl_default-clang && "$(SRC_DIR)"/Tools/run-clang-tidy.py -header-filter=".*\.hpp" -j$(j_clang_tidy) -fix -p .

# modified version of run-clang-tidy.py to return error codes and only output relevant results
clang-tidy-quiet: px4_sitl_default-clang
	@cd "$(SRC_DIR)"/build/px4_sitl_default-clang && "$(SRC_DIR)"/Tools/run-clang-tidy.py -header-filter=".*\.hpp" -j$(j_clang_tidy) -p .

# TODO: Fix cppcheck errors then try --enable=warning,performance,portability,style,unusedFunction or --enable=all
cppcheck: px4_sitl_default
	@mkdir -p "$(SRC_DIR)"/build/cppcheck
	@cppcheck -i"$(SRC_DIR)"/src/examples --enable=performance --std=c++14 --std=c99 --std=posix --project="$(SRC_DIR)"/build/px4_sitl_default/compile_commands.json --xml-version=2 2> "$(SRC_DIR)"/build/cppcheck/cppcheck-result.xml > /dev/null
	@cppcheck-htmlreport --source-encoding=ascii --file="$(SRC_DIR)"/build/cppcheck/cppcheck-result.xml --report-dir="$(SRC_DIR)"/build/cppcheck --source-dir="$(SRC_DIR)"/src/

shellcheck_all:
	@"$(SRC_DIR)"/Tools/run-shellcheck.sh "$(SRC_DIR)"/ROMFS/px4fmu_common/
	@make px4_fmu-v5_default shellcheck

validate_module_configs:
	@find "$(SRC_DIR)"/src/modules "$(SRC_DIR)"/src/drivers "$(SRC_DIR)"/src/lib -name *.yaml -type f \
	-not -path "$(SRC_DIR)/src/lib/mixer_module/*" -not -path "$(SRC_DIR)/src/lib/crypto/libtommath/*" -print0 | \
	xargs -0 "$(SRC_DIR)"/Tools/validate_yaml.py --schema-file "$(SRC_DIR)"/validation/module_schema.yaml

# Cleanup
# --------------------------------------------------------------------
.PHONY: clean submodulesclean submodulesupdate gazeboclean distclean

clean:
	@[ ! -d "$(SRC_DIR)/build" ] || find "$(SRC_DIR)/build" -mindepth 1 -maxdepth 1 -type d -exec sh -c "echo {}; cmake --build {} -- clean || rm -rf {}" \; # use generated build system to clean, wipe build directory if it fails
	@git submodule foreach git clean -dX --force # some submodules generate build artifacts in source

submodulesclean:
	@git submodule foreach --quiet --recursive git clean -ff -x -d
	@git submodule update --quiet --init --recursive --force || true
	@git submodule sync --recursive
	@git submodule update --init --recursive --force --jobs 4

submodulesupdate:
	@git submodule update --quiet --init --recursive --jobs 4 || true
	@git submodule sync --recursive
	@git submodule update --init --recursive --jobs 4
	@git fetch --all --tags --recurse-submodules=yes --jobs=4

gazeboclean:
	@rm -rf ~/.gazebo/*

distclean: gazeboclean
	@git submodule deinit --force $(SRC_DIR)
	@rm -rf "$(SRC_DIR)/build"
	@git clean --force -X "$(SRC_DIR)/msg/" "$(SRC_DIR)/platforms/" "$(SRC_DIR)/posix-configs/" "$(SRC_DIR)/ROMFS/" "$(SRC_DIR)/src/" "$(SRC_DIR)/test/" "$(SRC_DIR)/Tools/"

# Help / Error / Misc
# --------------------------------------------------------------------

# All other targets are handled by PX4_MAKE. Add a rule here to avoid printing an error.
%:
	$(if $(filter $(FIRST_ARG),$@), \
		$(error "Make target $@ not found. It either does not exist or $@ cannot be the first argument. Use '$(MAKE) help|list_config_targets' to get a list of all possible [configuration] targets."),@#)

# Print a list of non-config targets (based on http://stackoverflow.com/a/26339924/1487069)
help:
	@echo "Usage: $(MAKE) <target>"
	@echo "Where <target> is one of:"
	@$(MAKE) -pRrq -f $(lastword $(MAKEFILE_LIST)) : 2>/dev/null | \
		awk -v RS= -F: '/^# File/,/^# Finished Make data base/ {if ($$1 !~ "^[#.]") {print $$1}}' | sort | \
		egrep -v -e '^[^[:alnum:]]' -e '^($(subst $(space),|,$(ALL_CONFIG_TARGETS)))$$' -e '_default$$' -e '^(Makefile)'
	@echo
	@echo "Or, $(MAKE) <config_target> [<make_target(s)>]"
	@echo "Use '$(MAKE) list_config_targets' for a list of configuration targets."

# Print a list of all config targets.
list_config_targets:
	@for targ in $(patsubst %_default,%[_default],$(ALL_CONFIG_TARGETS)); do echo $$targ; done

check_nuttx : $(call make_list,nuttx) \
	sizes

check_linux : $(call make_list,linux) \
	sizes

check_px4: $(call make_list,nuttx,"px4") \
	sizes

check_nxp: $(call make_list,nuttx,"nxp") \
	sizes

ifneq ($(ROS2_WS_DIR),)
  ROS2_WS_DIR := $(basename ${ROS2_WS_DIR})
else
  ROS2_WS_DIR := ~/colcon_ws
endif

update_ros2_bridge:
	@Tools/update_px4_ros2_bridge.sh --ws_dir ${ROS2_WS_DIR} --all

update_px4_ros_com:
	@Tools/update_px4_ros2_bridge.sh --ws_dir ${ROS2_WS_DIR} --px4_ros_com

update_px4_msgs:
	@Tools/update_px4_ros2_bridge.sh --ws_dir ${ROS2_WS_DIR} --px4_msgs
