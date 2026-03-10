# find PX4 config
#  look for in tree board config that matches CONFIG input
if(NOT PX4_CONFIG_FILE)

	# find是搜索符合条件的文件的命令
	# GLOB_RECURSE表示递归搜索，board_configs是存储结果的变量
	# 在相对于${PX4_SOURCE_DIR}/boards的路径下搜索
	# ${PX4_SOURCE_DIR}的值是/home/bitgar/PX4/PX4_1_13_3/PX4-Autopilot
	# 筛选条件是boards文件夹下以.px4board结尾的文件
	file(GLOB_RECURSE board_configs
		RELATIVE "${PX4_SOURCE_DIR}/boards"
		"boards/*.px4board"
		)

	# ${board_configs}的值是？？？因为这个分支没有进入，所以我不知道它的值
	# 好像进来了这个分支。输出结果是
	# /home/bitgar/PX4/PX4_1_13_3/PX4-Autopilot/boards/px4/fmu-v3/default.px4board
	message(STATUS "Mr Zhu, board_configs is: ${board_configs}")

	set(PX4_CONFIGS ${board_configs} CACHE STRING "PX4 board configs" FORCE)

	foreach(filename ${board_configs})
		# parse input CONFIG into components to match with existing in tree configs
		#  the platform prefix (eg nuttx_) is historical, and removed if present
		string(REPLACE ".px4board" "" filename_stripped ${filename})
		string(REPLACE "/" ";" config ${filename_stripped})
		list(LENGTH config config_len)

		if(${config_len} EQUAL 3)
			list(GET config 0 vendor)
			list(GET config 1 model)
			list(GET config 2 label)

			set(board "${vendor}${model}")

			# <VENDOR>_<MODEL>_<LABEL> (eg px4_fmu-v2_default)
			# <VENDOR>_<MODEL>_default (eg px4_fmu-v2) # allow skipping label if "default"
			if ((${CONFIG} MATCHES "${vendor}_${model}_${label}") OR # match full vendor, model, label
			    ((${label} STREQUAL "default") AND (${CONFIG} STREQUAL "${vendor}_${model}")) # default label can be omitted
			)
				set(PX4_CONFIG_FILE "${PX4_SOURCE_DIR}/boards/${filename}" CACHE FILEPATH "path to PX4 CONFIG file" FORCE)
				set(PX4_BOARD_DIR "${PX4_SOURCE_DIR}/boards/${vendor}/${model}" CACHE STRING "PX4 board directory" FORCE)
                set(MODEL "${model}" CACHE STRING "PX4 board model" FORCE)
                set(VENDOR "${vendor}" CACHE STRING "PX4 board vendor" FORCE)
                set(LABEL "${label}" CACHE STRING "PX4 board vendor" FORCE)
				break()
			endif()

			# <BOARD>_<LABEL> (eg px4_fmu-v2_default)
			# <BOARD>_default (eg px4_fmu-v2) # allow skipping label if "default"
			if ((${CONFIG} MATCHES "${board}_${label}") OR # match full board, label
			    ((${label} STREQUAL "default") AND (${CONFIG} STREQUAL "${board}")) # default label can be omitted
			)
				set(PX4_CONFIG_FILE "${PX4_SOURCE_DIR}/boards/${filename}" CACHE FILEPATH "path to PX4 CONFIG file" FORCE)
				set(PX4_BOARD_DIR "${PX4_SOURCE_DIR}/boards/${vendor}/${model}" CACHE STRING "PX4 board directory" FORCE)
                set(MODEL "${model}" CACHE STRING "PX4 board model" FORCE)
                set(VENDOR "${vendor}" CACHE STRING "PX4 board vendor" FORCE)
                set(LABEL "${label}" CACHE STRING "PX4 board vendor" FORCE)
				break()
			endif()
		endif()
	endforeach()
endif()

if(NOT PX4_CONFIG_FILE)
	message(FATAL_ERROR "PX4 config file not set, try one of ${PX4_CONFIGS}")
endif()

# 变量PX4_CONFIG_FILE的输出是
# /home/bitgar/PX4/PX4_1_13_3/PX4-Autopilot/boards/px4/fmu-v3/default.px4board
message(STATUS "PX4 config file: ${PX4_CONFIG_FILE}")

# 变量PX4_BOARD_DIR的输出是
# /home/bitgar/PX4/PX4_1_13_3/PX4-Autopilot/boards/px4/fmu-v3
message(STATUS "Mr Zhu, PX4_BOARD_DIR is: ${PX4_BOARD_DIR}!")

include_directories(${PX4_BOARD_DIR}/src)

set(PX4_BOARD ${VENDOR}_${MODEL} CACHE STRING "PX4 board" FORCE)

# board name is uppercase with no underscores when used as a define
string(TOUPPER ${PX4_BOARD} PX4_BOARD_NAME)
string(REPLACE "-" "_" PX4_BOARD_NAME ${PX4_BOARD_NAME})
set(PX4_BOARD_NAME ${PX4_BOARD_NAME} CACHE STRING "PX4 board define" FORCE)

set(PX4_BOARD_VENDOR ${VENDOR} CACHE STRING "PX4 board vendor" FORCE)
set(PX4_BOARD_MODEL ${MODEL} CACHE STRING "PX4 board model" FORCE)

set(PX4_BOARD_LABEL ${LABEL} CACHE STRING "PX4 board label" FORCE)

set(PX4_CONFIG "${PX4_BOARD_VENDOR}_${PX4_BOARD_MODEL}_${PX4_BOARD_LABEL}" CACHE STRING "PX4 config" FORCE)

if(EXISTS "${PX4_BOARD_DIR}/uavcan_board_identity")
include ("${PX4_BOARD_DIR}/uavcan_board_identity")
endif()

if(EXISTS "${PX4_BOARD_DIR}/sitl.cmake")
include ("${PX4_BOARD_DIR}/sitl.cmake")
endif()
