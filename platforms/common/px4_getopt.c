/****************************************************************************
 *
 * Copyright (c) 2015 Mark Charlebois. All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions
 * are met:
 *
 * 1. Redistributions of source code must retain the above copyright
 *    notice, this list of conditions and the following disclaimer.
 * 2. Redistributions in binary form must reproduce the above copyright
 *    notice, this list of conditions and the following disclaimer in
 *    the documentation and/or other materials provided with the
 *    distribution.
 * 3. Neither the name PX4 nor the names of its contributors may be
 *    used to endorse or promote products derived from this software
 *    without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 * "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
 * LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
 * FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
 * COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
 * INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
 * BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS
 * OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED
 * AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
 * LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
 * ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 * POSSIBILITY OF SUCH DAMAGE.
 *
 ****************************************************************************/

/**
 * @file px4_getopt.cpp
 * Minimal, thread safe version of getopt
 */

#include <px4_platform_common/getopt.h>
#include <stdio.h>

// check if p is a valid option and if the option takes an arg
static char isvalidopt(char p, const char *options, int *takesarg)
{
	int idx = 0;
	*takesarg = 0;

	while (options[idx] != 0 && p != options[idx]) {
		++idx;
	}

	if (options[idx] == 0) {
		return '?';
	}

	if (options[idx + 1] == ':') {
		*takesarg = 1;
	}

	return options[idx];
}

// reorder argv and put non-options at the end
static int reorder(int argc, char **argv, const char *options)
{
	char *tmp_argv[argc];
	char c;
	int idx = 1;
	int tmpidx = 1;
	int takesarg;

	// 从头开始遍历argv数组，把配置指令全部识别出来，然后
	// 按照顺序存储到临时数组tmp_argv中。配置指令指的是以'-'开头的
	// 指令，比如-R 90。
	// move the options to the front
	while (idx < argc && argv[idx] != 0) {
		// 如果检测到argv中以'-'开头的指令，那么进入下面的分支
		if (argv[idx][0] == '-') {
			// 判断是否合理，观察options这32位数字中是否包含argv[idx][1]所存储的字母，
			// 如果包含字母，那么判定这个字母是合理的。
			// 如果是合理的，那么返回argv[idx][1]所存储的字母，比如说R。
			// 如果判定argv[idx][1]所存储的字母是合理的，并且字母后面有冒号：的话，把takesarg置为1
			c = isvalidopt(argv[idx][1], options, &takesarg);

			if (c == '?') {
				return 1;
			}

			// 把配置指令从argv中存储到临时数组tmp_argv中
			// 比如把-R从从argv中存储到临时数组tmp_argv中
			tmp_argv[tmpidx] = argv[idx];
			tmpidx++;

			// 根据options判断，如果配置指令带参数，那么进入下面的分支
			if (takesarg) {
				if (idx + 1 >= argc) { //Error: option takes an argument, but there is no more argument
					return 1;
				}

				// 把配置指令对应的参数保存到临时数组中
				// 比如把argv中的-R 90指令中的90保存到临时数组tmp_argv中
				tmp_argv[tmpidx] = argv[idx + 1];
				// printf("tmp_argv[%d] = %s\n", tmpidx, tmp_argv[tmpidx]);
				tmpidx++;
				idx++;
			}
		}

		idx++;
	}

	// 把idx重新赋值为1，从头开始遍历argv中的所有指令。把非配置指令，
	// 也就是不是以'-'开头的指令按照顺序保存在临时数组tmp_argv中。
	// Add non-options to the end
	idx = 1;

	while (idx < argc && argv[idx] != 0) {
		if (argv[idx][0] == '-') {
			c = isvalidopt(argv[idx][1], options, &takesarg);

			if (c == '?') {
				return c;
			}

			if (takesarg) {
				idx++;
			}

		} else {
			tmp_argv[tmpidx] = argv[idx];
			tmpidx++;
		}

		idx++;
	}

	// 把临时数组tmp_argv中的指令重新赋值给argv，
	// 实现对argv的重新排序。
	// Reorder argv
	for (idx = 1; idx < argc; idx++) {
		argv[idx] = tmp_argv[idx];
	}

	return 0;
}

//
// px4_getopt
//
// returns:
//            the valid option character
//            '?' if any option is unknown
//            -1 if no remaining options
//
// If the option takes an arg, myoptarg will be updated accordingly.
// After each call to px4_getopt, myoptind in incremented to the next
// unparsed arg index.
// Argv is changed to put all options and option args at the beginning,
// followed by non-options.
//
__EXPORT int px4_getopt(int argc, char *argv[], const char *options, int *myoptind, const char **myoptarg)
{
	char *p;
	char c;
	int takesarg;

	// *myoptind等于1，说明需要初始化
	if (*myoptind == 1) {
		// 重新排序成功后，返回的值是0。如果是非0值，说明重新排序失败了。
		// 重新排序的目的：argv中的内容和options中的内容是对应的。options中的字母加冒号：的组合，
		// 比如说R：这种组合就是options中的配置项，并且应该是对应参数的。
		// argv中存储了字母加参数，这与options是相一致的。我推测argv中的命令是-R 90这种形式。
		// reorder中会根据传入的argv的内容与options的内容匹配。具体来说，当检测到argv中的指令开头
		// 是'-'后，会判断后面的字母R是否在options中存在。如果options中也存在这个字母R，那么会判断
		// options中是否紧跟着冒号：。如果紧跟者冒号：，那么就认为argv中的指令是合理的。并且，把这个指令，
		// 也就是-R 90保存再临时数组中。遍历所有的以'-'开头的指令后，那么临时数组中就按照顺序保存了所有的
		// 配置指令（以‘-’开头的指令，比如-R 90）。
		// 之后，把argv中的剩余指令按照顺序保存在临时数组中。
		// 最后，把临时数组重新赋值给argv，实现对argv的重新排序。
		// 排序成功后，会返回0。如果返回的不是0，说明排序失败了。
		if (reorder(argc, argv, options) != 0) {
			*myoptind += 1;
			return (int)'?';
		}
	}

	p = argv[*myoptind];

	if (*myoptarg == 0) {
		*myoptarg = argv[*myoptind];
	}

	if (p && options && myoptind && p[0] == '-') {
		c = isvalidopt(p[1], options, &takesarg);

		if (c == '?') {
			*myoptind += 1;
			return (int)c;
		}

		*myoptind += 1;

		if (takesarg) {
			*myoptarg = argv[*myoptind];

			if (!*myoptarg) { //Error: option takes an argument, but there is no more argument
				return -1;
			}

			*myoptind += 1;
		}

		return (int)c;
	}

	return -1;
}
