/**
 * @file DataValidator.cpp
 *
 * A data validation class to identify anomalies in data streams
 *
 * @author Lorenz Meier <lorenz@px4.io>
 */

#include "DataValidator.hpp"

#include <px4_platform_common/log.h>

void DataValidator::put(uint64_t timestamp, float val, uint32_t error_count_in, uint8_t priority_in)
{
	float data[dimensions] = {val};  // sets the first value and all others to 0
	put(timestamp, data, error_count_in, priority_in);
}

void DataValidator::put(uint64_t timestamp, const float val[dimensions], uint32_t error_count_in, uint8_t priority_in)
{
	// 只要调用了put函数，那么事件计数器_event_count就会加1。
	// _event_count表征的是put函数被调用了多少次。
	// 因为它是个uint64_t类型的变量，所以我估计不会有清零的地方。
	_event_count++;

	// 当加速度计/陀螺仪数据的故障数目多于已有的故障数据数目时，进入下面的分支。
	if (error_count_in > _error_count) {
		// 误差密度 = 误差密度 + （加速度计/陀螺仪故障数目 - 已有的故障数据数目）
		_error_density += (error_count_in - _error_count);

	} else if (_error_density > 0) {
		//  当加速度计/陀螺仪数据的故障数目小于已有的故障数据数目，并且误差密度高于0时，
		// 误差密度 = 误差密度 - 1
		// 这里看起来是判定此时加速度计/陀螺仪的数据是健康的，没有出现故障。
		_error_density--;
	}

	// 将当前的误差数据数目，更新为当前输入的加速度计/陀螺仪数据的误差数目
	_error_count = error_count_in;

	// 将当前的优先级，更新为当前输入的加速度计/陀螺仪的优先级
	_priority = priority_in;

	// 用for循环，逐个处理三轴加速度计/陀螺仪的测量数据
	for (unsigned i = 0; i < dimensions; i++) {
		// 判断当前的加速度计/陀螺仪数据是否是有限的，即是否是合理/有效的
		if (PX4_ISFINITE(val[i])) {
			// 当数据有效时，进入此分支。
			// _time_last是上一时刻的时间戳，当第一次进入这个程序时，它的值为0。
			// 这个判定的意思是，如果第一次进入这个判定，那么初始化3个变量，
			// 即平均值，低通滤波值，RMS值。
			if (_time_last == 0) {
				_mean[i] = 0;
				_lp[i] = val[i];
				_M2[i] = 0;

			} else {
			// 如果不是第一次进入这个判定，那么进入此分支。
				// lp_val = 输入值 - 上一时刻的低通滤波值
				float lp_val = val[i] - _lp[i];

				// 不知为何，这里计算了一个增量。
				// 然后下面2行代码用这个增量计算出了平均值和RMS值。
				// 再然后，用RMS计算除了均方根误差。
				float delta_val = lp_val - _mean[i];

				// 计算出平均值
				_mean[i] += delta_val / _event_count;

				// 计算出RMS值，即均方根植
				_M2[i] += delta_val * (lp_val - _mean[i]);

				// 计算出root mean square error，即均方根误差
				_rms[i] = sqrtf(_M2[i] / (_event_count - 1));

				// |上一时刻测量值 - 当前时刻测量值| 低于 设定阈值，_value_equal_count加1。
				// |上一时刻测量值 - 当前时刻测量值| 大于等于 设定阈值，_value_equal_count清零。
				// 这里是在判断传感器数据是否出现了“停滞”，即很长时间内没有发生变化。
				// 它在计数上一时刻和当前时刻测量值相同的次数。
				if (fabsf(_value[i] - val[i]) < 0.000001f) {
					_value_equal_count++;

				} else {
					_value_equal_count = 0;
				}
			}

			// 计算低通滤波值
			// XXX replace with better filter, make it auto-tune to update rate
			_lp[i] = _lp[i] * 0.99f + 0.01f * val[i];

			// 将上一时刻的测量值，更新为当前时刻的测量值
			_value[i] = val[i];
		}
	}

	// 将上一时刻的时间戳，更新为当前时刻的时间戳
	_time_last = timestamp;
}

float DataValidator::confidence(uint64_t timestamp)
{

	float ret = 1.0f;

	/* check if we have any data */
	if (_time_last == 0) {
		// 如果是第一次进入这个函数，此时_time_last为0，进入此处分支
		_error_mask |= ERROR_FLAG_NO_DATA;
		ret = 0.0f;

	} else if (timestamp > _time_last + _timeout_interval) {
		// 如果当前时间戳相对上一时刻的时间戳，超时了，那么错误掩码  或  超时
		/* timed out - that's it */
		_error_mask |= ERROR_FLAG_TIMEOUT;
		ret = 0.0f;

	} else if (_value_equal_count > _value_equal_count_threshold) {
		// 既不是首次进入函数，又没有超时，并且当前时刻测量值与上一时刻测量值
		// 相等的数目超过阈值，那么进入此处分支，并且 错误掩码 或 stale_data
		// 这里是在判断传感器数据是否出现了“停滞”，即很长时间内没有发生变化。
		/* we got the exact same sensor value N times in a row */
		_error_mask |= ERROR_FLAG_STALE_DATA;
		ret = 0.0f;

	} else if (_error_count > NORETURN_ERRCOUNT) {
		// 既不是首次进入函数，又没有超时，并且错误数目超过了阈值，
		// 那么进入此处分支，并且 错误掩码 或 HIGH_ERRCOUNT
		/* check error count limit */
		_error_mask |= ERROR_FLAG_HIGH_ERRCOUNT;
		ret = 0.0f;

	} else if (_error_density > ERROR_DENSITY_WINDOW) {
		// 对错误密度作限幅处理
		/* cap error density counter at window size */
		_error_mask |= ERROR_FLAG_HIGH_ERRDENSITY;
		_error_density = ERROR_DENSITY_WINDOW;
	}

	/* no critical errors */
	if (ret > 0.0f) {
		// 如果没有明显的错误，那么进入此处分支
		// 用下面这行代码计算长度为N的时间窗口内的局部错误密度
		/* return local error density for last N measurements */
		ret = 1.0f - (_error_density / ERROR_DENSITY_WINDOW);

		if (ret > 0.0f) {
			// 没有错误，错误掩码 或 NO_ERROR
			_error_mask = ERROR_FLAG_NO_ERROR;
		}
	}

	return ret;
}

void DataValidator::print()
{
	if (_time_last == 0) {
		PX4_INFO_RAW("\tno data\n");
		return;
	}

	for (unsigned i = 0; i < dimensions; i++) {
		PX4_INFO_RAW("\tval: %8.4f, lp: %8.4f mean dev: %8.4f RMS: %8.4f conf: %8.4f\n", (double)_value[i],
			     (double)_lp[i], (double)_mean[i], (double)_rms[i], (double)confidence(hrt_absolute_time()));
	}
}
