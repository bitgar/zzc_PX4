/**
 * @file voted_sensors_update.cpp
 *
 * @author Beat Kueng <beat-kueng@gmx.net>
 */

#include "voted_sensors_update.h"

#include <lib/sensor_calibration/Utilities.hpp>
#include <lib/geo/geo.h>
#include <lib/systemlib/mavlink_log.h>
#include <uORB/Subscription.hpp>

using namespace sensors;
using namespace matrix;
using namespace time_literals;

VotedSensorsUpdate::VotedSensorsUpdate(bool hil_enabled,
				       uORB::SubscriptionCallbackWorkItem(&vehicle_imu_sub)[MAX_SENSOR_COUNT]) :
	ModuleParams(nullptr),
	_vehicle_imu_sub(vehicle_imu_sub),
	_hil_enabled(hil_enabled)
{
	_sensor_selection_pub.advertise();
	_sensors_status_imu_pub.advertise();

	if (_hil_enabled) { // HIL has less accurate timing so increase the timeouts a bit
		_gyro.voter.set_timeout(500000);
		_accel.voter.set_timeout(500000);
	}

	initializeSensors();

	parametersUpdate();
}

void VotedSensorsUpdate::initializeSensors()
{
	initSensorClass(_gyro, MAX_SENSOR_COUNT);
	initSensorClass(_accel, MAX_SENSOR_COUNT);
}

void VotedSensorsUpdate::parametersUpdate()
{
	// 这句代码的意思是，只要调用了parametersUpdate这个函数，哪怕只有一次，
	// 那么参数就已经更新了，即把_parameter_update赋值为true。
	_parameter_update = true;

	// 从字面上来看，这个函数在更新参数
	updateParams();

	// run through all IMUs
	for (uint8_t uorb_index = 0; uorb_index < MAX_SENSOR_COUNT; uorb_index++) {
		// 这里根据uorb_index定义了4个ORB_ID为vehicle_imu的变量imu
		// 很明显，这里是在跟sensors.cpp中的4个量，即
		// uORB::SubscriptionCallbackWorkItem
		// _vehicle_imu_sub[MAX_SENSOR_COUNT]作匹配
		uORB::SubscriptionData<vehicle_imu_s> imu{ORB_ID(vehicle_imu), uorb_index};

		// 推测这里的update是在对imu赋值
		imu.update();

		if (imu.advertised() && (imu.get().timestamp != 0)
		    && (imu.get().accel_device_id != 0) && (imu.get().gyro_device_id != 0)) {

			// find corresponding configured accel priority
			int8_t accel_cal_index = calibration::FindCurrentCalibrationIndex("ACC", imu.get().accel_device_id);

			if (accel_cal_index >= 0) {
				// found matching CAL_ACCx_PRIO
				int32_t accel_priority_old = _accel.priority_configured[uorb_index];

				_accel.priority_configured[uorb_index] = calibration::GetCalibrationParamInt32("ACC", "PRIO", accel_cal_index);

				if (accel_priority_old != _accel.priority_configured[uorb_index]) {
					if (_accel.priority_configured[uorb_index] == 0) {
						// disabled
						_accel.priority[uorb_index] = 0;

					} else {
						// change relative priority to incorporate any sensor faults
						int priority_change = _accel.priority_configured[uorb_index] - accel_priority_old;
						_accel.priority[uorb_index] = math::constrain(_accel.priority[uorb_index] + priority_change, static_cast<int32_t>(1),
									      static_cast<int32_t>(100));
					}
				}
			}

			// find corresponding configured gyro priority
			int8_t gyro_cal_index = calibration::FindCurrentCalibrationIndex("GYRO", imu.get().gyro_device_id);

			if (gyro_cal_index >= 0) {
				// found matching CAL_GYROx_PRIO
				int32_t gyro_priority_old = _gyro.priority_configured[uorb_index];

				_gyro.priority_configured[uorb_index] = calibration::GetCalibrationParamInt32("GYRO", "PRIO", gyro_cal_index);

				if (gyro_priority_old != _gyro.priority_configured[uorb_index]) {
					if (_gyro.priority_configured[uorb_index] == 0) {
						// disabled
						_gyro.priority[uorb_index] = 0;

					} else {
						// change relative priority to incorporate any sensor faults
						int priority_change = _gyro.priority_configured[uorb_index] - gyro_priority_old;
						_gyro.priority[uorb_index] = math::constrain(_gyro.priority[uorb_index] + priority_change, static_cast<int32_t>(1),
									     static_cast<int32_t>(100));
					}
				}
			}
		}
	}
}

void VotedSensorsUpdate::imuPoll(struct sensor_combined_s &raw)
{
	const hrt_abstime time_now_us = hrt_absolute_time();

	// 推测下面这个程序是在处理每一个IMU设备的数据和数据状态
	for (int uorb_index = 0; uorb_index < MAX_SENSOR_COUNT; uorb_index++) {
		vehicle_imu_s imu_report;

		if ((_accel.priority[uorb_index] > 0) && (_gyro.priority[uorb_index] > 0)
		    && _vehicle_imu_sub[uorb_index].update(&imu_report)) {
			// _vehicle_imu_sub[uorb_index].update(&imu_report)这行代码将
			// 速度增量和角度增量等测量值赋给了变量imu_report。
			// _vehicle_imu_sub是个SubscriptionCallbackWorkItem类型的回调变量。
			// 估摸着在某个变量发布后，会把它所在模块加入到工作队列WorkjQueue中，
			// 然后参与调度运行。另外，只有在它所在模块被调度后，它的成员函数
			// update才能正常地被触发运行，返回true值，否则我估计会返回false值。

			// 我觉得IMU状态这个变量的赋值放在这里有些不伦不类，与上下文无关
			// copy corresponding vehicle_imu_status for accel & gyro error counts
			vehicle_imu_status_s imu_status{};

			// _vehicle_imu_status_subs这个变量在.h文件中被声明和定义，看起来
			// 是个2维数组，对应的ORB ID为vehicle_imu_status。
			// 程序作者很自信，没有检查vehicle_imu_status对应的量是否有更新，
			// 直接在这里赋值了。
			_vehicle_imu_status_subs[uorb_index].copy(&imu_status);

			// 把imu_report存储的加速度计和陀螺仪的设备ID赋值给voted_sensors_updated.h
			// 中声明和定义的加速度计和陀螺仪的设备ID变量。
			_accel_device_id[uorb_index] = imu_report.accel_device_id;
			_gyro_device_id[uorb_index] = imu_report.gyro_device_id;

			// 从imu_report中获取速度增量的时间间隔和速度增量。
			// 然后，用时间间隔和速度增量计算出当前时刻的加速度。
			// convert the delta velocities to an equivalent acceleration
			const float accel_dt_inv = 1.e6f / (float)imu_report.delta_velocity_dt;
			Vector3f accel_data = Vector3f{imu_report.delta_velocity} * accel_dt_inv;

			// 从imu_report中获取角度增量的时间间隔和角度增量。
			// 然后，用时间间隔和角度增量计算出当前时刻的角速度。
			// convert the delta angles to an equivalent angular rate
			const float gyro_dt_inv = 1.e6f / (float)imu_report.delta_angle_dt;
			Vector3f gyro_rate = Vector3f{imu_report.delta_angle} * gyro_dt_inv;

			// _last_sensor_data是voted_sensors_updated.h中声明和定义的一个
			// sensor_combined_s类型变量。
			// 把imu_report中的采样时间戳赋值给_last_sensor_data中的时间戳。
			_last_sensor_data[uorb_index].timestamp = imu_report.timestamp_sample;
			// 把imu_report中的三轴加速度值赋给_last_sensor_data中的三轴加速度，单位都是m/s^2。
			_last_sensor_data[uorb_index].accelerometer_m_s2[0] = accel_data(0);
			_last_sensor_data[uorb_index].accelerometer_m_s2[1] = accel_data(1);
			_last_sensor_data[uorb_index].accelerometer_m_s2[2] = accel_data(2);
			// 把imu_report中的速度增量时间赋值给_last_sensor_data中的加速度积分时间。
			_last_sensor_data[uorb_index].accelerometer_integral_dt = imu_report.delta_velocity_dt;
			// 把imu_report中的采样时间戳赋值给_last_sensor_data中的时间戳。
			// clipping表示“截断”。要么是测量值超过了传感器的量程，出现了截断。要么是其他问题
			// 导致出现了截断。总而言之，我估摸着这里的“截断”/clipping表征传感器出现了故障。
			// 放到这里来看，对应的就是加速度计出现了故障。
			_last_sensor_data[uorb_index].accelerometer_clipping = imu_report.delta_velocity_clipping;

			// 从变量的命名上来看，这里的单位是rad。但是，从实际的计算过程来看，这里的单位是rad/s。
			// 把imu_report中的三轴角速度值赋给_last_sensor_data中的三轴角速度，单位都是rad/s。
			_last_sensor_data[uorb_index].gyro_rad[0] = gyro_rate(0);
			_last_sensor_data[uorb_index].gyro_rad[1] = gyro_rate(1);
			_last_sensor_data[uorb_index].gyro_rad[2] = gyro_rate(2);
			// 把imu_report中的角度增量时间间隔赋给_last_sensor_data中的角速度积分时间间隔。
			_last_sensor_data[uorb_index].gyro_integral_dt = imu_report.delta_angle_dt;

			// 把imu_report中的加速度校正数目赋给_last_sensor_data中的加速度校正数目。
			_last_sensor_data[uorb_index].accel_calibration_count = imu_report.accel_calibration_count;
			// 把imu_report中的角速度校正数目赋给_last_sensor_data中的角速度校正数目。
			_last_sensor_data[uorb_index].gyro_calibration_count = imu_report.gyro_calibration_count;

			// 把imu_report中的时间戳赋给_last_accel_timestamp。
			_last_accel_timestamp[uorb_index] = imu_report.timestamp_sample;
			// _last_accel_timestamp是声明定义于voted_sensors_updated.h中的uint64_t的4位数组。
			// _last_accel_timestamp感觉是当前加速度的时间戳。

			// put里面调用了另一个put函数，在计算加速度计的平均值/RMSE/低通滤波值
			// 输入参数为：1.当前传感器的索引；2.当前加速度计的时间戳；3.当前加速度计的三轴加速度测量值；
			// 4.IMU状态中的加速度误差数目；5.当前加速度计的优先级
			_accel.voter.put(uorb_index, imu_report.timestamp, _last_sensor_data[uorb_index].accelerometer_m_s2,
					 imu_status.accel_error_count, _accel.priority[uorb_index]);

			// put里面调用了另一个put函数，在计算陀螺仪的平均值/RMSE/低通滤波值
			// 输入参数为：1.当前传感器的索引；2.当前陀螺仪的时间戳；3.当前陀螺仪的三轴角速度测量值；
			// 4.IMU状态中的陀螺仪误差数目；5.当前陀螺仪的优先级
			_gyro.voter.put(uorb_index, imu_report.timestamp, _last_sensor_data[uorb_index].gyro_rad,
					imu_status.gyro_error_count, _gyro.priority[uorb_index]);
		}
	}

	// 寻找当前时刻最优的传感器
	// find the best sensor
	int accel_best_index = _accel.last_best_vote;
	int gyro_best_index = _gyro.last_best_vote;
	// 上面两行代码定义了当前时刻  最好的加速度计和陀螺仪 的索引，
	// 并且把索引初始化为上一时刻 最好的加速度计和陀螺仪  的索引。

	if (!_parameter_update) {
		// 参数没有更新的时候，进入此分支。
		// 参数有更新的时候，跳过此分支。
		// update current accel/gyro selection, skipped on cycles where parameters update
		_accel.voter.get_best(time_now_us, &accel_best_index);
		_gyro.voter.get_best(time_now_us, &gyro_best_index);
		// 我看过get_best函数了。里面用confidence等值算出了一个最好的加速度计/陀螺仪索引。
		// 此外，它还返回了类型为float *的指针。

		// 没能获取IMU的模式的参数 并且 （选择器的时间戳不为0  或  选择器有更新）
		// 满足上述条件时，进入下面的分支。
		if (!_param_sens_imu_mode.get() && ((_selection.timestamp != 0) || (_sensor_selection_sub.updated()))) {
			// 用选择器来寻找最好的传感器的索引
			// use sensor_selection to find best
			// 把选择器的内容更新到_selection中
			if (_sensor_selection_sub.update(&_selection)) {
				// reset inconsistency checks against primary
				// 把4个IMU（加速度计+陀螺仪）传感器中的不一致性结果全部清零。
				// 不一致性的后缀时_diff
				for (int sensor_index = 0; sensor_index < MAX_SENSOR_COUNT; sensor_index++) {
					_accel_diff[sensor_index].zero();
					_gyro_diff[sensor_index].zero();
				}
			}

			// 遍历4个IMU，包含加速度计和陀螺仪
			for (int i = 0; i < MAX_SENSOR_COUNT; i++) {
				// 加速度计的设备ID不为0---->感觉这是指加速度计的驱动是有效的
				// 并且  加速度计的设备ID与选择器中的加速度计的设备ID相同
				// 把最好的加速度计的索引赋值为i
				if ((_accel_device_id[i] != 0) && (_accel_device_id[i] == _selection.accel_device_id)) {
					accel_best_index = i;
				}

				// 陀螺仪的设备ID不为0---->感觉这是指陀螺仪的驱动是有效的
				// 并且  陀螺仪的设备ID与选择器中的陀螺仪的设备ID相同
				// 把最好的陀螺仪的索引赋值为i
				if ((_gyro_device_id[i] != 0) && (_gyro_device_id[i] == _selection.gyro_device_id)) {
					gyro_best_index = i;
				}
			}

		} else {
			// 上面那个判定条件没有满足，就进入此分支
			// 如果SENS_IMU_MODE被使能，或者ORB_ID为ORB_ID(sensor_selection)的量从来没有被推送，
			// 那么就进入此分支。
			// 这里是用传感器投票机制来寻找最好的IMU（包含加速度计和陀螺仪）索引？
			// 不对。
			// 看起来它只要参数没更新，它就用传感器投票机制来计算最好的IMU索引。
			// 如果SENS_IMU_MODE没有使能，ORB_ID为ORB_ID(sensor_selection)的量被发布了，那么投票机制的计算结果
			// 就不会被覆盖。否则会用上面那个分支来覆盖。没覆盖的话，这里会对故障类型作一些处理。
			// use sensor voter to find best if SENS_IMU_MODE is enabled or ORB_ID(sensor_selection) has never published
			checkFailover(_accel, "Accel", events::px4::enums::sensor_type_t::accel);
			checkFailover(_gyro, "Gyro", events::px4::enums::sensor_type_t::gyro);
		}
	}

	// 把最好的传感器的数据写到输出变量中
	// write data for the best sensor to output variables
	if ((accel_best_index >= 0) && (accel_best_index < MAX_SENSOR_COUNT) && (_accel_device_id[accel_best_index] != 0)
	    && (gyro_best_index >= 0) && (gyro_best_index < MAX_SENSOR_COUNT) && (_gyro_device_id[gyro_best_index] != 0)) {
		// 最好的加速度计的索引>=0  并且  最好的加速度计的索引小于4  并且  最好的加速度计的索引的设备ID不为0
		// 并且
		// 最好的陀螺仪的索引>=0  并且  最好的陀螺仪的索引小于4  并且  最好的陀螺仪的索引的设备ID不为0
		// 满足上面的条件，才会进入此分支

		// 原始值的时间戳，被赋值为最新的，同时也是最好的陀螺仪数据的时间戳
		raw.timestamp = _last_sensor_data[gyro_best_index].timestamp;

		// 原始测量值的三轴加速度测量值，被赋值为最新的，同时也是最好的加速度测量值
		memcpy(&raw.accelerometer_m_s2, &_last_sensor_data[accel_best_index].accelerometer_m_s2,
		       sizeof(raw.accelerometer_m_s2));

		// 原始测量值的三轴陀螺仪测量值，被赋值为最新的，同时也是最好的陀螺仪测量值
		memcpy(&raw.gyro_rad, &_last_sensor_data[gyro_best_index].gyro_rad, sizeof(raw.gyro_rad));

		// 原始测量值的加速度积分时间间隔，被赋值为最新的，同时也是最好的加速度积分时间间隔
		raw.accelerometer_integral_dt = _last_sensor_data[accel_best_index].accelerometer_integral_dt;

		// 原始测量值的陀螺仪积分时间间隔，被赋值为最新的，同时也是最好的陀螺仪时间间隔
		raw.gyro_integral_dt = _last_sensor_data[gyro_best_index].gyro_integral_dt;

		// 原始测量值的加速度截断，被赋值为最新的，同时也是最好的加速度计的截断
		raw.accelerometer_clipping = _last_sensor_data[accel_best_index].accelerometer_clipping;

		// 原始测量值的加速度校正数据的数目，被赋值为最新的，同时也是最好的加速度校正数据的数目
		raw.accel_calibration_count = _last_sensor_data[accel_best_index].accel_calibration_count;

		// 原始测量值的陀螺仪校正数据的数目，被赋值为最新的，同时也是最好的陀螺仪校正数据的数目
		raw.gyro_calibration_count = _last_sensor_data[gyro_best_index].gyro_calibration_count;

		if ((accel_best_index != _accel.last_best_vote) || (_selection.accel_device_id != _accel_device_id[accel_best_index])) {
			// 当前最好的加速度计的索引  不等于  上一时刻最好的加速度计的索引
			// 或者
			// 选择器中加速度计的设备ID  不等于 最好加速度计的设备ID
			// 进入此分支

			// 当前的最好的加速度计的索引，更新为经过计算所得出的当前的最好的加速度计索引
			_accel.last_best_vote = (uint8_t)accel_best_index;

			// 选择器的加速度计的设备ID，更新为最好加速度计的设备ID
			_selection.accel_device_id = _accel_device_id[accel_best_index];

			// 选择器是否改变的标志为，置为true
			_selection_changed = true;
		}

		if ((_gyro.last_best_vote != gyro_best_index) || (_selection.gyro_device_id != _gyro_device_id[gyro_best_index])) {
			// 当前最好的陀螺仪的索引  不等于  上一时刻最好的陀螺仪的索引
			// 或者
			// 选择器中陀螺仪的设备ID  不等于 最好陀螺仪的设备ID
			// 进入此分支

			// 当前的最好的陀螺仪的索引，更新为经过计算所得出的当前的最好的陀螺仪索引
			_gyro.last_best_vote = (uint8_t)gyro_best_index;


			// 选择器的陀螺仪的设备ID，更新为最好陀螺仪的设备ID
			_selection.gyro_device_id = _gyro_device_id[gyro_best_index];

			// 选择器是否改变的标志为，置为true
			_selection_changed = true;

			// 看起来，这里清除了一堆的回调函数节点
			// 我没仔细分辨
			// clear all registered callbacks
			for (auto &sub : _vehicle_imu_sub) {
				sub.unregisterCallback();
			}

			// 遍历所有的IMU  开始
			for (int i = 0; i < MAX_SENSOR_COUNT; i++) {
				vehicle_imu_s report{};

				if (_vehicle_imu_sub[i].copy(&report)) {
					// 没看懂这个判定条件是什么意思

					if ((report.gyro_device_id != 0) && (report.gyro_device_id == _gyro_device_id[gyro_best_index])) {
						// 如果陀螺仪的设备ID不为0
						// 并且
						// 陀螺仪的设备ID  等于  最好陀螺仪的设备ID
						// 进入此分支

						// 把对应的IMU的回调函数注册到节点网络中
						_vehicle_imu_sub[i].registerCallback();
					}
				}
			} // 遍历所有的IMU  结束
			// 莫名其妙。上面把回调函数从节点网络中删除了，这里又把回调函数加入了节点网络。
			// 哦，我明白了。它上面是把旧的最好的IMU对应的回调函数删除了，这里是把新的，最好的IMU的回调函数注册进了节点网络。

		}
	}

	// publish sensor selection if changed
	if (_param_sens_imu_mode.get() || (_selection.timestamp == 0)) {
		//  SENS_IMU_MODE被使能  或者  选择器的时间戳为0  进入此分支

		if (_selection_changed) {
		// 如果选择器改变过了，那么进入此分支

			// don't publish until selected IDs are valid
			if (_selection.accel_device_id > 0 && _selection.gyro_device_id > 0) {
			// 如果选择器的加速度计设备ID大于0，并且选择器的陀螺仪设备ID大于0 ，那么进入此分支

				// 选择器的时间戳，更新为当前时刻
				_selection.timestamp = hrt_absolute_time();

				// 向外发布选择器
				_sensor_selection_pub.publish(_selection);

				// 选择器的改变标志位，置为false
				_selection_changed = false;
			}

			// 遍历4个IMU，把加速度计和陀螺仪的不一致性清零
			for (int sensor_index = 0; sensor_index < MAX_SENSOR_COUNT; sensor_index++) {
				_accel_diff[sensor_index].zero();
				_gyro_diff[sensor_index].zero();
			}
		}
	}
}

// 这个函数看起来是在检测传感器有没有出现故障，如果出现故障，那么记录故障信息，然后立刻让飞机降落。
// 这个函数并没有计算，获取当前时刻最好的传感器的索引。
bool VotedSensorsUpdate::checkFailover(SensorData &sensor, const char *sensor_name,
				       events::px4::enums::sensor_type_t sensor_type)
{
	// 传感器最后一次故障切换的次数  不等于  投票机制中的故障切换次数
	// _hil是硬件在环仿真，!_hil我估计是关闭了硬件在环仿真，也就是说飞机在实飞。
	if (sensor.last_failover_count != sensor.voter.failover_count() && !_hil_enabled) {

		// 获取投票机制里的故障传感器的状态
		uint32_t flags = sensor.voter.failover_state();

		// 获取投票机制里记录的故障传感器的索引
		int failover_index = sensor.voter.failover_index();

		if (flags == DataValidator::ERROR_FLAG_NO_ERROR) {
			// 如果传感器数据没有故障，那么进入此分支
			if (failover_index != -1) {
				// 如果故障传感器的索引  不等于  -1，那么进入此分支
				// we switched due to a non-critical reason. No need to panic.
				PX4_INFO("%s sensor switch from #%i", sensor_name, failover_index);
			}

		} else {
			// 如果传感器数据有故障，那么进入此分支
			if (failover_index != -1) {

				const hrt_abstime now = hrt_absolute_time();

				if (now - _last_error_message > 3_s) {
					// 当前时刻与上一次出现传感器故障时刻之间的时间相差3秒，进入此分支
					// 下面这行程序是往mavlink传数据吗？
					mavlink_log_emergency(&_mavlink_log_pub, "%s #%i fail: %s%s%s%s%s!\t",
							      sensor_name,
							      failover_index,
							      ((flags & DataValidator::ERROR_FLAG_NO_DATA) ? " OFF" : ""),
							      ((flags & DataValidator::ERROR_FLAG_STALE_DATA) ? " STALE" : ""),
							      ((flags & DataValidator::ERROR_FLAG_TIMEOUT) ? " TIMEOUT" : ""),
							      ((flags & DataValidator::ERROR_FLAG_HIGH_ERRCOUNT) ? " ERR CNT" : ""),
							      ((flags & DataValidator::ERROR_FLAG_HIGH_ERRDENSITY) ? " ERR DNST" : ""));

					// 定义一个变量，往里面写故障来源
					events::px4::enums::sensor_failover_reason_t failover_reason{};

					if (flags & DataValidator::ERROR_FLAG_NO_DATA) { failover_reason = failover_reason | events::px4::enums::sensor_failover_reason_t::no_data; }

					if (flags & DataValidator::ERROR_FLAG_STALE_DATA) { failover_reason = failover_reason | events::px4::enums::sensor_failover_reason_t::stale_data; }

					if (flags & DataValidator::ERROR_FLAG_TIMEOUT) { failover_reason = failover_reason | events::px4::enums::sensor_failover_reason_t::timeout; }

					if (flags & DataValidator::ERROR_FLAG_HIGH_ERRCOUNT) { failover_reason = failover_reason | events::px4::enums::sensor_failover_reason_t::high_error_count; }

					if (flags & DataValidator::ERROR_FLAG_HIGH_ERRDENSITY) { failover_reason = failover_reason | events::px4::enums::sensor_failover_reason_t::high_error_density; }

					/* EVENT
					 * @description
					 * Land immediately and check the system.
					 */
					// 虽然不知道怎么实现的，但是根据注释来看如果出现了故障，那么飞机会立即着陆
					events::send<events::px4::enums::sensor_type_t, uint8_t, events::px4::enums::sensor_failover_reason_t>(
						events::ID("sensor_failover"), events::Log::Emergency, "{1} sensor #{2} failure: {3}", sensor_type, failover_index,
						failover_reason);

					// 把上一时刻的故障时间，更新为当前时间
					_last_error_message = now;
				}

				// reduce priority of failed sensor to the minimum
				// failover_index是指发生了故障切换的传感器的索引。
				// 识别出故障传感器是哪个后，把它对应的优先级置为1。
				// 根据注释，优先级为1的传感器，它的优先级是最低的。
				sensor.priority[failover_index] = 1;
			}
		}

		// 把传感器上一次故障切换的数目，更新为当前故障切换的数目
		sensor.last_failover_count = sensor.voter.failover_count();
		return true;
	}

	return false;
}

void VotedSensorsUpdate::initSensorClass(SensorData &sensor_data, uint8_t sensor_count_max)
{
	bool added = false;
	int max_sensor_index = -1;

	for (unsigned i = 0; i < sensor_count_max; i++) {

		max_sensor_index = i;

		if (!sensor_data.advertised[i] && sensor_data.subscription[i].advertised()) {
			sensor_data.advertised[i] = true;
			sensor_data.priority[i] = DEFAULT_PRIORITY;
			sensor_data.priority_configured[i] = DEFAULT_PRIORITY;

			if (i > 0) {
				/* the first always exists, but for each further sensor, add a new validator */
				if (sensor_data.voter.add_new_validator()) {
					added = true;

				} else {
					PX4_ERR("failed to add validator for sensor %s %i", sensor_data.subscription[i].get_topic()->o_name, i);
				}
			}
		}
	}

	// never decrease the sensor count, as we could end up with mismatching validators
	if (max_sensor_index + 1 > sensor_data.subscription_count) {
		sensor_data.subscription_count = max_sensor_index + 1;
	}

	if (added) {
		// force parameter refresh if anything was added
		parametersUpdate();
	}
}

void VotedSensorsUpdate::printStatus()
{
	PX4_INFO_RAW("selected gyro: %" PRIu32 " (%" PRIu8 ")\n", _selection.gyro_device_id, _gyro.last_best_vote);
	_gyro.voter.print();

	PX4_INFO_RAW("\n");
	PX4_INFO_RAW("selected accel: %" PRIu32 " (%" PRIu8 ")\n", _selection.accel_device_id, _accel.last_best_vote);
	_accel.voter.print();
}

void VotedSensorsUpdate::sensorsPoll(sensor_combined_s &raw)
{
	// 这行代码对raw赋值。运行结果的表现为：raw里被赋值了最好传感器的陀螺仪和加速度计测量值。前者单位是rad/s，后者是m/ss。
	// 值得注意的是，这行代码里有一个最好传感器的投票/选择算法。从网上收集的资料来看，效果相当的一般，所以没什么
	// 需要钻研的必要。
	imuPoll(raw);

	// 从名称上来看，这里在计算加速度计和陀螺仪的不一致性。
	// 看了里面程序，没看懂。它上去先算了个平均值。算完后过了一个一阶低通滤波器。没看出来这与不一致性有什么关系。
	// _accel_diff是不一致性？
	calcAccelInconsistency();
	calcGyroInconsistency();

	// 推测device_id_primar指的是优先使用的加速度和陀螺仪的id。
	// 推测_selection.accel_device_id表示筛选出来的加速度id。
	// 看起来，下面这些程序都是在计算IMU的状态，然后用uORB向外发布
	sensors_status_imu_s status{};
	status.accel_device_id_primary = _selection.accel_device_id;
	status.gyro_device_id_primary = _selection.gyro_device_id;

	static_assert(MAX_SENSOR_COUNT == (sizeof(sensors_status_imu_s::accel_inconsistency_m_s_s) / sizeof(
			sensors_status_imu_s::accel_inconsistency_m_s_s[0])), "check sensors_status_imu accel_inconsistency_m_s_s size");
	static_assert(MAX_SENSOR_COUNT == (sizeof(sensors_status_imu_s::gyro_inconsistency_rad_s) / sizeof(
			sensors_status_imu_s::gyro_inconsistency_rad_s[0])), "check sensors_status_imu accel_inconsistency_m_s_s size");

	for (int i = 0; i < MAX_SENSOR_COUNT; i++) {
		if ((_accel_device_id[i] != 0) && (_accel.priority[i] > 0)) {
			status.accel_device_ids[i] = _accel_device_id[i];
			// 从这里来看，加速度不一致性的单位是m/s^2
			status.accel_inconsistency_m_s_s[i] = _accel_diff[i].norm();
			status.accel_healthy[i] = (_accel.voter.get_sensor_state(i) == DataValidator::ERROR_FLAG_NO_ERROR);
			status.accel_priority[i] = _accel.voter.get_sensor_priority(i);
		}

		if ((_gyro_device_id[i] != 0) && (_gyro.priority[i] > 0)) {
			status.gyro_device_ids[i] = _gyro_device_id[i];
			// 从这里来看，陀螺仪不一致性的单位是rad/s
			status.gyro_inconsistency_rad_s[i] = _gyro_diff[i].norm();
			status.gyro_healthy[i] = (_gyro.voter.get_sensor_state(i) == DataValidator::ERROR_FLAG_NO_ERROR);
			status.gyro_priority[i] = _gyro.voter.get_sensor_priority(i);
		}
	}


	status.timestamp = hrt_absolute_time();
	// 通过uORB向外发布IMU的状态，这里的变量是status
	_sensors_status_imu_pub.publish(status);

	if (_parameter_update) {
		// reset
		_parameter_update = false;
	}
}

void VotedSensorsUpdate::setRelativeTimestamps(sensor_combined_s &raw)
{
	if (_last_accel_timestamp[_accel.last_best_vote]) {
		// 从程序来看，_last_accel_timestamp数组中的某个时间戳，减去，传入数据中的时间戳，
		// 得到了相对时间差。
		// 将这个时间差赋值给raw的加速度相对时间。
		// 推测，这个时间差表征着上一个？当前？ 最好加速度时间与当前获取的传感器数据间的
		// 时间差。
		raw.accelerometer_timestamp_relative = (int32_t)((int64_t)_last_accel_timestamp[_accel.last_best_vote] -
						       (int64_t)raw.timestamp);
	}
}

void VotedSensorsUpdate::calcAccelInconsistency()
{
	// 定义用于存储加速度平均值的变量
	Vector3f accel_mean{};

	// 用于存储当前时刻最新的加速度数据
	Vector3f accel_all[MAX_SENSOR_COUNT] {};

	// 加速度的个数
	uint8_t accel_count = 0;

	// 遍历4个加速度计
	for (int sensor_index = 0; sensor_index < MAX_SENSOR_COUNT; sensor_index++) {
		if ((_accel_device_id[sensor_index] != 0) && (_accel.priority[sensor_index] > 0)) {
		// 当加速度计对应的设备ID不等于0  并且加速度计对应的优先级高于0时，进入此分支

			// 加速度数目增加
			accel_count++;

			// 把imuPoll赋值的最新的三轴加速度数据，赋值给accel_all
			accel_all[sensor_index] = Vector3f{_last_sensor_data[sensor_index].accelerometer_m_s2};

			// 加速度均值里叠加最新的三轴加速度数据
			accel_mean += accel_all[sensor_index];
		}
	} // 遍历4个加速度计结束

	if (accel_count > 0) {
	// 如果加速度数目高于0，进入此分支
		// 加速度均值  除以  加速度数目，计算得到加速度均值
		accel_mean /= accel_count;

		for (int sensor_index = 0; sensor_index < MAX_SENSOR_COUNT; sensor_index++) {
		// 遍历4个加速度计
			if ((_accel_device_id[sensor_index] != 0) && (_accel.priority[sensor_index] > 0)) {
			// 如果加速度计对应的设备ID不等于0，并且加速度计对应的优先级高于0，进入此分支

				// 加速度计的原始测量值  减去  加速度均值，得到残差
				// 对残差作一阶低通滤波，滤波的结果就是加速度的不一致性
				// accel_all实际上被赋值为了，当前时刻最新的三轴加速度测量值
				_accel_diff[sensor_index] = 0.95f * _accel_diff[sensor_index] + 0.05f * (accel_all[sensor_index] - accel_mean);
			}
		}
	}
}

void VotedSensorsUpdate::calcGyroInconsistency()
{
	// 用于存储陀螺仪的平均值
	Vector3f gyro_mean{};

	// 用于存储陀螺仪当前时刻的最新的测量值
	Vector3f gyro_all[MAX_SENSOR_COUNT] {};

	// 陀螺仪的数目
	uint8_t gyro_count = 0;

	// 遍历4个陀螺仪
	for (int sensor_index = 0; sensor_index < MAX_SENSOR_COUNT; sensor_index++) {
		if ((_gyro_device_id[sensor_index] != 0) && (_gyro.priority[sensor_index] > 0)) {
		// 当陀螺仪对应的设备ID不等于0，并且陀螺仪的优先级高于0时，进入此分支

			// 陀螺仪数目加1
			gyro_count++;

			// gyro_all被赋值为，当前时刻最新的陀螺仪数据
			gyro_all[sensor_index] = Vector3f{_last_sensor_data[sensor_index].gyro_rad};

			// 陀螺仪的均值里，叠加gyro_all里存储的陀螺仪测量值
			gyro_mean += gyro_all[sensor_index];
		}
	}

	if (gyro_count > 0) {
	// 如果陀螺仪数目高于0，那么进入此分支

		// 陀螺仪均值，除以，陀螺仪数目，计算得到陀螺仪测量值的均值
		gyro_mean /= gyro_count;

		// 遍历4个陀螺仪
		for (int sensor_index = 0; sensor_index < MAX_SENSOR_COUNT; sensor_index++) {
			if ((_gyro_device_id[sensor_index] != 0) && (_gyro.priority[sensor_index] > 0)) {
			// 如果陀螺仪对应的设备ID不等于0，并且陀螺仪对应的优先级高于0，那么进入此分支

				// 陀螺仪测量值，减去，陀螺仪均值，得到残差
				// 对残差作一阶低通滤波，滤波值就是陀螺仪测量值的不确定性
				_gyro_diff[sensor_index] = 0.95f * _gyro_diff[sensor_index] + 0.05f * (gyro_all[sensor_index] - gyro_mean);
			}
		}
	}
}
