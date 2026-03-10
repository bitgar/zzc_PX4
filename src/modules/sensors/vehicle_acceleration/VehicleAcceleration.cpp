#include "VehicleAcceleration.hpp"

#include <px4_platform_common/log.h>

#include <uORB/topics/vehicle_imu_status.h>

using namespace matrix;

namespace sensors
{

VehicleAcceleration::VehicleAcceleration() :
	ModuleParams(nullptr),
	ScheduledWorkItem(MODULE_NAME, px4::wq_configurations::nav_and_controllers)
{
	_vehicle_acceleration_pub.advertise();

	CheckAndUpdateFilters();
}

VehicleAcceleration::~VehicleAcceleration()
{
	Stop();
}

bool VehicleAcceleration::Start()
{
	// force initial updates
	ParametersUpdate(true);

	// 把_sensor_selection_sub的模块的回调函数注册到节点网络中，也就是把
	// 它所在的VehicleAcceleration模块加入WorkQueue中参与调度。
	// sensor_selection needed to change the active sensor if the primary stops updating
	if (!_sensor_selection_sub.registerCallback()) {
		PX4_ERR("callback registration failed");
		return false;
	}

	// 解读1
	// 如果SensorSelectionUpdate没执行成功，才会注册_sensor_sub。
	// 我感觉，每个模块应该只会注册一个回调函数。另一个是用来作备份的。

	// 解读2
	// SensorSelectionUpdate内会对_sensor_sub进行注册。如果注册失败了，那么
	// 进入下面的分支，强制注册_sensor_sub。
	if (!SensorSelectionUpdate(true)) {
		_sensor_sub.registerCallback();
	}

	return true;
}

void VehicleAcceleration::Stop()
{
	// clear all registered callbacks
	_sensor_sub.unregisterCallback();
	_sensor_selection_sub.unregisterCallback();

	Deinit();
}

void VehicleAcceleration::CheckAndUpdateFilters()
{
	bool sample_rate_changed = false;

	// 遍历4个加速度计
	// get sample rate from vehicle_imu_status publication
	for (uint8_t i = 0; i < MAX_SENSOR_COUNT; i++) {
		uORB::SubscriptionData<vehicle_imu_status_s> imu_status{ORB_ID(vehicle_imu_status), i};

		// 获取加速度计的频率。问题是，这个频率是谁赋值的？
		const float sample_rate_hz = imu_status.get().accel_rate_hz;

		if (imu_status.advertised() && (imu_status.get().timestamp != 0)
		    && (imu_status.get().accel_device_id != 0) && (imu_status.get().accel_device_id == _calibration.device_id())
		    && PX4_ISFINITE(sample_rate_hz) && (sample_rate_hz > 0)) {

			// check if sample rate error is greater than 1%
			if (!PX4_ISFINITE(_filter_sample_rate) || (fabsf(sample_rate_hz - _filter_sample_rate) / _filter_sample_rate) > 0.01f) {
				PX4_DEBUG("sample rate changed: %.3f Hz -> %.3f Hz", (double)_filter_sample_rate, (double)sample_rate_hz);
				_filter_sample_rate = sample_rate_hz;
				sample_rate_changed = true;

				// determine number of sensor samples that will get closest to the desired rate
				if (_param_imu_integ_rate.get() > 0) {
					const float configured_interval_us = 1e6f / _param_imu_integ_rate.get();

					// 采样时间间隔 = 1e6us/采样频率
					const float sample_interval_avg = 1e6f / sample_rate_hz;

					// 采样数目 = 配置时间间隔/采样时间间隔
					// 此外，还加了限幅。
					const uint8_t samples = math::constrain(roundf(configured_interval_us / sample_interval_avg), 1.f,
										(float)sensor_accel_s::ORB_QUEUE_LENGTH);

					_sensor_sub.set_required_updates(samples);

				} else {
					_sensor_sub.set_required_updates(1);
				} // 参数  IMU积分速率判定  结束

				break;
			} // 检查采样速率误差是否高于1%  结束
		}
	}

	// update software low pass filters
	if (sample_rate_changed || (fabsf(_lp_filter.get_cutoff_freq() - _param_imu_accel_cutoff.get()) > 0.1f)) {
	// 采样频率发生变化  或者 低通滤波器的截至频率-参数中IMU的加速度截至频率  大于 0.1，进入此分支

		// 不想看了，但是总之是在设置低通滤波器的截至频率
		_lp_filter.set_cutoff_frequency(_filter_sample_rate, _param_imu_accel_cutoff.get());
		_lp_filter.reset(_acceleration_prev);
	}
}

void VehicleAcceleration::SensorBiasUpdate(bool force)
{
	// find corresponding estimated sensor bias
	if (_estimator_selector_status_sub.updated()) {
		estimator_selector_status_s estimator_selector_status;

		if (_estimator_selector_status_sub.copy(&estimator_selector_status)) {
			_estimator_sensor_bias_sub.ChangeInstance(estimator_selector_status.primary_instance);
		}
	}

	if (_estimator_sensor_bias_sub.updated() || force) {
		estimator_sensor_bias_s bias;

		if (_estimator_sensor_bias_sub.copy(&bias)) {
			if (bias.accel_device_id == _calibration.device_id()) {
				_bias = Vector3f{bias.accel_bias};

			} else {
				_bias.zero();
			}
		}
	}
}

bool VehicleAcceleration::SensorSelectionUpdate(bool force)
{
	if (_sensor_selection_sub.updated() || (_calibration.device_id() == 0) || force) {
	// 当传感器选择器更新，或者校正器的设备ID为0，或者强制进入的时候，进入此分支
		// 把选择器信息赋值给sensor_selection
		sensor_selection_s sensor_selection{};
		_sensor_selection_sub.copy(&sensor_selection);

		if ((sensor_selection.accel_device_id != 0) && (_calibration.device_id() != sensor_selection.accel_device_id)) {
		// 当传感器选择器中的加速度计的ID不为0（有效），并且校正器的设备ID不等于传感器选择器中的加速度计设备ID时，进入此分支
			for (uint8_t i = 0; i < MAX_SENSOR_COUNT; i++) {
			// 遍历4个加速度计
				uORB::SubscriptionData<sensor_accel_s> sensor_accel_sub{ORB_ID(sensor_accel), i};

				const uint32_t device_id = sensor_accel_sub.get().device_id;

				if (sensor_accel_sub.advertised() && (sensor_accel_sub.get().timestamp != 0)
				    && (device_id != 0) && (device_id == sensor_selection.accel_device_id)) {
				// 寻找4个加速度计中的，与选择器中的加速度计相符合的加速度计

					if (_sensor_sub.ChangeInstance(i) && _sensor_sub.registerCallback()) {
					// 改变订阅的加速度计对象（改成当前最好的加速度计），并且把ORB为sensor_accel的
					// 对象_sensor_sub的回调函数call注册到节点网络中。
						PX4_DEBUG("selected sensor changed %" PRIu32 " -> %" PRIu32 "", _calibration.device_id(), device_id);

						// 清空bias误差（因为换了新的加速度计）
						// clear bias and corrections
						_bias.zero();

						// 把校正器中的设备ID更新为当前最好加速度计的设备ID（因为换了新的加速度计）
						_calibration.set_device_id(device_id);

						// 检查并更新滤波器
						CheckAndUpdateFilters();

						// 找到当前最好的加速度计后，直接退出，并返回true
						return true;
					}
				}
			}

			// 遍历所有加速度计后，未找到最好的加速度计，则把校正器中的设备ID设置为0
			PX4_ERR("unable to find or subscribe to selected sensor (%" PRIu32 ")", sensor_selection.accel_device_id);
			_calibration.set_device_id(0);
		}
	}

	// 没找到当前最好的加速度计，退出，返回false
	return false;
}

void VehicleAcceleration::ParametersUpdate(bool force)
{
	// Check if parameters have changed
	if (_parameter_update_sub.updated() || force) {
		// clear update
		parameter_update_s param_update;
		_parameter_update_sub.copy(&param_update);

		updateParams();

		_calibration.ParametersUpdate();

		CheckAndUpdateFilters();
	}
}

void VehicleAcceleration::Run()
{
	// backup schedule
	ScheduleDelayed(10_ms);

	// update corrections first to set _selected_sensor
	bool selection_updated = SensorSelectionUpdate();

	_calibration.SensorCorrectionsUpdate(selection_updated);
	SensorBiasUpdate(selection_updated);
	ParametersUpdate();

	// require valid sensor sample rate to run
	if (!PX4_ISFINITE(_filter_sample_rate)) {
		CheckAndUpdateFilters();

		if (!PX4_ISFINITE(_filter_sample_rate)) {
			return;
		}
	}

	// process all outstanding messages
	sensor_accel_s sensor_data;

	// 把MPU6000的加速度数据，赋值给sensor_data
	while (_sensor_sub.update(&sensor_data)) {
		// 把sensor_data中的加速度测量值，赋值给accel_raw
		const Vector3f accel_raw{sensor_data.x, sensor_data.y, sensor_data.z};

		if (math::isFinite(accel_raw)) {
		// 判定加速度是有限的，进入此分支

			// Apply calibration and filter
			//  - calibration offsets, scale factors, and thermal scale (if available)
			//  - estimated in run bias (if available)
			//  - biquad low-pass filter 双四边形低通滤波器

			// 校正原始加速度，然后扣除EKF2估计出来的偏差
			const Vector3f accel_corrected = _calibration.Correct(accel_raw) - _bias;

			// 将修正后的加速度测量值作低通滤波处理
			const Vector3f accel_filtered = _lp_filter.apply(accel_corrected);

			// 上一时刻的加速度测量值，更新为修正后的加速度（没有经过低通滤波）
			_acceleration_prev = accel_corrected;

			// publish once all new samples are processed
			if (!_sensor_sub.updated()) {
			// 没有订阅加速度数据的时候，进入此分支

				// Publish vehicle_acceleration
				// 定义一个待发布的加速度数据v_acceleration
				vehicle_acceleration_s v_acceleration;

				// v_acceleration的采样时间戳，更新为加速度计采样时刻的时间戳
				v_acceleration.timestamp_sample = sensor_data.timestamp_sample;

				// 把低通滤波处理后的加速度，赋值给v_acceleration
				accel_filtered.copyTo(v_acceleration.xyz);

				// v_acceleration的时间戳，更新为当前时刻，即发布时刻的时间戳
				v_acceleration.timestamp = hrt_absolute_time();

				// 向外发布加速度数据，即v_acceleration
				_vehicle_acceleration_pub.publish(v_acceleration);

				return;
			}
		}
	}
}

void VehicleAcceleration::PrintStatus()
{
	PX4_INFO_RAW("[vehicle_acceleration] selected sensor: %" PRIu32 ", rate: %.1f Hz, estimated bias: [%.4f %.4f %.4f]\n",
		     _calibration.device_id(), (double)_filter_sample_rate,
		     (double)_bias(0), (double)_bias(1), (double)_bias(2));

	_calibration.PrintStatus();
}

} // namespace sensors
