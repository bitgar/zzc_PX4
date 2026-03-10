#include "VehicleAngularVelocity.hpp"

#include <px4_platform_common/log.h>

#include <uORB/topics/vehicle_imu_status.h>

using namespace matrix;

namespace sensors
{

VehicleAngularVelocity::VehicleAngularVelocity() :
	ModuleParams(nullptr),
	ScheduledWorkItem(MODULE_NAME, px4::wq_configurations::rate_ctrl)
{
	_vehicle_angular_acceleration_pub.advertise();
	_vehicle_angular_velocity_pub.advertise();
}

VehicleAngularVelocity::~VehicleAngularVelocity()
{
	Stop();

	perf_free(_cycle_perf);
	perf_free(_filter_reset_perf);
	perf_free(_selection_changed_perf);

#if !defined(CONSTRAINED_FLASH)
	delete[] _dynamic_notch_filter_esc_rpm;
	perf_free(_dynamic_notch_filter_esc_rpm_disable_perf);
	perf_free(_dynamic_notch_filter_esc_rpm_update_perf);

	perf_free(_dynamic_notch_filter_fft_disable_perf);
	perf_free(_dynamic_notch_filter_fft_update_perf);
#endif // CONSTRAINED_FLASH
}

bool VehicleAngularVelocity::Start()
{
	// 更新参数
	// force initial updates
	ParametersUpdate(true);

	// 把传感器选择器的订阅的回调函数注册到节点网络中
	// sensor_selection needed to change the active sensor if the primary stops updating
	if (!_sensor_selection_sub.registerCallback()) {
		PX4_ERR("callback registration failed");
		return false;
	}

	// 如果传感器选择器没有更新成功，那么主动调度VehicleAngularVelocity模块
	if (!SensorSelectionUpdate(true)) {
		ScheduleNow();
	}

	return true;
}

void VehicleAngularVelocity::Stop()
{
	// clear all registered callbacks
	_sensor_sub.unregisterCallback();
	_sensor_fifo_sub.unregisterCallback();
	_sensor_selection_sub.unregisterCallback();

	Deinit();
}

// 从函数名称上看，它的功能时更新采样频率
bool VehicleAngularVelocity::UpdateSampleRate()
{
	// 定义采样频率为非法字符
	float sample_rate_hz = NAN;

	// 定义发布频率为非法字符
	float publish_rate_hz = NAN;

	for (uint8_t i = 0; i < MAX_SENSOR_COUNT; i++) {
	// 遍历4个陀螺仪传感器

		uORB::SubscriptionData<vehicle_imu_status_s> imu_status{ORB_ID(vehicle_imu_status), i};

		if (imu_status.get().gyro_device_id == _selected_sensor_device_id) {
		// IMU状态变量中的陀螺仪设备ID等于选择器陀螺仪设备ID，则进入此分支

			// 采样速率，被赋值为IMU状态中的陀螺仪原始速率
			sample_rate_hz = imu_status.get().gyro_raw_rate_hz;

			// 发布速率，被赋值iii为IMU状态中的陀螺仪速率
			publish_rate_hz = imu_status.get().gyro_rate_hz;

			// 既然已经找到了选择器中的陀螺仪设备ID，那么就在此处跳出遍历循环
			break;
		}
	}

	// 计算传感器更新频率
	// calculate sensor update rate
	if ((sample_rate_hz > 0) && PX4_ISFINITE(sample_rate_hz) && (publish_rate_hz > 0) && PX4_ISFINITE(publish_rate_hz)) {
	// 采样速率大于0  并且  采样速率是有限大的  并且  发布速率大于0  并且  发布速率是有限大的

		// 检查是否采样速率误差高于1%
		// check if sample rate error is greater than 1%
		// 采样速率误差 = （陀螺仪采样速率 - 滤波器采样速率）/陀螺仪采样速率
		const bool sample_rate_changed = (fabsf(sample_rate_hz - _filter_sample_rate_hz) / sample_rate_hz) > 0.01f;

		if (_update_sample_rate || sample_rate_changed
		    || (_filter_sample_rate_hz <= FLT_EPSILON) || !PX4_ISFINITE(_filter_sample_rate_hz)) {
		// 如果更新采样频率存在  或者  采样速率误差高于1%  或者 滤波器采样速率不高于FLT_EPSILON  或者  滤波器采样频率无效，则进入此分支

			PX4_DEBUG("updating sample rate: %.3f Hz -> %.3f Hz", (double)_filter_sample_rate_hz, (double)sample_rate_hz);

			if (sample_rate_changed || !PX4_ISFINITE(_filter_sample_rate_hz)) {
			// 如果采样速率误差高于1%  或者  滤波器采样频率无效
				// 把重置滤波器的标志位置位为true
				_reset_filters = true;
			}

			// 滤波器采样频率，被赋值为陀螺仪的采样频率
			_filter_sample_rate_hz = sample_rate_hz;

			// 更新采样频率标志位置位为false
			_update_sample_rate = false;

			if (_param_imu_gyro_ratemax.get() > 0.f) {
			//如果参数配置中的陀螺仪最大速率高于0，那么进入此分支

				// determine number of sensor samples that will get closest to the desired rate
				// 配置的数据采样时间间隔 = 1e6微秒/配置参数中陀螺仪的最大采样速率
				const float configured_interval_us = 1e6f / _param_imu_gyro_ratemax.get();

				// 数据发布的时间间隔 = 1e6微秒/数据发布频率
				const float publish_interval_us = 1e6f / publish_rate_hz;

				// 采样点数 = 配置的数据采样时间间隔/数据发布的时间间隔
				const uint8_t samples = roundf(configured_interval_us / publish_interval_us);

				if (_fifo_available) {
				// 如果用fifo，那么进入此分支
					// 配置采样点数为samples
					_sensor_fifo_sub.set_required_updates(math::constrain(samples, (uint8_t)1, sensor_gyro_fifo_s::ORB_QUEUE_LENGTH));

				} else {
					// 配置采样点数为samples
					_sensor_sub.set_required_updates(math::constrain(samples, (uint8_t)1, sensor_gyro_s::ORB_QUEUE_LENGTH));
				}

				// publish interval (constrained 100 Hz - 8 kHz)
				_publish_interval_min_us = math::constrain((int)roundf(configured_interval_us - (publish_interval_us * 0.5f)), 125,
							   10000);

			} else {
			// 如果参数配置中的陀螺仪采样频率小于等于0，那么进入此分支
				_sensor_sub.set_required_updates(1);
				_sensor_fifo_sub.set_required_updates(1);
				_publish_interval_min_us = 0;
			}
		}
	}

	return PX4_ISFINITE(_filter_sample_rate_hz) && (_filter_sample_rate_hz > 0);
}

void VehicleAngularVelocity::ResetFilters(const hrt_abstime &time_now_us)
{
	if ((_filter_sample_rate_hz > 0) && PX4_ISFINITE(_filter_sample_rate_hz)) {
	// 如果滤波器采样频率高于0  并且 滤波器采样频率的值是有限的，那么进入此分支

		// 定义没有校正的角速度变量，初始值由函数GetResetAngularVelocity()决定
		const Vector3f angular_velocity_uncalibrated{GetResetAngularVelocity()};

		// 定义没有校正的角加速度变量，初始值由函数GetResetAngularAcceleration()决定
		const Vector3f angular_acceleration_uncalibrated{GetResetAngularAcceleration()};

		for (int axis = 0; axis < 3; axis++) {
		// 遍历陀螺仪的3个轴

			// angular velocity low pass
			// 设置角速度的低通滤波器的采样频率和截至频率。其中，截至频率来自配置参数。
			_lp_filter_velocity[axis].set_cutoff_frequency(_filter_sample_rate_hz, _param_imu_gyro_cutoff.get());
			// 角速度的低通滤波器的初始值，重置为函数伊始的初始值
			_lp_filter_velocity[axis].reset(angular_velocity_uncalibrated(axis));

			// angular velocity notch 0
			// 角速度的片段滤波器0，设置低通滤波器采样频率，配置参数中陀螺仪相关频率与带宽
			_notch_filter0_velocity[axis].setParameters(_filter_sample_rate_hz, _param_imu_gyro_nf0_frq.get(),
					_param_imu_gyro_nf0_bw.get());
			// 重置角速度的片段滤波器0
			_notch_filter0_velocity[axis].reset();

			// angular velocity notch 1
			// 角速度的片段滤波器1，设置低通滤波器采样频率，配置参数中陀螺仪相关频率与带宽
			_notch_filter1_velocity[axis].setParameters(_filter_sample_rate_hz, _param_imu_gyro_nf1_frq.get(),
					_param_imu_gyro_nf1_bw.get());
			// 重置角速度的片段滤波器1
			_notch_filter1_velocity[axis].reset();

			// angular acceleration low pass
			if ((_param_imu_dgyro_cutoff.get() > 0.f)
			    && (_lp_filter_acceleration[axis].setCutoffFreq(_filter_sample_rate_hz, _param_imu_dgyro_cutoff.get()))) {
			// 如果配置参数中dgyro（指代的是陀螺仪的角加速度）的截至频率高于0，并且角加速度的
			// 低通滤波器的截至频率设置成功了，那么进入此分支。
				// 用没有校正的角加速度值，来初始化角加速度的低通滤波器
				_lp_filter_acceleration[axis].reset(angular_acceleration_uncalibrated(axis));

			} else {
				// 如果没有满足上面的条件，那么进入此分支
				// disable filtering
				// 看起来，.setAlpha(1.f)是关掉了角加速度的低通滤波器
				_lp_filter_acceleration[axis].setAlpha(1.f);
			}
		}

		// force reset notch filters on any scale change
		// 更新动态陷波滤波器 电调 转速？
		UpdateDynamicNotchEscRpm(time_now_us, true);
		// 更新动态陷波滤波器FFT
		UpdateDynamicNotchFFT(time_now_us, true);

		_angular_velocity_raw_prev = angular_velocity_uncalibrated;

		_reset_filters = false;
		perf_count(_filter_reset_perf);
	}
}

void VehicleAngularVelocity::SensorBiasUpdate(bool force)
{
	// find corresponding estimated sensor bias
	if (_estimator_selector_status_sub.updated()) {
	// 如果估计器_选择器_状态的订阅器有更新，那么进入此分支

		 // 定义估计器_选择器_状态的变量
		estimator_selector_status_s estimator_selector_status;

		// 把估计器_选择器_状态的订阅器的数据，赋值给上面刚刚定义的变量里
		if (_estimator_selector_status_sub.copy(&estimator_selector_status)) {

			// .primary_instance是个uint8_t类型的量，表征1个实例
			// 推测，是要把_estimator_sensor_bias_sub这个订阅器的订阅来源，更改为estimator_selector_status.primary_instance
			// 所代表的数据来源。
			_estimator_sensor_bias_sub.ChangeInstance(estimator_selector_status.primary_instance);
		}
	}

	// 如果估计器_陀螺仪_bias的订阅器有更新，或者强制要求进入，那么进入下面的分支
	if (_estimator_sensor_bias_sub.updated() || force) {
		estimator_sensor_bias_s bias;

		if (_estimator_sensor_bias_sub.copy(&bias) && (bias.gyro_device_id == _selected_sensor_device_id)) {
		// 把估计器_陀螺仪_bias的订阅器里的数据，赋值给bias，并且bias的陀螺仪设备ID与选择器陀螺仪设备ID相同，
		// 那么进入此分支

			// 把bias中的陀螺仪bias误差，赋值给_bias变量
			_bias = Vector3f{bias.gyro_bias};

		} else {
			//如果不满足上面的判定条件，那么直接把_bias内的值清零
			_bias.zero();
		}
	}
}

bool VehicleAngularVelocity::SensorSelectionUpdate(const hrt_abstime &time_now_us, bool force)
{
	if (_sensor_selection_sub.updated() || (_selected_sensor_device_id == 0) || force) {
	// 如果陀螺仪选择器订阅器更新了  或者  选择的传感器的设备ID为0  或者  强制进入，
	// 那么进入此分支。

		// 往传感器选择器中赋值，赋值内容为订阅器订阅到的数据
		sensor_selection_s sensor_selection{};
		_sensor_selection_sub.copy(&sensor_selection);

		bool selected_device_id_valid = false;

		// 设别ID赋值为传感器选择器订阅到的陀螺仪设备ID
		uint32_t device_id = sensor_selection.gyro_device_id;

		//
		uint32_t device_id_first_valid_imu = 0;

		// use vehicle_imu_status to do basic sensor selection validation
		for (uint8_t i = 0; i < MAX_SENSOR_COUNT; i++) {
		// 遍历4个传感器

			uORB::SubscriptionData<vehicle_imu_status_s> imu_status{ORB_ID(vehicle_imu_status), i};

			if (imu_status.advertised()
			    && (imu_status.get().timestamp != 0) && (time_now_us < imu_status.get().timestamp + 1_s)
			    && (imu_status.get().gyro_device_id != 0)) {
				// vehicle_imu_status gyro valid,
 	 			// 向外公告IMU状态变量  并且  IMU状态变量的时间戳不为0  并且  当前时刻的时间戳<叠加了1秒的IMU状态的时间戳
				// IMU状态的陀螺仪ID不为0

				if ((device_id != 0) && (imu_status.get().gyro_device_id == device_id)) {
				// 设备ID不为0  并且  IMU状态变量中的陀螺仪设备ID等于设备ID，进入此分支

					// 选择器的设备ID有效标志置位为true
					selected_device_id_valid = true;
				}

				// record first valid IMU as a backup option
				if (device_id_first_valid_imu == 0) {
				// IMU中第一个有效的设备ID是0的话，进入此分支

					// IMU中第一个有效的设备ID，被赋值为IMU状态变量中存储的陀螺仪ID
					device_id_first_valid_imu = imu_status.get().gyro_device_id;
				}
			}
		}// 遍历4个传感器的循环结束

		// 感觉这个判定是个bug，没有任何意义
		// if no gyro selected or healthy then use fallback
		if ((device_id == 0) || !selected_device_id_valid) {
			device_id = device_id_first_valid_imu;
		}

		if ((_selected_sensor_device_id != device_id) || force) {
		// 如果选择传感器的设备ID  不等于  设备ID，或者  强制进入，那么进入此分支

			// 当设备ID不为0时，将设备ID的有效性标志置位为true，否则为false
			const bool device_id_valid = (device_id != 0);

			// see if the selected sensor publishes sensor_gyro_fifo
			for (uint8_t i = 0; i < MAX_SENSOR_COUNT; i++) {
			// 遍历4个传感器
				uORB::SubscriptionData<sensor_gyro_fifo_s> sensor_gyro_fifo_sub{ORB_ID(sensor_gyro_fifo), i};

				if (sensor_gyro_fifo_sub.advertised()
				    && (sensor_gyro_fifo_sub.get().timestamp != 0)
				    && (sensor_gyro_fifo_sub.get().device_id != 0)
				    && (time_now_us < sensor_gyro_fifo_sub.get().timestamp + 1_s)) {
				// 公告多输入多输出陀螺仪订阅器  并且  fifo陀螺仪订阅器的时间戳不为0
				// 并且fifo陀螺仪订阅器的设备ID不为0  并且当前时刻小于叠加1秒后的fifo陀螺仪时间戳
				// 进入此分支

					// if no gyro was selected use the first valid sensor_gyro_fifo
					if (!device_id_valid) {
					// 当陀螺仪的设备ID无效时，进入此分支

						// 陀螺仪的设备ID，被赋值为fifo陀螺仪订阅器中设备ID
						device_id = sensor_gyro_fifo_sub.get().device_id;
						PX4_WARN("no gyro selected, using sensor_gyro_fifo:%" PRIu8 " %" PRIu32, i, sensor_gyro_fifo_sub.get().device_id);
					}

					if (sensor_gyro_fifo_sub.get().device_id == device_id) {
					// 如果fifo陀螺仪订阅器中设备ID  等于 设备ID，进入此分支

						if (_sensor_fifo_sub.ChangeInstance(i) && _sensor_fifo_sub.registerCallback()) {
						// fifo陀螺仪订阅器？操作后  并且  fifo陀螺仪订阅器的回调函数注册到节点网络中

							// 把陀螺仪订阅的回调函数从节点网络中摘除
							// 这是为了确保每个模块只会用一个回调函数来操作
							// make sure non-FIFO sub is unregistered
							_sensor_sub.unregisterCallback();

							// 陀螺仪校正变量的设备ID设置为fifo陀螺仪订阅器中的设备ID
							_calibration.set_device_id(sensor_gyro_fifo_sub.get().device_id);

							// 陀螺仪选择器的设备ID设置为fifo陀螺仪订阅器中的设备ID
							_selected_sensor_device_id = sensor_gyro_fifo_sub.get().device_id;

							// 把上一时刻的采样时刻的时间戳清零
							_timestamp_sample_last = 0;

							// 滤波器采样频率为fifo陀螺仪选择器订阅器中存储时间间隔（微秒）的倒数
							_filter_sample_rate_hz = 1.f / (sensor_gyro_fifo_sub.get().dt * 1e-6f);

							// 采样频率的更新标志位置位为true
							_update_sample_rate = true;

							// 滤波器重置标志位置位为false
							_reset_filters = true;

							// 清零陀螺仪的bias误差
							_bias.zero();

							// fifo陀螺仪设备的可用标志置位为true
							_fifo_available = true;

							perf_count(_selection_changed_perf);
							PX4_DEBUG("selecting sensor_gyro_fifo:%" PRIu8 " %" PRIu32, i, _selected_sensor_device_id);
							return true;

						} else {
							PX4_ERR("unable to register callback for sensor_gyro_fifo:%" PRIu8 " %" PRIu32,
								i, sensor_gyro_fifo_sub.get().device_id);
						}
					} // 分支—fifo陀螺仪订阅器中设备ID  等于 设备ID  结束
				} // 多条判定语句  结束
			} // 遍历4个传感器结束

			for (uint8_t i = 0; i < MAX_SENSOR_COUNT; i++) {
			// 遍历4个陀螺仪传感器
				uORB::SubscriptionData<sensor_gyro_s> sensor_gyro_sub{ORB_ID(sensor_gyro), i};

				if (sensor_gyro_sub.advertised()
				    && (sensor_gyro_sub.get().timestamp != 0)
				    && (sensor_gyro_sub.get().device_id != 0)
				    && (time_now_us < sensor_gyro_sub.get().timestamp + 1_s)) {

					// if no gyro was selected use the first valid sensor_gyro
					if (!device_id_valid) {
					// 没有有效的陀螺仪设备，进入此分支

						// 陀螺仪设备ID，被赋值为陀螺仪的设备ID
						device_id = sensor_gyro_sub.get().device_id;
						PX4_WARN("no gyro selected, using sensor_gyro:%" PRIu8 " %" PRIu32, i, sensor_gyro_sub.get().device_id);
					}

					if (sensor_gyro_sub.get().device_id == device_id) {
					// 如果传感器陀螺仪订阅器中设备ID与设备ID相同，那么进入此分支

						if (_sensor_sub.ChangeInstance(i) && _sensor_sub.registerCallback()) {
						// 如果陀螺仪订阅器？  并且  陀螺仪订阅器的回调函数注册成功，那么进入此分支

							// 把fifo陀螺仪的回调函数从节点网络中摘除
							// make sure FIFO sub is unregistered
							_sensor_fifo_sub.unregisterCallback();

							// 陀螺仪校正变量中的设备ID，被赋值为传感器陀螺仪订阅器中的设备ID
							_calibration.set_device_id(sensor_gyro_sub.get().device_id);

							// 选贼器中设备ID，被赋值为传感器陀螺仪订阅器的设备ID
							_selected_sensor_device_id = sensor_gyro_sub.get().device_id;

							// 清零上一时刻的采样时间戳
							_timestamp_sample_last = 0;

							// 滤波器的采样频率设置为非法字符
							_filter_sample_rate_hz = NAN;

							// 采样频率的更新标志位置位为true
							_update_sample_rate = true;

							// 重置滤波器的标志位置位为true
							_reset_filters = true;

							// 偏差重置为0
							_bias.zero();

							// fifo模式置位为false
							_fifo_available = false;

							perf_count(_selection_changed_perf);
							PX4_DEBUG("selecting sensor_gyro:%" PRIu8 " %" PRIu32, i, _selected_sensor_device_id);
							return true;

						} else {
							PX4_ERR("unable to register callback for sensor_gyro:%" PRIu8 " %" PRIu32,
								i, sensor_gyro_sub.get().device_id);
						}
					}
				}
			}

			if (device_id != 0) {
				PX4_ERR("unable to find or subscribe to selected sensor (%" PRIu32 ")", device_id);
			}

			// 选择器传感器设备ID清零
			_selected_sensor_device_id = 0;
		} // 选择器传感器设备ID不等于设备ID  或者 强制进入  结束
	}

	return false;
}

void VehicleAngularVelocity::ParametersUpdate(bool force)
{
	// Check if parameters have changed
	if (_parameter_update_sub.updated() || force) {
		// clear update
		parameter_update_s param_update;
		_parameter_update_sub.copy(&param_update);

		const bool nf0_enabled_prev = (_param_imu_gyro_nf0_frq.get() > 0.f) && (_param_imu_gyro_nf0_bw.get() > 0.f);
		const bool nf1_enabled_prev = (_param_imu_gyro_nf1_frq.get() > 0.f) && (_param_imu_gyro_nf1_bw.get() > 0.f);

		updateParams();

		const bool nf0_enabled = (_param_imu_gyro_nf0_frq.get() > 0.f) && (_param_imu_gyro_nf0_bw.get() > 0.f);
		const bool nf1_enabled = (_param_imu_gyro_nf1_frq.get() > 0.f) && (_param_imu_gyro_nf1_bw.get() > 0.f);

		_calibration.ParametersUpdate();

		// IMU_GYRO_RATEMAX
		if (_param_imu_gyro_ratemax.get() <= 0) {
			const int32_t imu_gyro_ratemax = _param_imu_gyro_ratemax.get();
			_param_imu_gyro_ratemax.reset();
			PX4_WARN("IMU_GYRO_RATEMAX invalid (%" PRId32 "), resetting to default %" PRId32 ")", imu_gyro_ratemax,
				 _param_imu_gyro_ratemax.get());
		}

		// constrain IMU_GYRO_RATEMAX 50-10,000 Hz
		const int32_t imu_gyro_ratemax = constrain(_param_imu_gyro_ratemax.get(), (int32_t)50, (int32_t)10'000);

		if (imu_gyro_ratemax != _param_imu_gyro_ratemax.get()) {
			PX4_WARN("IMU_GYRO_RATEMAX updated %" PRId32 " -> %" PRIu32, _param_imu_gyro_ratemax.get(), imu_gyro_ratemax);
			_param_imu_gyro_ratemax.set(imu_gyro_ratemax);
			_param_imu_gyro_ratemax.commit_no_notification();
		}

		// gyro low pass cutoff frequency changed
		for (auto &lp : _lp_filter_velocity) {
			if (fabsf(lp.get_cutoff_freq() - _param_imu_gyro_cutoff.get()) > 0.01f) {
				_reset_filters = true;
				break;
			}
		}

		// gyro notch filter 0 frequency or bandwidth changed
		for (auto &nf : _notch_filter0_velocity) {
			const bool nf_freq_changed = (fabsf(nf.getNotchFreq() - _param_imu_gyro_nf0_frq.get()) > 0.01f);
			const bool nf_bw_changed   = (fabsf(nf.getBandwidth() - _param_imu_gyro_nf0_bw.get()) > 0.01f);

			if ((nf0_enabled_prev != nf0_enabled) || (nf0_enabled && (nf_freq_changed || nf_bw_changed))) {
				_reset_filters = true;
				break;
			}
		}

		// gyro notch filter 1 frequency or bandwidth changed
		for (auto &nf : _notch_filter1_velocity) {
			const bool nf_freq_changed = (fabsf(nf.getNotchFreq() - _param_imu_gyro_nf1_frq.get()) > 0.01f);
			const bool nf_bw_changed   = (fabsf(nf.getBandwidth() - _param_imu_gyro_nf1_bw.get()) > 0.01f);

			if ((nf1_enabled_prev != nf1_enabled) || (nf1_enabled && (nf_freq_changed || nf_bw_changed))) {
				_reset_filters = true;
				break;
			}
		}

		// gyro derivative low pass cutoff changed
		for (auto &lp : _lp_filter_acceleration) {
			if (fabsf(lp.getCutoffFreq() - _param_imu_dgyro_cutoff.get()) > 0.01f) {
				_reset_filters = true;
				break;
			}
		}

#if !defined(CONSTRAINED_FLASH)

		if (_param_imu_gyro_dnf_en.get() & DynamicNotch::EscRpm) {

			const int32_t esc_rpm_harmonics = math::constrain(_param_imu_gyro_dnf_hmc.get(), (int32_t)1, (int32_t)10);

			if (_dynamic_notch_filter_esc_rpm && (esc_rpm_harmonics != _esc_rpm_harmonics)) {
				delete[] _dynamic_notch_filter_esc_rpm;
				_dynamic_notch_filter_esc_rpm = nullptr;
				_esc_rpm_harmonics = 0;
			}

			if (_dynamic_notch_filter_esc_rpm == nullptr) {

				_dynamic_notch_filter_esc_rpm = new NotchFilterHarmonic[esc_rpm_harmonics];

				if (_dynamic_notch_filter_esc_rpm) {
					_esc_rpm_harmonics = esc_rpm_harmonics;

					if (_dynamic_notch_filter_esc_rpm_disable_perf == nullptr) {
						_dynamic_notch_filter_esc_rpm_disable_perf = perf_alloc(PC_COUNT,
								MODULE_NAME": gyro dynamic notch filter ESC RPM disable");
					}

					if (_dynamic_notch_filter_esc_rpm_update_perf == nullptr) {
						_dynamic_notch_filter_esc_rpm_update_perf = perf_alloc(PC_COUNT,
								MODULE_NAME": gyro dynamic notch filter ESC RPM update");
					}

				} else {
					_esc_rpm_harmonics = 0;

					perf_free(_dynamic_notch_filter_esc_rpm_disable_perf);
					perf_free(_dynamic_notch_filter_esc_rpm_update_perf);

					_dynamic_notch_filter_esc_rpm_disable_perf = nullptr;
					_dynamic_notch_filter_esc_rpm_update_perf = nullptr;
				}
			}

		} else {
			DisableDynamicNotchEscRpm();
		}

		if (_param_imu_gyro_dnf_en.get() & DynamicNotch::FFT) {
			if (_dynamic_notch_filter_fft_disable_perf == nullptr) {
				_dynamic_notch_filter_fft_disable_perf = perf_alloc(PC_COUNT, MODULE_NAME": gyro dynamic notch filter FFT disable");
				_dynamic_notch_filter_fft_update_perf = perf_alloc(PC_COUNT, MODULE_NAME": gyro dynamic notch filter FFT update");
			}

		} else {
			DisableDynamicNotchFFT();
		}

#endif // !CONSTRAINED_FLASH
	}
}

Vector3f VehicleAngularVelocity::GetResetAngularVelocity() const
{
	if (_last_publish != 0) {
		// angular velocity filtering is performed on raw unscaled data
		//  start with last valid vehicle body frame angular velocity and compute equivalent raw data (for current sensor selection)
		Vector3f angular_velocity_uncalibrated{_calibration.Uncorrect(_angular_velocity + _bias)};

		if (PX4_ISFINITE(angular_velocity_uncalibrated(0))
		    && PX4_ISFINITE(angular_velocity_uncalibrated(1))
		    && PX4_ISFINITE(angular_velocity_uncalibrated(2))) {

			return angular_velocity_uncalibrated;
		}
	}

	return Vector3f{0.f, 0.f, 0.f};
}

Vector3f VehicleAngularVelocity::GetResetAngularAcceleration() const
{
	if (_last_publish != 0) {
		// angular acceleration filtering is performed on unscaled angular velocity data
		//  start with last valid vehicle body frame angular acceleration and compute equivalent raw data (for current sensor selection)
		Vector3f angular_acceleration{_calibration.rotation().I() *_angular_acceleration};

		if (PX4_ISFINITE(angular_acceleration(0))
		    && PX4_ISFINITE(angular_acceleration(1))
		    && PX4_ISFINITE(angular_acceleration(2))) {

			return angular_acceleration;
		}
	}

	return Vector3f{0.f, 0.f, 0.f};
}

void VehicleAngularVelocity::DisableDynamicNotchEscRpm()
{
#if !defined(CONSTRAINED_FLASH)

	if (_dynamic_notch_filter_esc_rpm) {
		for (int harmonic = 0; harmonic < _esc_rpm_harmonics; harmonic++) {
			for (int axis = 0; axis < 3; axis++) {
				for (int esc = 0; esc < MAX_NUM_ESCS; esc++) {
					_dynamic_notch_filter_esc_rpm[harmonic][axis][esc].disable();
					_esc_available.set(esc, false);
					perf_count(_dynamic_notch_filter_esc_rpm_disable_perf);
				}
			}
		}
	}

#endif // !CONSTRAINED_FLASH
}

void VehicleAngularVelocity::DisableDynamicNotchFFT()
{
#if !defined(CONSTRAINED_FLASH)

	if (_dynamic_notch_fft_available) {
		for (int axis = 0; axis < 3; axis++) {
			for (int peak = 0; peak < MAX_NUM_FFT_PEAKS; peak++) {
				_dynamic_notch_filter_fft[axis][peak].disable();
				perf_count(_dynamic_notch_filter_fft_disable_perf);
			}
		}

		_dynamic_notch_fft_available = false;
	}

#endif // !CONSTRAINED_FLASH
}

void VehicleAngularVelocity::UpdateDynamicNotchEscRpm(const hrt_abstime &time_now_us, bool force)
{
#if !defined(CONSTRAINED_FLASH)
	const bool enabled = _dynamic_notch_filter_esc_rpm && (_param_imu_gyro_dnf_en.get() & DynamicNotch::EscRpm);

	if (enabled && (_esc_status_sub.updated() || force)) {

		esc_status_s esc_status;

		if (_esc_status_sub.copy(&esc_status) && (time_now_us < esc_status.timestamp + DYNAMIC_NOTCH_FITLER_TIMEOUT)) {

			static constexpr float FREQ_MIN = 10.f; // TODO: configurable

			for (size_t esc = 0; esc < math::min(esc_status.esc_count, (uint8_t)MAX_NUM_ESCS); esc++) {
				const esc_report_s &esc_report = esc_status.esc[esc];

				// only update if ESC RPM range seems valid
				if ((esc_report.esc_rpm != 0) && (time_now_us < esc_report.timestamp + DYNAMIC_NOTCH_FITLER_TIMEOUT)) {

					bool esc_enabled = false;
					bool update = force || !_esc_available[esc]; // force parameter update or notch was previously disabled

					const float esc_hz = abs(esc_report.esc_rpm) / 60.f;

					for (int harmonic = 0; harmonic < _esc_rpm_harmonics; harmonic++) {
						const float frequency_hz = esc_hz * (harmonic + 1);

						// for each ESC harmonic determine if enabled/disabled from first notch (x axis)
						auto &nfx = _dynamic_notch_filter_esc_rpm[harmonic][0][esc];

						if (frequency_hz > FREQ_MIN) {
							// update filter parameters if frequency changed or forced
							if (update || !nfx.initialized() || (fabsf(nfx.getNotchFreq() - frequency_hz) > 0.1f)) {
								for (int axis = 0; axis < 3; axis++) {
									auto &nf = _dynamic_notch_filter_esc_rpm[harmonic][axis][esc];
									nf.setParameters(_filter_sample_rate_hz, frequency_hz, _param_imu_gyro_dnf_bw.get());
									perf_count(_dynamic_notch_filter_esc_rpm_update_perf);
								}
							}

							esc_enabled = true;

						} else {
							// disable these notch filters (if they aren't already)
							if (nfx.getNotchFreq() > 0.f) {
								for (int axis = 0; axis < 3; axis++) {
									auto &nf = _dynamic_notch_filter_esc_rpm[harmonic][axis][esc];
									nf.disable();
									perf_count(_dynamic_notch_filter_esc_rpm_disable_perf);
								}
							}
						}
					}

					if (esc_enabled) {
						_esc_available.set(esc, true);
						_last_esc_rpm_notch_update[esc] = esc_report.timestamp;

					} else {
						_esc_available.set(esc, false);
					}
				}
			}
		}

		// check ESC feedback timeout
		for (size_t esc = 0; esc < MAX_NUM_ESCS; esc++) {
			if (_esc_available[esc] && (time_now_us > _last_esc_rpm_notch_update[esc] + DYNAMIC_NOTCH_FITLER_TIMEOUT)) {

				_esc_available.set(esc, false);

				for (int harmonic = 0; harmonic < _esc_rpm_harmonics; harmonic++) {
					for (int axis = 0; axis < 3; axis++) {
						_dynamic_notch_filter_esc_rpm[harmonic][axis][esc].disable();
						perf_count(_dynamic_notch_filter_esc_rpm_disable_perf);
					}
				}
			}
		}
	}

#endif // !CONSTRAINED_FLASH
}

void VehicleAngularVelocity::UpdateDynamicNotchFFT(const hrt_abstime &time_now_us, bool force)
{
#if !defined(CONSTRAINED_FLASH)
	const bool enabled = _param_imu_gyro_dnf_en.get() & DynamicNotch::FFT;

	if (enabled && (_sensor_gyro_fft_sub.updated() || force)) {

		if (!_dynamic_notch_fft_available) {
			// force update filters if previously disabled
			force = true;
		}

		sensor_gyro_fft_s sensor_gyro_fft;

		if (_sensor_gyro_fft_sub.copy(&sensor_gyro_fft)
		    && (sensor_gyro_fft.device_id == _selected_sensor_device_id)
		    && (time_now_us < sensor_gyro_fft.timestamp + DYNAMIC_NOTCH_FITLER_TIMEOUT)
		    && ((fabsf(sensor_gyro_fft.sensor_sample_rate_hz - _filter_sample_rate_hz) / _filter_sample_rate_hz) < 0.02f)) {

			static constexpr float peak_freq_min = 10.f; // lower bound TODO: configurable?

			const float bandwidth = math::constrain(sensor_gyro_fft.resolution_hz, 8.f, 30.f); // TODO: base on numerical limits?

			float *peak_frequencies[] {sensor_gyro_fft.peak_frequencies_x, sensor_gyro_fft.peak_frequencies_y, sensor_gyro_fft.peak_frequencies_z};

			for (int axis = 0; axis < 3; axis++) {
				for (int peak = 0; peak < MAX_NUM_FFT_PEAKS; peak++) {

					const float peak_freq = peak_frequencies[axis][peak];

					auto &nf = _dynamic_notch_filter_fft[axis][peak];

					if (peak_freq > peak_freq_min) {
						// update filter parameters if frequency changed or forced
						if (force || !nf.initialized() || (fabsf(nf.getNotchFreq() - peak_freq) > 0.1f)) {
							nf.setParameters(_filter_sample_rate_hz, peak_freq, bandwidth);
							perf_count(_dynamic_notch_filter_fft_update_perf);
						}

						_dynamic_notch_fft_available = true;

					} else {
						// disable this notch filter (if it isn't already)
						if (nf.getNotchFreq() > 0.f) {
							nf.disable();
							perf_count(_dynamic_notch_filter_fft_disable_perf);
						}
					}
				}
			}

		} else {
			DisableDynamicNotchFFT();
		}
	}

#endif // !CONSTRAINED_FLASH
}

float VehicleAngularVelocity::FilterAngularVelocity(int axis, float data[], int N)
{
#if !defined(CONSTRAINED_FLASH)

	// Apply dynamic notch filter from ESC RPM
	if (_dynamic_notch_filter_esc_rpm) {
		for (int esc = 0; esc < MAX_NUM_ESCS; esc++) {
			if (_esc_available[esc]) {
				for (int harmonic = 0; harmonic < _esc_rpm_harmonics; harmonic++) {
					_dynamic_notch_filter_esc_rpm[harmonic][axis][esc].applyArray(data, N);
				}
			}
		}
	}

	// Apply dynamic notch filter from FFT
	if (_dynamic_notch_fft_available) {
		for (int peak = MAX_NUM_FFT_PEAKS - 1; peak >= 0; peak--) {
			if (_dynamic_notch_filter_fft[axis][peak].getNotchFreq() > 0.f) {
				_dynamic_notch_filter_fft[axis][peak].applyArray(data, N);
			}
		}
	}

#endif // !CONSTRAINED_FLASH

	// 应用通用的陷波滤波器0
	// Apply general notch filter 0 (IMU_GYRO_NF0_FRQ)
	if (_notch_filter0_velocity[axis].getNotchFreq() > 0.f) {
		_notch_filter0_velocity[axis].applyArray(data, N);
	}

	// 应用通用的陷波滤波器1
	// Apply general notch filter 1 (IMU_GYRO_NF1_FRQ)
	if (_notch_filter1_velocity[axis].getNotchFreq() > 0.f) {
		_notch_filter1_velocity[axis].applyArray(data, N);
	}

	// 应用通用的低通滤波器
	// Apply general low-pass filter (IMU_GYRO_CUTOFF)
	_lp_filter_velocity[axis].applyArray(data, N);

	// return last filtered sample
	return data[N - 1];
}

float VehicleAngularVelocity::FilterAngularAcceleration(int axis, float inverse_dt_s, float data[], int N)
{
	// angular acceleration: Differentiate & apply specific angular acceleration (D-term) low-pass (IMU_DGYRO_CUTOFF)
	float angular_acceleration_filtered = 0.f;

	for (int n = 0; n < N; n++) {
		const float angular_acceleration = (data[n] - _angular_velocity_raw_prev(axis)) * inverse_dt_s;
		angular_acceleration_filtered = _lp_filter_acceleration[axis].update(angular_acceleration);
		_angular_velocity_raw_prev(axis) = data[n];
	}

	return angular_acceleration_filtered;
}

void VehicleAngularVelocity::Run()
{
	perf_begin(_cycle_perf);

	// backup schedule
	ScheduleDelayed(10_ms);

	const hrt_abstime time_now_us = hrt_absolute_time();

	// 更新陀螺仪选择器？
	// update corrections first to set _selected_sensor
	const bool selection_updated = SensorSelectionUpdate(time_now_us);

	// 选择器更新完毕  或者  采样频率更新完毕，
	// 进入下面的分支。
	if (selection_updated || _update_sample_rate) {
		// 更新采样频率
		if (!UpdateSampleRate()) {
			// sensor sample rate required to run
			perf_end(_cycle_perf);
			return;
		}
	}

	// 更新参数
	ParametersUpdate();

	// 调用传感器的校正算法
	_calibration.SensorCorrectionsUpdate(selection_updated);

	// 更新传感器的bias误差
	SensorBiasUpdate(selection_updated);

	// 如果需要重置滤波器的标志位为true，那么进入下面的分支
	if (_reset_filters) {
		// 重置滤波器
		ResetFilters(time_now_us);

		if (_reset_filters) {
			// not safe to run until filters configured
			perf_end(_cycle_perf);
			return;
		}
	}

	UpdateDynamicNotchEscRpm(time_now_us);
	UpdateDynamicNotchFFT(time_now_us);

	// 如果用fifo来采集陀螺仪数据，那么进入下面的分支
	if (_fifo_available) {
		// process all outstanding fifo messages
		sensor_gyro_fifo_s sensor_fifo_data;

		while (_sensor_fifo_sub.update(&sensor_fifo_data)) {
		// 先把fifo订阅器中的数据拷贝到sensor_fifo_data中

			const float inverse_dt_s = 1e6f / sensor_fifo_data.dt;

			// 获取fifo数据采样点数
			const int N = sensor_fifo_data.samples;

			// fifo中的数据个数 = fifo的x轴数据的数组的大小 / 单个数据的大小
			static constexpr int FIFO_SIZE_MAX = sizeof(sensor_fifo_data.x) / sizeof(sensor_fifo_data.x[0]);

			// 判断fifo数据是否有效
			if ((sensor_fifo_data.dt > 0) && (N > 0) && (N <= FIFO_SIZE_MAX)) {
				// 定义没有经过校正的角速率变量
				Vector3f angular_velocity_uncalibrated;

				// 定义没有经过校正的角加速度数据
				Vector3f angular_acceleration_uncalibrated;

				// 把fifo中的三轴数据全部赋值到数组中
				int16_t *raw_data_array[] {sensor_fifo_data.x, sensor_fifo_data.y, sensor_fifo_data.z};

				for (int axis = 0; axis < 3; axis++) {
					// copy raw int16 sensor samples to float array for filtering
					float data[FIFO_SIZE_MAX];

					for (int n = 0; n < N; n++) {
						data[n] = sensor_fifo_data.scale * raw_data_array[axis][n];
					}

					// save last filtered sample
					// 获取没有经过校正的角速度数据（但是经过了低通滤波）
					angular_velocity_uncalibrated(axis) = FilterAngularVelocity(axis, data, N);

					// 获取没有经过校正的角加速度数据（但是经过了低通滤波）
					angular_acceleration_uncalibrated(axis) = FilterAngularAcceleration(axis, inverse_dt_s, data, N);
				}

				// Publish
				if (!_sensor_fifo_sub.updated()) {
				// 如果fifo订阅器没有新数据更新，那么进入此分支

					// 把fifo数据的采样时刻时间戳，没有经过校正的角速率，没有经过校正的角加速度作为参数传入
					// CalibrateAndPublish函数，向外发布数据。
					if (CalibrateAndPublish(sensor_fifo_data.timestamp_sample,
								angular_velocity_uncalibrated, angular_acceleration_uncalibrated)) {

						perf_end(_cycle_perf);
						return;
					}
				}
			}
		}

	} else {
	// 用陀螺仪订阅器来采集陀螺仪数据，进入此分支
		// process all outstanding messages
		sensor_gyro_s sensor_data;

		while (_sensor_sub.update(&sensor_data)) {
		// 用陀螺仪订阅器向sensor_data中写入最新的陀螺仪数据

			if (PX4_ISFINITE(sensor_data.x) && PX4_ISFINITE(sensor_data.y) && PX4_ISFINITE(sensor_data.z)) {

				if (_timestamp_sample_last == 0 || (sensor_data.timestamp_sample <= _timestamp_sample_last)) {
				// 如果上一时刻的采样时刻为0  或者  陀螺仪数据的采样时刻小于等于上一时刻的采样时刻，那么进入此分支

					// 上一时刻的采样时刻，更新为陀螺仪数据的采样时刻 - 滤波采样频率的倒数
					_timestamp_sample_last = sensor_data.timestamp_sample - 1e6f / _filter_sample_rate_hz;
				}

				const float inverse_dt_s = 1.f / math::constrain(((sensor_data.timestamp_sample - _timestamp_sample_last) * 1e-6f),
							   0.00002f, 0.02f);

				// 上一时刻采样时刻，更新为当前陀螺仪数据的采样时刻
				_timestamp_sample_last = sensor_data.timestamp_sample;

				// 定义没有经过校正的角速率变量
				Vector3f angular_velocity_uncalibrated;

				// 定义没有经过校正的角加速度变量
				Vector3f angular_acceleration_uncalibrated;

				// 定义陀螺仪原始数据数组，并用陀螺仪三轴数据填充
				float raw_data_array[] {sensor_data.x, sensor_data.y, sensor_data.z};

				// 遍历3轴
				for (int axis = 0; axis < 3; axis++) {
					// copy sensor sample to float array for filtering
					float data[1] {raw_data_array[axis]};

					// save last filtered sample
					// 获取没有经过校正的角速度变量（但是经过滤波处理）
					angular_velocity_uncalibrated(axis) = FilterAngularVelocity(axis, data);

					// 获取没有经过校正的角加速度变量（但是经过滤波处理）
					angular_acceleration_uncalibrated(axis) = FilterAngularAcceleration(axis, inverse_dt_s, data);
				}

				// Publish
				if (!_sensor_sub.updated()) {
				// 当陀螺仪订阅器没有更新时，进入此分支

					// 把陀螺仪数据的采样时刻，没有经过校正的角速度数据，没有经过校正的角加速度数据作为参数传入
					// CalibrateAndPublish，往外发布数据。
					if (CalibrateAndPublish(sensor_data.timestamp_sample,
								angular_velocity_uncalibrated, angular_acceleration_uncalibrated)) {

						perf_end(_cycle_perf);
						return;
					}
				}
			}
		}
	}

	// 当出现超时问题时，再次进行陀螺仪选择器的更新
	// force reselection on timeout
	if (time_now_us > _last_publish + 500_ms) {
		SensorSelectionUpdate(true);
	}

	perf_end(_cycle_perf);
}

bool VehicleAngularVelocity::CalibrateAndPublish(const hrt_abstime &timestamp_sample,
		const Vector3f &angular_velocity_uncalibrated, const Vector3f &angular_acceleration_uncalibrated)
{
	if (timestamp_sample >= _last_publish + _publish_interval_min_us) {
	// 只有在当前时间戳 大于或等于 上一时刻+发布时间间隔后，才会进入此分支。这也是一种控制发布数据的频率的方法。
	// timestamp_sample是当前要发布的数据，的采样时刻的时间戳
	// _last_publish是上一时刻发布的数据，的采样时刻的时间戳
	// 采样时刻的时间戳，我估计是传感器吐数据时刻的时间戳
	// 发布数据的时候，还有一个时间戳，就是发布的瞬间对应的时间戳。
	// 所以，时间戳有2个。一个是采集数据的时刻的时间戳，另一个是发布数据的时刻的时间戳。

		// Publish vehicle_angular_acceleration
		vehicle_angular_acceleration_s v_angular_acceleration;

		// 待发布数据的采样时刻时间戳，更新为输入的时间戳
		v_angular_acceleration.timestamp_sample = timestamp_sample;

		// Angular acceleration: rotate sensor frame to board, scale raw data to SI, apply any additional configured rotation
		// 把陀螺仪加速度从传感器坐标系，旋转到飞控板坐标系
		_angular_acceleration = _calibration.rotation() * angular_acceleration_uncalibrated;
		// 把旋转后得到的角加速度，传递给待发布的变量
		_angular_acceleration.copyTo(v_angular_acceleration.xyz);

		// 待发布的变量的时间戳，更新为当前时刻的时间戳
		v_angular_acceleration.timestamp = hrt_absolute_time();
		// 把角加速度数据发布出去
		_vehicle_angular_acceleration_pub.publish(v_angular_acceleration);


		// Publish vehicle_angular_velocity
		vehicle_angular_velocity_s v_angular_velocity;
		// 把角速度的采样时刻时间戳，更新为输入的采样时间戳
		v_angular_velocity.timestamp_sample = timestamp_sample;

		// Angular velocity: rotate sensor frame to board, scale raw data to SI, apply calibration, and remove in-run estimated bias
		// 把陀螺仪角速度，从传感器坐标系旋转到飞控板坐标系。
		// 此外，还扣除了bias误差。
		_angular_velocity = _calibration.Correct(angular_velocity_uncalibrated) - _bias;
		// 把角速度数据，传递给待发布的变量
		_angular_velocity.copyTo(v_angular_velocity.xyz);

		// 待发布的角速度变量的时间戳，更新为当前时刻的时间戳
		v_angular_velocity.timestamp = hrt_absolute_time();
		// 往外发布角速度数据
		_vehicle_angular_velocity_pub.publish(v_angular_velocity);


		// shift last publish time forward, but don't let it get further behind than the interval
		// 最后一次发布数据的时间戳  =   传入的采样时刻时间戳
		// 但是这个时间戳经过了限幅处理
		_last_publish = math::constrain(_last_publish + _publish_interval_min_us,
						timestamp_sample - _publish_interval_min_us, timestamp_sample);

		return true;
	}

	return false;
}

void VehicleAngularVelocity::PrintStatus()
{
	PX4_INFO_RAW("[vehicle_angular_velocity] selected sensor: %" PRIu32
		     ", rate: %.1f Hz %s, estimated bias: [%.5f %.5f %.5f]\n",
		     _calibration.device_id(), (double)_filter_sample_rate_hz, _fifo_available ? "FIFO" : "",
		     (double)_bias(0), (double)_bias(1), (double)_bias(2));

	_calibration.PrintStatus();

	perf_print_counter(_cycle_perf);
	perf_print_counter(_filter_reset_perf);
	perf_print_counter(_selection_changed_perf);
#if !defined(CONSTRAINED_FLASH)
	perf_print_counter(_dynamic_notch_filter_esc_rpm_disable_perf);
	perf_print_counter(_dynamic_notch_filter_esc_rpm_update_perf);

	perf_print_counter(_dynamic_notch_filter_fft_disable_perf);
	perf_print_counter(_dynamic_notch_filter_fft_update_perf);
#endif // CONSTRAINED_FLASH
}

} // namespace sensors
