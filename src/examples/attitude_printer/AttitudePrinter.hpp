#pragma once

#include <px4_platform_common/defines.h>//px4常用定义
#include <px4_platform_common/module.h>//提供ModuleBase<T>
#include <px4_platform_common/module_params.h>//提供ModuleParams
#include <px4_platform_common/posix.h>//提供跨平台的系统接口
#include <px4_platform_common/px4_work_queue/ScheduledWorkItem.hpp>//提供 px4::ScheduledWorkItem
#include <drivers/drv_hrt.h>//提供高精度定时接口
#include <lib/perf/perf_counter.h>//提供性能计数器
#include <px4_platform_common/atomic.h>//提供原子操作

#include <uORB/Publication.hpp>//发布话题
#include <uORB/Subscription.hpp>//订阅话题
#include <uORB/SubscriptionCallback.hpp>//话题更新时，调用回调函数
//Publications
#include <uORB/topics/attitude_euler.h>//发布attitude_euler话题：欧拉角姿态信息
//Subscriptions
#include <uORB/topics/parameter_update.h>//订阅parameter_update话题，获取参数更新信息
#include <uORB/topics/sensor_accel.h>//订阅sensor_accel话题，获取加速度计数据
#include <uORB/topics/vehicle_status.h>//订阅vehicle_status话题，获取飞行器状态信息
#include <uORB/topics/vehicle_attitude.h>//订阅vehicle_attitude话题，获取飞行器姿态信息


using namespace time_literals;

class AttitudePrinter : public ModuleBase<AttitudePrinter>, public ModuleParams, public px4::ScheduledWorkItem
{
public:
	AttitudePrinter();
	~AttitudePrinter() override;

	/** @see ModuleBase */
	static int task_spawn(int argc, char *argv[]);

	/** @see ModuleBase */
	static int custom_command(int argc, char *argv[]);

	/** @see ModuleBase */
	static int print_usage(const char *reason = nullptr);

	bool init();

	int print_status() override;

private:
	void Run() override;

	hrt_abstime _last_print_time{0};
	px4::atomic<uint32_t> _attitude_update_count{0};
	px4::atomic<hrt_abstime> _last_attitude_received_us{0};

	// Publications
	uORB::Publication<attitude_euler_s> _attitude_euler_pub{ORB_ID(attitude_euler)};

	// Subscriptions
	uORB::SubscriptionCallbackWorkItem _sensor_accel_sub{this, ORB_ID(sensor_accel)};        // subscription that schedules AttitudePrinter when updated
	uORB::SubscriptionCallbackWorkItem _parameter_update_sub{this, ORB_ID(parameter_update)};
	// uORB::SubscriptionInterval         _parameter_update_sub{ORB_ID(parameter_update), 1_s}; // subscription limited to 1 Hz updates
	uORB::Subscription                 _vehicle_status_sub{ORB_ID(vehicle_status)};          // regular subscription for additional data
	uORB::SubscriptionCallbackWorkItem _vehicle_attitude_sub{this, ORB_ID(vehicle_attitude)};        //回调


	// Performance (perf) counters
	perf_counter_t	_loop_perf{perf_alloc(PC_ELAPSED, MODULE_NAME": cycle")};
	perf_counter_t	_loop_interval_perf{perf_alloc(PC_INTERVAL, MODULE_NAME": interval")};

	// Parameters
	DEFINE_PARAMETERS(
		(ParamInt<px4::params::SYS_AUTOSTART>) _param_sys_autostart,   /**< example parameter */
		(ParamInt<px4::params::SYS_AUTOCONFIG>) _param_sys_autoconfig,  /**< another parameter */
		(ParamFloat<px4::params::ATT_PRINT_HZ>) _param_att_print_hz
	)


	bool _armed{false};
};
