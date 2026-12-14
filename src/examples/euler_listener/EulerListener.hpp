#pragma once

#include <px4_platform_common/defines.h>//px4常用定义
#include <px4_platform_common/posix.h>//提供跨平台的系统接口
#include <px4_platform_common/module.h>//提供模块化接口
#include <px4_platform_common/px4_work_queue/ScheduledWorkItem.hpp>//提供 px4::ScheduledWorkItem
#include <drivers/drv_hrt.h>//提供高精度定时器接口

#include <uORB/Subscription.hpp>//订阅话题
#include <uORB/SubscriptionCallback.hpp>//订阅话题回调

//Subscriptions
#include <uORB/topics/attitude_euler.h>//订阅attitude_euler话题：欧拉角姿态信息

class EulerListener : public ModuleBase<EulerListener>, public px4::ScheduledWorkItem
{
	public:
		EulerListener();
		~EulerListener() override;

		/** @see ModuleBase */
		static int task_spawn(int argc, char *argv[]);

		/** @see ModuleBase */
		static int custom_command(int argc, char *argv[]);

		/** @see ModuleBase */
		static int print_usage(const char *reason = nullptr);

		bool init();
		void request_stop() override;

	private:
		void Run() override;

		hrt_abstime _deadline{0};
		bool _timed_out{false};

		// Subscriptions
		uORB::SubscriptionCallbackWorkItem _attitude_euler_sub{this, ORB_ID(attitude_euler)};
};
