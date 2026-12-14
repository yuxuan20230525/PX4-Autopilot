#include "EulerListener.hpp"
#include <lib/mathlib/mathlib.h>

using namespace time_literals;

EulerListener::EulerListener() :
	px4::ScheduledWorkItem(MODULE_NAME, px4::wq_configurations::lp_default)
{
}

EulerListener::~EulerListener()
{
	//释放资源
}

bool EulerListener::init()
{
	if(!_attitude_euler_sub.registerCallback())
	{
		PX4_ERR("YUji suggest: attitude_euler callback registration failed");
		return false;
	}

	return true;
}

void EulerListener::Run()
{
	if(should_exit())
	{
		_attitude_euler_sub.unregisterCallback();
		ScheduleClear();
		exit_and_cleanup();
		return;
	}

	const hrt_abstime now = hrt_absolute_time();

	if (_deadline != 0 && !_timed_out && now >= _deadline)
	{
    		_timed_out = true;
   	 	PX4_WARN("Yuji suggest: attitude_euler timeout");
	}
	attitude_euler_s attitude_euler{};

	if(_attitude_euler_sub.update(&attitude_euler))
	{
		_deadline = now + 1_s;
		ScheduleAt(_deadline);

		if (_timed_out)
		{
    			_timed_out = false;
    			PX4_INFO("Yuji suggest: attitude_euler recovered");
		}
		PX4_INFO("Euler angles: roll: %.2f, pitch: %.2f, yaw: %.2f",
    			static_cast<double>(math::degrees(attitude_euler.roll)),
    			static_cast<double>(math::degrees(attitude_euler.pitch)),
    			static_cast<double>(math::degrees(attitude_euler.yaw)));
	}
}

int EulerListener::task_spawn(int argc, char *argv[])
{
	EulerListener *instance = new EulerListener();

	if(instance)
	{
		_object.store(instance);
		_task_id = task_id_is_work_queue;

		if(instance->init())
		{
			return PX4_OK;
		}
	}
	else
	{
		PX4_ERR("YUji suggest: alloc failed");
	}

	delete instance;
	_object.store(nullptr);
	_task_id = -1;

	return PX4_ERROR;
}

int EulerListener::custom_command(int argc, char *argv[])
{
	return print_usage("Yuji suggest: unknown command");
}

int EulerListener::print_usage(const char *reason)
{	if (reason)
	{
		PX4_WARN("%s\n", reason);
	}
	PRINT_MODULE_DESCRIPTION(
		R"DESCR_STR(
### Description
a simple module running to get the Attitude from attitude_printer by Yuji.

Cheer for Study!
)DESCR_STR");

	PRINT_MODULE_USAGE_NAME("euler_listener", "template");
	PRINT_MODULE_USAGE_COMMAND("start");
	PRINT_MODULE_USAGE_DEFAULT_COMMANDS();

	return 0;
}

void EulerListener::request_stop()
{
    ModuleBase<EulerListener>::request_stop();
    ScheduleNow();
}

extern "C" __EXPORT int euler_listener_main(int argc, char *argv[])
{
	return EulerListener::main(argc, argv);
}
