#include "AttitudePrinter.hpp"
#include <lib/mathlib/mathlib.h>
#include <matrix/math.hpp>

AttitudePrinter::AttitudePrinter() :
	ModuleParams(nullptr),
	ScheduledWorkItem(MODULE_NAME, px4::wq_configurations::test1)
{
}

AttitudePrinter::~AttitudePrinter()
{
	perf_free(_loop_perf);
	perf_free(_loop_interval_perf);
}

bool AttitudePrinter::init()
{
	//execute Run() on every vehicle_attitude publication
	if (!_vehicle_attitude_sub.registerCallback()) {
		PX4_ERR("vehicle_attitude callback registration failed");
		return false;
	}
	// alternatively, Run on fixed interval
	// ScheduleOnInterval(5000_us); // 2000 us interval, 200 Hz rate

	return true;
}

void AttitudePrinter::Run()
{
	//ModuleBase(CRTP)Control
	if (should_exit()) {
		ScheduleClear();
		exit_and_cleanup();
		return;
	}

	vehicle_attitude_s attitude{};

	if (_vehicle_attitude_sub.update(&attitude))
	{
    		const matrix::Quatf q{attitude.q};
    		const matrix::Eulerf euler{q};

    		const float roll_deg = math::degrees(euler.phi());
    		const float pitch_deg = math::degrees(euler.theta());
    		const float yaw_deg = math::degrees(euler.psi());

    		PX4_INFO("roll=%.1f deg, pitch=%.1f deg, yaw=%.1f deg",
             	static_cast<double>(roll_deg),
             	static_cast<double>(pitch_deg),
             	static_cast<double>(yaw_deg));
	}

	// perf_begin(_loop_perf);
	// perf_count(_loop_interval_perf);

	// // Check if parameters have changed
	// if (_parameter_update_sub.updated()) {
	// 	// clear update
	// 	parameter_update_s param_update;
	// 	_parameter_update_sub.copy(&param_update);
	// 	updateParams(); // update module parameters (in DEFINE_PARAMETERS)
	// }


	// // Example
	// //  update vehicle_status to check arming state
	// if (_vehicle_status_sub.updated()) {
	// 	vehicle_status_s vehicle_status;

	// 	if (_vehicle_status_sub.copy(&vehicle_status)) {

	// 		const bool armed = (vehicle_status.arming_state == vehicle_status_s::ARMING_STATE_ARMED);

	// 		if (armed && !_armed) {
	// 			PX4_WARN("vehicle armed due to %d", vehicle_status.latest_arming_reason);

	// 		} else if (!armed && _armed) {
	// 			PX4_INFO("vehicle disarmed due to %d", vehicle_status.latest_disarming_reason);
	// 		}

	// 		_armed = armed;
	// 	}
	// }


	// // Example
	// //  grab latest accelerometer data
	// if (_sensor_accel_sub.updated()) {
	// 	sensor_accel_s accel;

	// 	if (_sensor_accel_sub.copy(&accel)) {
	// 		// DO WORK

	// 		// access parameter value (SYS_AUTOSTART)
	// 		if (_param_sys_autostart.get() == 1234) {
	// 			// do something if SYS_AUTOSTART is 1234
	// 		}
	// 	}
	// }


	// // Example
	// //  publish some data
	// orb_test_s data{};
	// data.val = 314159;
	// data.timestamp = hrt_absolute_time();
	// _orb_test_pub.publish(data);


	// perf_end(_loop_perf);
}

int AttitudePrinter::task_spawn(int argc, char *argv[])
{
	AttitudePrinter *instance = new AttitudePrinter();

	if (instance) {
		_object.store(instance);
		_task_id = task_id_is_work_queue;

		if (instance->init()) {
			return PX4_OK;
		}

	} else {
		PX4_ERR("alloc failed");
	}

	delete instance;
	_object.store(nullptr);
	_task_id = -1;

	return PX4_ERROR;
}

int AttitudePrinter::print_status()
{
	perf_print_counter(_loop_perf);
	perf_print_counter(_loop_interval_perf);
	return 0;
}

int AttitudePrinter::custom_command(int argc, char *argv[])
{
	return print_usage("unknown command");
}

int AttitudePrinter::print_usage(const char *reason)
{
	if (reason) {
		PX4_WARN("%s\n", reason);
	}

	PRINT_MODULE_DESCRIPTION(
		R"DESCR_STR(
### Description
Example of a simple module running out of a work queue.

)DESCR_STR");

	PRINT_MODULE_USAGE_NAME("attitude_printer", "template");
	PRINT_MODULE_USAGE_COMMAND("start");
	PRINT_MODULE_USAGE_DEFAULT_COMMANDS();

	return 0;
}

extern "C" __EXPORT int attitude_printer_main(int argc, char *argv[])
{
	return AttitudePrinter::main(argc, argv);
}
