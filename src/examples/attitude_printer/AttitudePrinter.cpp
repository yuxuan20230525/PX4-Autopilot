#include "AttitudePrinter.hpp"
#include <lib/mathlib/mathlib.h>
#include <matrix/math.hpp>
#include <cmath>
#include <inttypes.h>
#include <cstring>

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
	if (!_parameter_update_sub.registerCallback()) {
    		_vehicle_attitude_sub.unregisterCallback();
    		ScheduleClear();
    		PX4_ERR("parameter_update callback registration failed");
    		return false;
	}

	ScheduleNow();
	// alternatively, Run on fixed interval
	// ScheduleOnInterval(5000_us); // 2000 us interval, 200 Hz rate
	return true;
}

void AttitudePrinter::Run()
{
	//ModuleBase(CRTP)Control
	if (should_exit()) {
		_vehicle_attitude_sub.unregisterCallback();
		_parameter_update_sub.unregisterCallback();
		ScheduleClear();
		exit_and_cleanup();
		return;
	}

	parameter_update_s notice{};

	if (_parameter_update_sub.update(&notice)) {
    		updateParams();
	}

	vehicle_attitude_s attitude{};

	if (_vehicle_attitude_sub.update(&attitude))
	{
		_last_attitude_received_us.store(hrt_absolute_time());
		_attitude_update_count.fetch_add(1);

		const float print_hz = _param_att_print_hz.get();

		if (!(print_hz >= 1.0f && print_hz <= 20.0f)) {
    			return;
		}

		const hrt_abstime now = hrt_absolute_time();
		const auto interval_us = static_cast<hrt_abstime>(
    		std::ceil(1'000'000.0 / static_cast<double>(print_hz)));

		if (_last_print_time != 0 && now - _last_print_time < interval_us) {
		    return;
		}

		const matrix::Quatf q{attitude.q};
    		const matrix::Eulerf euler{q};

    		const float roll_deg = math::degrees(euler.phi());
    		const float pitch_deg = math::degrees(euler.theta());
    		const float yaw_deg = math::degrees(euler.psi());

    		PX4_INFO("roll=%.1f deg, pitch=%.1f deg, yaw=%.1f deg",
		static_cast<double>(roll_deg),
             	static_cast<double>(pitch_deg),
             	static_cast<double>(yaw_deg));
		_last_print_time = now;
	}

	// perf_begin(_loop_perf);
	// perf_count(_loop_interval_perf);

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
	const uint32_t count = _attitude_update_count.load();
	const hrt_abstime last_received_us = _last_attitude_received_us.load();

	PX4_INFO("Attitude updates processed: %" PRIu32, count);

	if (last_received_us == 0) {
		PX4_INFO("No attitude received yet");

	}
	else {
		PX4_INFO("Last attitude received: %" PRIu64 " us", last_received_us);
	}

	// perf_print_counter(_loop_perf);
	// perf_print_counter(_loop_interval_perf);
	return 0;
}

int AttitudePrinter::custom_command(int argc, char *argv[])
{
    if (argc == 1 && std::strcmp(argv[0], "reset") == 0) {
        AttitudePrinter *instance = get_instance();

        if (instance == nullptr || instance->should_exit()) {
            PX4_WARN("module is not running or is stopping");
            return PX4_ERROR;
        }

        instance->_attitude_update_count.store(0);
        PX4_INFO("Attitude update count reset");
        return PX4_OK;
    }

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
a simple module running to get the Attitude from Example by Yuji.

Cheer for Study!
)DESCR_STR");

	PRINT_MODULE_USAGE_NAME("attitude_printer", "template");
	PRINT_MODULE_USAGE_COMMAND("start");
	PRINT_MODULE_USAGE_COMMAND_DESCR("reset", "Reset the attitude update count to zero");
	PRINT_MODULE_USAGE_DEFAULT_COMMANDS();

	return 0;
}

extern "C" __EXPORT int attitude_printer_main(int argc, char *argv[])
{
	return AttitudePrinter::main(argc, argv);
}
