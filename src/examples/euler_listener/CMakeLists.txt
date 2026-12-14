px4_add_module (
	MODULE examples__euler_listener
	MAIN euler_listener

	COMPILE_FLAGS
		#-DDEBUG_BUILD   # uncomment for PX4_DEBUG output
		#-O0             # uncomment when debugging
	SRCS
		EulerListener.cpp
		EulerListener.hpp
	DEPENDS
		px4_work_queue
	)
