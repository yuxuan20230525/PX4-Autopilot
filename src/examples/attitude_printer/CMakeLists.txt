px4_add_module(
	MODULE examples__attitude_printer
	MAIN attitude_printer
	MODULE_CONFIG module.yaml
	COMPILE_FLAGS
		#-DDEBUG_BUILD   # uncomment for PX4_DEBUG output
		#-O0             # uncomment when debugging
	SRCS
		AttitudePrinter.cpp
		AttitudePrinter.hpp
	DEPENDS
		px4_work_queue
	)
