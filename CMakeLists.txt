px4_add_module(
    MODULE modules__engine_controller
    MAIN engine_controller
    STACK_MAIN 2000
    SRCS
        engine_controller.cpp
    DEPENDS
        uORB
)

add_subdirectory(test)