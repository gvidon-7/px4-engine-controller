px4_add_unit_gtest(
    NAME engine_controller_test
    SOURCES
        engine_controller_test.cpp
    LINKLIBS
        modules__engine_controller
)