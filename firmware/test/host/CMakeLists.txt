add_executable(base_tests
    test_vec3.cpp
    test_quat.cpp
    test_fake_i2c_bus.cpp
    test_mmc5983ma.cpp
    test_lsm6dsv16x.cpp
    test_pid.cpp
)
target_link_libraries(base_tests PRIVATE components GTest::gtest_main)

gtest_discover_tests(base_tests)
