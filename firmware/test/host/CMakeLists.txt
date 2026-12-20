cmake_minimum_required(VERSION 3.24)
project(superdrop)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

include(FetchContent)
FetchContent_Declare(
    googletest
    URL https://github.com/google/googletest/archive/refs/tags/v1.18.0.zip
)

set(gtest_force_shared_crt ON CACHE BOOL "" FORCE)
FetchContent_MakeAvailable(googletest)
enable_testing()




add_executable( base_tests 
    test_vec3.cpp
    test_quat.cpp
)
target_include_directories(base_tests PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/../../components)
target_link_libraries(base_tests GTest::gtest_main)

include(GoogleTest)
gtest_discover_tests(base_tests)