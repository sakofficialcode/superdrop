add_library(components STATIC
    drivers/mmc5983ma.cpp
)
target_include_directories(components PUBLIC ${CMAKE_CURRENT_SOURCE_DIR})