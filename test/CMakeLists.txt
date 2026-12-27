# Every host test suite in one build tree, one project. What the suites share is cmake/KvasirDevicesTest.cmake, included
# once here; the suites are its subdirectories.
#
# cmake -S test -B build/clang -G Ninja && cmake --build build/clang && ctest --test-dir build/clang
cmake_minimum_required(VERSION 3.28)

project(kvasir_devices_test LANGUAGES CXX)

include(cmake/KvasirDevicesTest.cmake)

add_subdirectory(bus)
add_subdirectory(display)
add_subdirectory(gpio)
add_subdirectory(headers)
add_subdirectory(i2c)
add_subdirectory(input)
add_subdirectory(net)
add_subdirectory(spi)
add_subdirectory(swd)
add_subdirectory(usb)
# The stack as a Linux process: the example on the link over a file descriptor.
if(CMAKE_SYSTEM_NAME STREQUAL "Linux")
    add_subdirectory(net_live)
endif()
# libFuzzer is clang's: the net fuzz targets, replayed over their committed inputs.
if(CMAKE_CXX_COMPILER_ID MATCHES "Clang")
    add_subdirectory(net_fuzz)
endif()
