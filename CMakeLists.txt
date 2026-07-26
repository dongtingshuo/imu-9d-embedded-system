cmake_minimum_required(VERSION 3.15)
project(imu-9d-host-tests LANGUAGES C)

option(IMU_ENABLE_SANITIZERS "Enable AddressSanitizer and UndefinedBehaviorSanitizer" OFF)

set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS OFF)

set(IMU_FILTER_DIR "${CMAKE_CURRENT_SOURCE_DIR}/firmware/IMU_9/user/data_filter")
add_library(
    imu_filter_algorithms
    "${IMU_FILTER_DIR}/data_filter.c"
    "${IMU_FILTER_DIR}/kalman_filter.c"
)
target_include_directories(imu_filter_algorithms PUBLIC "${IMU_FILTER_DIR}")

if(MSVC)
    target_compile_options(imu_filter_algorithms PRIVATE /W4)
else()
    set(IMU_WARNINGS -Wall -Wextra -Wpedantic -Wconversion -Wshadow -Wformat=2)
    target_compile_options(imu_filter_algorithms PRIVATE ${IMU_WARNINGS})
    if(IMU_ENABLE_SANITIZERS)
        target_compile_options(
            imu_filter_algorithms PRIVATE -fsanitize=address,undefined -fno-omit-frame-pointer
        )
    endif()
endif()

include(CTest)
if(BUILD_TESTING)
    add_executable(imu_filter_tests tests/test_filters.c)
    target_link_libraries(imu_filter_tests PRIVATE imu_filter_algorithms)
    if(NOT MSVC)
        target_link_libraries(imu_filter_tests PRIVATE m)
    endif()
    if(NOT MSVC)
        target_compile_options(imu_filter_tests PRIVATE ${IMU_WARNINGS})
        if(IMU_ENABLE_SANITIZERS)
            target_compile_options(
                imu_filter_tests PRIVATE -fsanitize=address,undefined -fno-omit-frame-pointer
            )
            target_link_options(imu_filter_tests PRIVATE -fsanitize=address,undefined)
        endif()
    endif()
    add_test(NAME imu-filter-tests COMMAND imu_filter_tests)
endif()
