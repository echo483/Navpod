cmake_minimum_required(VERSION 3.20)
project(navpod LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 23)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

option(NAVPOD_ENABLE_SANITIZERS "Enable ASan and UBSan on host builds" ON)

add_library(navpod_core INTERFACE)
target_include_directories(navpod_core INTERFACE ${CMAKE_CURRENT_SOURCE_DIR})

function(navpod_apply_warnings target)
    target_compile_options(${target} PRIVATE
        -UNDEBUG  # these tests use assert(), including Release builds
        -Wall -Wextra -Wpedantic -Werror
        -Wconversion -Wsign-conversion -Wshadow
        -fno-exceptions -fno-rtti
    )
    if(NAVPOD_ENABLE_SANITIZERS)
        target_compile_options(${target} PRIVATE -fsanitize=address,undefined -fno-omit-frame-pointer)
        target_link_options(${target} PRIVATE -fsanitize=address,undefined)
    endif()
endfunction()

enable_testing()

add_executable(test_ring_buffer tests/test_ring_buffer.cpp)
target_link_libraries(test_ring_buffer PRIVATE navpod_core)
navpod_apply_warnings(test_ring_buffer)
add_test(NAME ring_buffer COMMAND test_ring_buffer)

add_executable(test_spoof_detector tests/test_spoof_detector.cpp)
target_link_libraries(test_spoof_detector PRIVATE navpod_core)
navpod_apply_warnings(test_spoof_detector)
add_test(NAME spoof_detector COMMAND test_spoof_detector)

add_executable(test_dead_reckoning tests/test_dead_reckoning.cpp)
target_link_libraries(test_dead_reckoning PRIVATE navpod_core)
navpod_apply_warnings(test_dead_reckoning)
add_test(NAME dead_reckoning COMMAND test_dead_reckoning)

add_executable(test_mavlink_v2 tests/test_mavlink_v2.cpp)
target_link_libraries(test_mavlink_v2 PRIVATE navpod_core)
navpod_apply_warnings(test_mavlink_v2)
add_test(NAME mavlink_v2 COMMAND test_mavlink_v2)

add_executable(test_metrics tests/test_metrics.cpp)
target_link_libraries(test_metrics PRIVATE navpod_core)
navpod_apply_warnings(test_metrics)
add_test(NAME metrics COMMAND test_metrics)

add_executable(test_ism330dhcx tests/test_ism330dhcx.cpp)
target_link_libraries(test_ism330dhcx PRIVATE navpod_core)
navpod_apply_warnings(test_ism330dhcx)
add_test(NAME ism330dhcx COMMAND test_ism330dhcx)

add_executable(test_sensors tests/test_sensors.cpp)
target_link_libraries(test_sensors PRIVATE navpod_core)
navpod_apply_warnings(test_sensors)
add_test(NAME sensors COMMAND test_sensors)

add_executable(test_watchdog tests/test_watchdog.cpp)
target_link_libraries(test_watchdog PRIVATE navpod_core)
navpod_apply_warnings(test_watchdog)
add_test(NAME watchdog COMMAND test_watchdog)

# Keep the C++ suite usable without the optional serial-monitor environment.
set(NAVPOD_MONITOR_PYTHON "${CMAKE_SOURCE_DIR}/.venv/bin/python" CACHE FILEPATH
    "Python interpreter with pymavlink and pyserial")
if(EXISTS "${NAVPOD_MONITOR_PYTHON}")
    add_test(NAME sensor_wire COMMAND "${NAVPOD_MONITOR_PYTHON}"
        "${CMAKE_SOURCE_DIR}/tests/test_sensor_wire.py" $<TARGET_FILE:test_sensors>)
    add_test(NAME hil_replay COMMAND "${CMAKE_COMMAND}" -E env
        "NAVPOD_PARSER=$<TARGET_FILE:test_mavlink_v2>" "${NAVPOD_MONITOR_PYTHON}"
        "${CMAKE_SOURCE_DIR}/tests/test_hil_gate.py")
endif()

# Optional microbenchmark target (uses Google Benchmark when libbenchmark-dev is installed)
find_package(benchmark QUIET)
add_executable(bench_core bench/bench_core.cpp)
target_link_libraries(bench_core PRIVATE navpod_core)
target_compile_options(bench_core PRIVATE
    -O3 -fno-math-errno -Wall -Wextra -Wpedantic -Werror
    -Wconversion -Wsign-conversion -Wshadow -fno-exceptions -fno-rtti
)
if(benchmark_FOUND)
    target_compile_definitions(bench_core PRIVATE NAVPOD_HAS_GOOGLE_BENCHMARK=1)
    target_link_libraries(bench_core PRIVATE benchmark::benchmark)
endif()
