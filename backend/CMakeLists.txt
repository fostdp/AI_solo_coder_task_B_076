cmake_minimum_required(VERSION 3.16)
project(cavitation_monitor VERSION 3.0.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

find_package(Threads REQUIRED)

include(FetchContent)

FetchContent_Declare(
    json
    GIT_REPOSITORY https://github.com/nlohmann/json.git
    GIT_TAG v3.11.3
)
FetchContent_MakeAvailable(json)

FetchContent_Declare(
    httplib
    GIT_REPOSITORY https://github.com/yhirose/cpp-httplib.git
    GIT_TAG v0.14.3
)
FetchContent_MakeAvailable(httplib)

FetchContent_Declare(
    clickhouse_cpp
    GIT_REPOSITORY https://github.com/ClickHouse/clickhouse-cpp.git
    GIT_TAG v2.5.1
)
FetchContent_MakeAvailable(clickhouse_cpp)

FetchContent_Declare(
    spdlog
    GIT_REPOSITORY https://github.com/gabime/spdlog.git
    GIT_TAG v1.14.1
)
FetchContent_MakeAvailable(spdlog)

FetchContent_Declare(
    prometheus_cpp
    GIT_REPOSITORY https://github.com/jupp0r/prometheus-cpp.git
    GIT_TAG v1.2.4
)
set(BUILD_SHARED_LIBS OFF CACHE BOOL "" FORCE)
set(ENABLE_TESTING OFF CACHE BOOL "" FORCE)
FetchContent_MakeAvailable(prometheus_cpp)

if(WIN32)
    find_package(lz4 REQUIRED)
else()
    find_package(PkgConfig REQUIRED)
    pkg_check_modules(LZ4 REQUIRED IMPORTED_TARGET liblz4)
endif()

add_executable(cavitation_monitor
    src/main.cpp
    src/config_loader.cpp
    src/udp_receiver.cpp
    src/signal_processor.cpp
    src/pxi_collector.cpp
    src/cavitation_detector.cpp
    src/cavitation_service.cpp
    src/fatigue_analyzer.cpp
    src/fatigue_service.cpp
    src/alarm_manager.cpp
    src/alarm_service.cpp
    src/clickhouse_writer.cpp
    src/api_server.cpp
    src/guide_vane_controller.cpp
    src/robot_path_planner.cpp
    src/plant_scheduler.cpp
    src/acoustic_signature_lib.cpp
    src/cavitation_controller.cpp
    src/robot_planner.cpp
    src/acoustic_fingerprint.cpp
)

target_include_directories(cavitation_monitor PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/include
)

target_link_libraries(cavitation_monitor PRIVATE
    Threads::Threads
    nlohmann_json::nlohmann_json
    httplib::httplib
    clickhouse-cpp-lib
    spdlog::spdlog
    prometheus-cpp::core
    prometheus-cpp::push
)

if(WIN32)
    target_link_libraries(cavitation_monitor PRIVATE ws2_32)
    target_compile_definitions(cavitation_monitor PRIVATE
        _WIN32_WINNT=0x0601
        WIN32_LEAN_AND_MEAN
        NOMINMAX
    )
else()
    target_link_libraries(cavitation_monitor PRIVATE PkgConfig::LZ4)
endif()

target_compile_options(cavitation_monitor PRIVATE
    -Wall -Wextra -O2
)

if(CMAKE_CXX_COMPILER_ID MATCHES "MSVC")
    target_compile_options(cavitation_monitor PRIVATE /W4 /O2)
    string(REPLACE "/W3" "/W4" CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS}")
endif()

add_executable(cavitation_tests
    tests/test_main.cpp
    tests/test_guide_vane_controller.cpp
    tests/test_robot_path_planner.cpp
    tests/test_plant_scheduler.cpp
    tests/test_acoustic_signature_lib.cpp
    src/guide_vane_controller.cpp
    src/robot_path_planner.cpp
    src/plant_scheduler.cpp
    src/acoustic_signature_lib.cpp
    src/cavitation_controller.cpp
    src/robot_planner.cpp
    src/acoustic_fingerprint.cpp
)

target_include_directories(cavitation_tests PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/include
    ${CMAKE_CURRENT_SOURCE_DIR}/tests
)

target_link_libraries(cavitation_tests PRIVATE
    Threads::Threads
)

if(WIN32)
    target_link_libraries(cavitation_tests PRIVATE ws2_32)
    target_compile_definitions(cavitation_tests PRIVATE
        _WIN32_WINNT=0x0601
        WIN32_LEAN_AND_MEAN
        NOMINMAX
    )
endif()

target_compile_options(cavitation_tests PRIVATE
    -Wall -Wextra -O2
)

if(CMAKE_CXX_COMPILER_ID MATCHES "MSVC")
    target_compile_options(cavitation_tests PRIVATE /W4 /O2)
endif()
