cmake_minimum_required(VERSION 3.14)
project(fusion VERSION 0.1.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# ── warnings ──────────────────────────────────────────────────────────────────
add_compile_options(-Wall -Wextra -Wpedantic)
find_package(Eigen3 REQUIRED)

# ── library ───────────────────────────────────────────────────────────────────
add_library(fusion
    src/imu_sensor.cpp
    src/lidar_sensor.cpp
    src/encoder_sensor.cpp
)

target_include_directories(fusion PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
)

target_link_libraries(fusion PUBLIC m) # link math library


add_executable(test_sensor test/main.cpp)

target_link_libraries(test_sensor
    PRIVATE
    fusion
    pthread
    m
)


add_executable(test_ekf test/ekf.cpp)

target_link_libraries(test_ekf
    PRIVATE
    fusion
    Eigen3::Eigen

    pthread
    m
)