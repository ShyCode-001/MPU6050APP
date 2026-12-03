cmake_minimum_required(VERSION 3.16)
project(MPU6050APP_live VERSION 1.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_AUTOMOC ON)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
# No fast-math: numeric agreement with the frozen reference is part of acceptance.
set(CMAKE_CXX_FLAGS_RELEASE "-O2")

find_package(Eigen3 3.3 REQUIRED NO_MODULE)

# Pure C++17 library: algorithm core, protocol, calibration, csv io. No Qt.
add_library(mpu_nav STATIC
  src/io/csv_io.cpp
  src/calibration/calibration.cpp
)
target_include_directories(mpu_nav PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/src)
target_link_libraries(mpu_nav PUBLIC Eigen3::Eigen)

add_executable(replay tests/replay.cpp)
target_link_libraries(replay PRIVATE mpu_nav)

add_executable(test_protocol tests/test_protocol.cpp)
target_link_libraries(test_protocol PRIVATE mpu_nav)

add_executable(test_nav tests/test_nav.cpp)
target_link_libraries(test_nav PRIVATE mpu_nav)

find_package(Qt6 COMPONENTS Widgets SerialPort OpenGLWidgets)
if(Qt6_FOUND)
  set(CMAKE_AUTOMOC ON)
  add_executable(MPU6050APP
    src/main.cpp
    src/communication/serial_worker.cpp
    src/navigation/nav_worker.cpp
    src/io/recorder.cpp
    src/io/replay_worker.cpp
    src/ui/main_window.cpp
    src/ui/attitude_view.cpp
    src/ui/trajectory_view.cpp
    src/ui/plot_view.cpp
  )
  target_include_directories(MPU6050APP PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/src)
  target_link_libraries(MPU6050APP PRIVATE mpu_nav
    Qt6::Widgets Qt6::SerialPort Qt6::OpenGLWidgets)
else()
  message(WARNING "Qt6 (Widgets/SerialPort/OpenGLWidgets) not found: GUI target disabled, CLI targets still built.")
endif()
