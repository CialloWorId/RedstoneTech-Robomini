cmake_minimum_required(VERSION 3.16)
project(robomini_vision_cpp CXX)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
endif()
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wno-unused-parameter -O2)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(robomini_interfaces REQUIRED)
find_package(OpenCV REQUIRED COMPONENTS core imgproc imgcodecs videoio highgui calib3d)

# 注意：ament_target_dependencies 只接受"包名"，OpenCV 的库要另外 target_link_libraries
set(COMMON_DEPS rclcpp sensor_msgs std_msgs builtin_interfaces robomini_interfaces)
include_directories(include ${OpenCV_INCLUDE_DIRS})

# ---------------------------------------------------------------------------
# 核心算法库：config / geometry / detector / solver / tracker / pipeline / render
# geometry + config 只依赖标准库，便于在没有 OpenCV/ROS 的机器上单独验证
# ---------------------------------------------------------------------------
add_library(rv_config src/config.cpp)
target_include_directories(rv_config PUBLIC include)

add_library(rv_geometry src/geometry.cpp)
target_include_directories(rv_geometry PUBLIC include)
target_link_libraries(rv_geometry PUBLIC rv_config)

add_library(rv_vision src/detector.cpp src/solver.cpp src/tracker.cpp src/pipeline.cpp src/render.cpp)
target_include_directories(rv_vision PUBLIC include)
target_link_libraries(rv_vision PUBLIC rv_geometry rv_config ${OpenCV_LIBS})

# ---------------------------------------------------------------------------
# 节点
# ---------------------------------------------------------------------------
add_executable(auto_aim src/auto_aim_node.cpp)
ament_target_dependencies(auto_aim ${COMMON_DEPS})
target_link_libraries(auto_aim rv_vision rv_geometry rv_config ${OpenCV_LIBS})

add_executable(debug_view src/debug_view_node.cpp)
ament_target_dependencies(debug_view ${COMMON_DEPS})
target_link_libraries(debug_view rv_vision rv_geometry rv_config ${OpenCV_LIBS})

add_executable(calib_recorder src/calib_recorder.cpp)
ament_target_dependencies(calib_recorder ${COMMON_DEPS})
target_link_libraries(calib_recorder rv_vision rv_geometry rv_config ${OpenCV_LIBS})

# ---------------------------------------------------------------------------
# 工具：跨语言等值校验（纯标准库）与合成图像自测（OpenCV）
# ---------------------------------------------------------------------------
add_executable(parity_dump tools/parity_dump.cpp)
target_link_libraries(parity_dump rv_geometry rv_config)

add_executable(synth_verify tools/synth_verify.cpp)
target_link_libraries(synth_verify rv_vision rv_geometry rv_config ${OpenCV_LIBS})

add_executable(pnp_probe tools/pnp_probe.cpp)
target_link_libraries(pnp_probe rv_vision rv_geometry rv_config ${OpenCV_LIBS})

add_executable(stage_logger tools/stage_logger.cpp)
ament_target_dependencies(stage_logger ${COMMON_DEPS})
target_link_libraries(stage_logger rv_vision rv_geometry rv_config ${OpenCV_LIBS})

add_executable(accuracy_check tools/accuracy_check.cpp)
ament_target_dependencies(accuracy_check ${COMMON_DEPS})
target_link_libraries(accuracy_check rv_vision rv_geometry rv_config ${OpenCV_LIBS})

add_executable(detect_probe tools/detect_probe.cpp)
ament_target_dependencies(detect_probe ${COMMON_DEPS})
target_link_libraries(detect_probe rv_vision rv_geometry rv_config ${OpenCV_LIBS})

install(TARGETS auto_aim debug_view calib_recorder parity_dump synth_verify pnp_probe detect_probe accuracy_check stage_logger
  RUNTIME DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch config
  DESTINATION share/${PROJECT_NAME})
install(DIRECTORY tools
  DESTINATION share/${PROJECT_NAME}
  FILES_MATCHING PATTERN "*.txt" PATTERN "*.sh" PATTERN "*.py")

if(BUILD_TESTING)
  find_package(ament_cmake_gtest QUIET)
  if(ament_cmake_gtest_FOUND)
    ament_add_gtest(test_geometry test/test_geometry.cpp)
    target_link_libraries(test_geometry rv_geometry rv_config)
  endif()
endif()

ament_package()
