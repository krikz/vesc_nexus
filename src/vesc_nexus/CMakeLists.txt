cmake_minimum_required(VERSION 3.22)
project(vesc_nexus)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(hardware_interface REQUIRED)
find_package(control_msgs REQUIRED)
find_package(pluginlib REQUIRED)
find_package(vesc_msgs REQUIRED)
find_package(Threads REQUIRED)

# ros2_control hardware plugin
add_library(vesc_hardware_interface SHARED
  src/can_interface.cpp
  src/message_translator.cpp
  src/speed_dip_filter.cpp
  src/vesc_handler.cpp
  src/vesc_system_hardware_interface.cpp
  src/wheel_speed_regulator.cpp
  src/wheel_telemetry.cpp
)
target_include_directories(vesc_hardware_interface PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_link_libraries(vesc_hardware_interface
  Threads::Threads
  rclcpp::rclcpp
  rclcpp_lifecycle::rclcpp_lifecycle
  hardware_interface::hardware_interface
  pluginlib::pluginlib
  vesc_msgs::vesc_msgs
  ${control_msgs_TARGETS}
)

pluginlib_export_plugin_description_file(hardware_interface vesc_nexus_plugins.xml)

install(TARGETS vesc_hardware_interface
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)
install(DIRECTORY include/ DESTINATION include)

# Calibration and manual-control tools (python-can based, run outside ROS)
install(DIRECTORY tools/
  DESTINATION share/${PROJECT_NAME}/tools
  USE_SOURCE_PERMISSIONS
  PATTERN "__pycache__" EXCLUDE
  PATTERN "tests" EXCLUDE
)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)

  ament_add_gtest(test_message_translator test/test_message_translator.cpp)
  target_link_libraries(test_message_translator vesc_hardware_interface)

  ament_add_gtest(test_vesc_handler test/test_vesc_handler.cpp)
  target_link_libraries(test_vesc_handler vesc_hardware_interface)

  # Регулятор скорости колеса (режим speed, krikz/rob_box_project#6733) на модели колеса: первый порядок с
  # запаздыванием, сухое трение, шум eRPM — без ROS и железа.
  ament_add_gtest(test_wheel_speed_regulator test/test_wheel_speed_regulator.cpp)
  target_link_libraries(test_wheel_speed_regulator vesc_hardware_interface)

  # Ложные провалы eRPM (krikz/rob_box_project#6750): фильтр на записи колеса Rob Box и на придуманных случаях —
  # тормозят, заклинило, пропали статусы.
  ament_add_gtest(test_speed_dip_filter test/test_speed_dip_filter.cpp)
  target_link_libraries(test_speed_dip_filter vesc_hardware_interface)

  # Сводка колёс в журнал (krikz/rob_box_project#4283): окно, «только на ходу», формат logfmt.
  ament_add_gtest(test_wheel_telemetry test/test_wheel_telemetry.cpp)
  target_link_libraries(test_wheel_telemetry vesc_hardware_interface)

  # Цикл ros2_control на собранном ResourceManager с подменённой шиной: configure → activate, read()/write(),
  # команда → кадр CAN, телеметрия → состояния, NaN → 0, таймаут команд, стоп при деактивации, сторож статусов VESC
  # (#6619: молчит VESC — ноль всем колёсам и HardwareStatus ERROR, назад после ровных статусов).
  ament_add_gtest(test_system_cycle test/test_system_cycle.cpp TIMEOUT 120)
  target_link_libraries(test_system_cycle
    vesc_hardware_interface
    hardware_interface::hardware_interface
    rclcpp::rclcpp
    rclcpp_lifecycle::rclcpp_lifecycle
  )
endif()

ament_export_include_directories(include)
ament_export_libraries(vesc_hardware_interface)
ament_export_dependencies(rclcpp rclcpp_lifecycle hardware_interface control_msgs pluginlib vesc_msgs)

ament_package()
