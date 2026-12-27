cmake_minimum_required(VERSION 3.8)
project(arduinobot_remote)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(arduinobot_msgs REQUIRED)
find_package(moveit_ros_planning_interface REQUIRED)
find_package(moveit_task_constructor_core REQUIRED)
find_package(moveit_task_constructor_msgs REQUIRED)
find_package(behaviortree_cpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(tf2_ros REQUIRED)


add_library(task_server SHARED src/task_server.cpp)
target_include_directories(task_server PRIVATE
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_compile_definitions(task_server
  PRIVATE "TASK_SERVER_CPP_BUILDING_DLL")
ament_target_dependencies(task_server
  "arduinobot_msgs"
  "geometry_msgs"
  "rclcpp"
  "rclcpp_action"
  "rclcpp_components"
  "moveit_ros_planning_interface"
  "moveit_task_constructor_core"
  "moveit_task_constructor_msgs")
rclcpp_components_register_node(task_server
  PLUGIN "arduinobot_remote::TaskServer"
  EXECUTABLE task_server_node
)

add_executable(mtc_demo src/mtc_demo.cpp)
ament_target_dependencies(mtc_demo
  "rclcpp"
  "moveit_task_constructor_core")


add_executable(bt_demo src/bt_demo.cpp)
ament_target_dependencies(bt_demo
  "behaviortree_cpp")

add_executable(bt_pick_demo src/bt_pick_demo.cpp)
ament_target_dependencies(bt_pick_demo
  "arduinobot_msgs"
  "behaviortree_cpp"
  "geometry_msgs"
  "rclcpp"
  "rclcpp_action")

add_executable(sort_server src/sort_server.cpp)
ament_target_dependencies(sort_server
  "arduinobot_msgs"
  "behaviortree_cpp"
  "geometry_msgs"
  "rclcpp"
  "rclcpp_action"
  "tf2_ros")

install(TARGETS
  mtc_demo
  bt_demo
  bt_pick_demo
  sort_server
  DESTINATION lib/${PROJECT_NAME}
)


install(TARGETS
  task_server
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

install(DIRECTORY
  launch
  config
  DESTINATION share/${PROJECT_NAME}
)

install(PROGRAMS
  ${PROJECT_NAME}/alexa_interface.py
  ${PROJECT_NAME}/command_interpreter.py
  DESTINATION lib/${PROJECT_NAME}
)

install(FILES
  ${PROJECT_NAME}/order_parser.py
  DESTINATION lib/${PROJECT_NAME}
)

if(BUILD_TESTING)
  set(ament_cmake_flake8_CONFIG_FILE "${CMAKE_CURRENT_SOURCE_DIR}/../../tools/flake8/ament_flake8.ini")
  find_package(ament_lint_auto REQUIRED)
  # the following line skips the linter which checks for copyrights
  # comment the line when a copyright and license is added to all source files
  set(ament_cmake_copyright_FOUND TRUE)
  # the following line skips cpplint (only works in a git repo)
  # comment the line when this package is in a git repo and when
  # a copyright and license is added to all source files
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()

  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_order_parser test/test_order_parser.py
    APPEND_ENV PYTHONPATH=${CMAKE_CURRENT_SOURCE_DIR}/${PROJECT_NAME})
endif()

ament_package()
