cmake_minimum_required(VERSION 3.8)
project(mako_safety_cpp)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(Eigen3 REQUIRED)

add_library(mako_safety_cpp_core
  src/ols_contract.cpp
  src/metrology_verifier.cpp
)
target_include_directories(mako_safety_cpp_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_link_libraries(mako_safety_cpp_core PUBLIC Eigen3::Eigen)
ament_target_dependencies(mako_safety_cpp_core PUBLIC rclcpp geometry_msgs)

add_executable(safety_metrology_node src/safety_metrology_node.cpp)
target_link_libraries(safety_metrology_node mako_safety_cpp_core)
ament_target_dependencies(safety_metrology_node rclcpp geometry_msgs)

add_executable(parity_check src/parity_check.cpp)
target_link_libraries(parity_check mako_safety_cpp_core)
ament_target_dependencies(parity_check rclcpp geometry_msgs)

install(TARGETS mako_safety_cpp_core safety_metrology_node parity_check
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)
install(DIRECTORY include/
  DESTINATION include/
)

ament_package()
