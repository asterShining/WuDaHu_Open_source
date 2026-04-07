cmake_minimum_required(VERSION 3.10)
project(daheng_camera)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

find_package(ament_cmake REQUIRED)
find_package(camera_info_manager REQUIRED)
find_package(image_transport REQUIRED)
find_package(OpenCV 4 REQUIRED COMPONENTS core imgproc)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(sensor_msgs REQUIRED)

set(GALAXY_SDK_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../../Galaxy_camera")
set(GALAXY_SDK_INCLUDE_DIR "${GALAXY_SDK_DIR}/inc")
set(GALAXY_SDK_LIB_DIR "${GALAXY_SDK_DIR}/lib/x86_64")

if(NOT EXISTS "${GALAXY_SDK_INCLUDE_DIR}/GxIAPI.h")
  message(FATAL_ERROR "Galaxy SDK headers not found: ${GALAXY_SDK_INCLUDE_DIR}")
endif()

if(NOT EXISTS "${GALAXY_SDK_LIB_DIR}/libgxiapi.so")
  message(FATAL_ERROR "Galaxy SDK library not found: ${GALAXY_SDK_LIB_DIR}/libgxiapi.so")
endif()

add_library(daheng_camera_component SHARED src/daheng_camera_node.cpp)

target_include_directories(daheng_camera_component PRIVATE
  ${GALAXY_SDK_INCLUDE_DIR}
  ${OpenCV_INCLUDE_DIRS}
)

target_link_directories(daheng_camera_component PRIVATE ${GALAXY_SDK_LIB_DIR})

ament_target_dependencies(daheng_camera_component
  camera_info_manager
  image_transport
  rclcpp
  rclcpp_components
  sensor_msgs
)

target_link_libraries(daheng_camera_component
  ${OpenCV_LIBRARIES}
  gxiapi
)

set_target_properties(daheng_camera_component PROPERTIES
  BUILD_RPATH "${GALAXY_SDK_LIB_DIR}"
  INSTALL_RPATH "$ORIGIN"
)

rclcpp_components_register_nodes(
  daheng_camera_component "daheng_camera::DahengCameraNode")

install(TARGETS
  daheng_camera_component
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

install(DIRECTORY
  config
  DESTINATION share/${PROJECT_NAME}
)

install(FILES
  ${GALAXY_SDK_LIB_DIR}/GxGVTL.cti
  ${GALAXY_SDK_LIB_DIR}/GxU3VTL.cti
  ${GALAXY_SDK_LIB_DIR}/libgxiapi.so
  ${GALAXY_SDK_LIB_DIR}/liblog4cplus_gx.so
  DESTINATION lib
)

ament_export_dependencies(
  camera_info_manager
  image_transport
  rclcpp
  rclcpp_components
  sensor_msgs
)

ament_package()
