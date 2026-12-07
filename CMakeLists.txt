cmake_minimum_required(VERSION 3.14)
project(mrs_uav_bluetooth)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
# Keep developer workspace paths out of shipped binaries and debug metadata.
if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  add_compile_options(
    "-ffile-prefix-map=${CMAKE_CURRENT_SOURCE_DIR}=/usr/src/${PROJECT_NAME}"
  )
endif()
# Use relative paths for libraries built beside an executable.
set(CMAKE_BUILD_RPATH_USE_ORIGIN ON)

include(GNUInstallDirs)

# ---- ROS 2 / ament dependencies ----
find_package(ament_cmake REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(rosidl_runtime_cpp REQUIRED)
find_package(rosidl_typesupport_introspection_cpp REQUIRED)
find_package(rclcpp REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(rcpputils REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(rcl_interfaces REQUIRED)

# ---- External dependencies ----
find_package(yaml-cpp REQUIRED)
find_package(Threads REQUIRED)
find_library(UTIL_LIBRARY util)

# Debian/Bloom package builds need the packaged sdbus-c++ from /usr. Both
# CMake and pkg-config usually search /usr/local first, which can make the
# binaries link against an unpackaged local copy that dh_shlibdeps rejects.
set(_sdbus_system_cmake_paths)
if(CMAKE_LIBRARY_ARCHITECTURE)
  list(APPEND _sdbus_system_cmake_paths
    "/usr/lib/${CMAKE_LIBRARY_ARCHITECTURE}/cmake/sdbus-c++")
endif()
list(APPEND _sdbus_system_cmake_paths
  "/usr/${CMAKE_INSTALL_LIBDIR}/cmake/sdbus-c++"
  "/usr/lib/cmake/sdbus-c++")

find_package(sdbus-c++ CONFIG QUIET
  PATHS ${_sdbus_system_cmake_paths}
  NO_DEFAULT_PATH
)

if(NOT TARGET SDBusCpp::sdbus-c++)
  find_package(PkgConfig QUIET)
  if(PkgConfig_FOUND)
    set(_sdbus_saved_pkg_config_libdir "$ENV{PKG_CONFIG_LIBDIR}")
    set(_sdbus_system_pkgconfig_dirs "/usr/share/pkgconfig:/usr/lib/pkgconfig")
    if(CMAKE_LIBRARY_ARCHITECTURE)
      string(PREPEND _sdbus_system_pkgconfig_dirs
        "/usr/lib/${CMAKE_LIBRARY_ARCHITECTURE}/pkgconfig:")
    endif()

    set(ENV{PKG_CONFIG_LIBDIR} "${_sdbus_system_pkgconfig_dirs}")
    pkg_check_modules(SDBUSCPP QUIET IMPORTED_TARGET sdbus-c++)

    if(DEFINED _sdbus_saved_pkg_config_libdir)
      set(ENV{PKG_CONFIG_LIBDIR} "${_sdbus_saved_pkg_config_libdir}")
    else()
      unset(ENV{PKG_CONFIG_LIBDIR})
    endif()

    if(SDBUSCPP_FOUND AND NOT TARGET SDBusCpp::sdbus-c++)
      add_library(SDBusCpp::sdbus-c++ ALIAS PkgConfig::SDBUSCPP)
    endif()
  endif()
endif()

if(NOT TARGET SDBusCpp::sdbus-c++)
  find_package(sdbus-c++ REQUIRED)
endif()

# =====================================================================
# ROS interface generation (msg / srv) – unchanged
# =====================================================================

set(msg_files
  "msg/BleDevice.msg"
  "msg/BleDeviceArray.msg"
  "msg/BleGattService.msg"
  "msg/BleGattCharacteristic.msg"
  "msg/BleGattDescriptor.msg"
  "msg/BleNotification.msg"
  "msg/BlePeerTimeStatus.msg"
  "msg/MeshMessage.msg"
  "msg/MeshStatus.msg"
  "msg/MeshEvent.msg"
)

set(srv_files
  "srv/ConnectDevice.srv"
  "srv/DisconnectDevice.srv"
  "srv/PairDevice.srv"
  "srv/SetDeviceTrust.srv"
  "srv/RemoveDevice.srv"
  "srv/ListGattServices.srv"
  "srv/ListGattCharacteristics.srv"
  "srv/ListGattDescriptors.srv"
  "srv/ReadGattValue.srv"
  "srv/WriteGattValue.srv"
  "srv/SetNotify.srv"
  "srv/SetScanEnabled.srv"
  "srv/GetDevice.srv"
  "srv/ListDevices.srv"
  "srv/FindGattPath.srv"
  "srv/ConfigureNotificationBridge.srv"
  "srv/SetActiveConfig.srv"
  "srv/MeshNetwork.srv"
  "srv/MeshSend.srv"
  "srv/MeshManagement.srv"
  "srv/MeshSwarm.srv"
)

rosidl_generate_interfaces(${PROJECT_NAME}
  ${msg_files}
  ${srv_files}
  DEPENDENCIES builtin_interfaces std_msgs
)

# =====================================================================
# C++ utility library
# =====================================================================

add_library(${PROJECT_NAME}_util STATIC
  src/util/device_utils.cpp
  src/util/string_utils.cpp
  src/util/uuid_utils.cpp
  src/util/hostname_utils.cpp
  src/util/topic_utils.cpp
  src/util/logging_utils.cpp
)
target_include_directories(${PROJECT_NAME}_util PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_link_libraries(${PROJECT_NAME}_util
  rclcpp::rclcpp
  ${std_msgs_TARGETS}
  ${builtin_interfaces_TARGETS}
)

# =====================================================================
# C++ config library
# =====================================================================

add_library(${PROJECT_NAME}_config STATIC
  src/config/config_loader.cpp
  src/config/overlay_config_manager.cpp
  src/config/shared_topic_config.cpp
)
target_include_directories(${PROJECT_NAME}_config PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_link_libraries(${PROJECT_NAME}_config
  ${PROJECT_NAME}_util
  yaml-cpp::yaml-cpp
)
target_link_libraries(${PROJECT_NAME}_config
  rclcpp::rclcpp
  ${std_msgs_TARGETS}
  ${builtin_interfaces_TARGETS}
)

# =====================================================================
# C++ bridge (payload) library
# =====================================================================

add_library(${PROJECT_NAME}_bridge STATIC
  src/bridge/math_expression.cpp
  src/bridge/payload_codec.cpp
  src/bridge/generic_message_bridge.cpp
)
target_include_directories(${PROJECT_NAME}_bridge PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_link_libraries(${PROJECT_NAME}_bridge
  ${PROJECT_NAME}_util
)
target_link_libraries(${PROJECT_NAME}_bridge
  rclcpp::rclcpp
  rcpputils::rcpputils
  ${builtin_interfaces_TARGETS}
  ${nav_msgs_TARGETS}
  rosidl_runtime_cpp::rosidl_runtime_cpp
  rosidl_typesupport_introspection_cpp::rosidl_typesupport_introspection_cpp
)

# =====================================================================
# C++ bluez library
# =====================================================================

add_library(${PROJECT_NAME}_bluez STATIC
  src/bluez/dbus_connection.cpp
  src/bluez/adapter_controller.cpp
  src/bluez/object_manager_cache.cpp
  src/bluez/bluez_client.cpp
  src/bluez/bluez_client_gatt.cpp
  src/bluez/bluez_pairing_agent.cpp
  src/bluez/serial_port_profile.cpp
)
target_include_directories(${PROJECT_NAME}_bluez PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_link_libraries(${PROJECT_NAME}_bluez
  ${PROJECT_NAME}_util
  SDBusCpp::sdbus-c++
)
target_link_libraries(${PROJECT_NAME}_bluez
  rclcpp::rclcpp
)

# =====================================================================
# BlueZ Mesh D-Bus application/client library
# =====================================================================

add_library(${PROJECT_NAME}_mesh STATIC
  src/mesh/mesh_application.cpp
  src/mesh/swarm_coordinator.cpp
)
target_include_directories(${PROJECT_NAME}_mesh PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_link_libraries(${PROJECT_NAME}_mesh
  ${PROJECT_NAME}_util
  ${PROJECT_NAME}_config
  ${PROJECT_NAME}_bluez
  SDBusCpp::sdbus-c++
)
target_link_libraries(${PROJECT_NAME}_mesh rclcpp::rclcpp)

# =====================================================================
# Serial transport / SSH library
# =====================================================================

add_library(${PROJECT_NAME}_serial STATIC
  src/serial/serial_link.cpp
)
target_include_directories(${PROJECT_NAME}_serial PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_link_libraries(${PROJECT_NAME}_serial
  Threads::Threads
)
if(UTIL_LIBRARY)
  target_link_libraries(${PROJECT_NAME}_serial ${UTIL_LIBRARY})
endif()
target_link_libraries(${PROJECT_NAME}_serial
  rclcpp::rclcpp
)

# =====================================================================
# C++ GATT export library
# =====================================================================

add_library(${PROJECT_NAME}_gatt STATIC
  src/gatt/gatt_application.cpp
  src/gatt/advertisement.cpp
  src/gatt/builtin_gatt.cpp
  src/gatt/bridge_naming.cpp
  src/gatt/remote_gatt_inspector.cpp
  src/gatt/services/wifi_service.cpp
  src/gatt/services/time_service.cpp
  src/gatt/services/topic_bridge_service.cpp
)
target_include_directories(${PROJECT_NAME}_gatt PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_link_libraries(${PROJECT_NAME}_gatt
  ${PROJECT_NAME}_util
  ${PROJECT_NAME}_bridge
  ${PROJECT_NAME}_bluez
  yaml-cpp::yaml-cpp
  SDBusCpp::sdbus-c++
)
target_link_libraries(${PROJECT_NAME}_gatt
  rclcpp::rclcpp
)

# =====================================================================
# C++ network library
# =====================================================================

add_library(${PROJECT_NAME}_network STATIC
  src/network/netplan_manager.cpp
)
target_include_directories(${PROJECT_NAME}_network PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_link_libraries(${PROJECT_NAME}_network
  yaml-cpp::yaml-cpp
)
target_link_libraries(${PROJECT_NAME}_network
  rclcpp::rclcpp
)

# =====================================================================
# C++ ROS interface library
# =====================================================================

add_library(${PROJECT_NAME}_ros STATIC
  src/ros/status_publisher.cpp
  src/ros/service_servers.cpp
  src/ros/ros_interface_manager.cpp
)
target_include_directories(${PROJECT_NAME}_ros PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_link_libraries(${PROJECT_NAME}_ros
  ${PROJECT_NAME}_util
  ${PROJECT_NAME}_config
  ${PROJECT_NAME}_bridge
  ${PROJECT_NAME}_bluez
  ${PROJECT_NAME}_gatt
  ${PROJECT_NAME}_network
)
target_link_libraries(${PROJECT_NAME}_ros
  rclcpp::rclcpp ${std_msgs_TARGETS} ${std_srvs_TARGETS} ${nav_msgs_TARGETS} ${rcl_interfaces_TARGETS}
)

# =====================================================================
# C++ peer management library
# =====================================================================

add_library(${PROJECT_NAME}_peer STATIC
  src/peer/peer_manager.cpp
  src/peer/peer_time_bridge.cpp
)
target_include_directories(${PROJECT_NAME}_peer PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_link_libraries(${PROJECT_NAME}_peer
  ${PROJECT_NAME}_util
  ${PROJECT_NAME}_config
  ${PROJECT_NAME}_bluez
  ${PROJECT_NAME}_gatt
  ${PROJECT_NAME}_bridge
)
target_link_libraries(${PROJECT_NAME}_peer
  rclcpp::rclcpp ${std_msgs_TARGETS}
)

# =====================================================================
# C++ bridge manager library
# =====================================================================

add_library(${PROJECT_NAME}_bridge_mgr STATIC
  src/bridge/export_bridge_manager.cpp
  src/bridge/import_bridge_manager.cpp
  src/bridge/transport_bridge_manager.cpp
)
target_include_directories(${PROJECT_NAME}_bridge_mgr PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_link_libraries(${PROJECT_NAME}_bridge_mgr
  ${PROJECT_NAME}_util
  ${PROJECT_NAME}_config
  ${PROJECT_NAME}_bridge
  ${PROJECT_NAME}_bluez
  ${PROJECT_NAME}_gatt
)
target_link_libraries(${PROJECT_NAME}_bridge_mgr
  rclcpp::rclcpp ${std_msgs_TARGETS} ${nav_msgs_TARGETS} rcpputils::rcpputils rosidl_runtime_cpp::rosidl_runtime_cpp rosidl_typesupport_introspection_cpp::rosidl_typesupport_introspection_cpp
)

# =====================================================================
# Link generated message/service headers into our libraries
# =====================================================================
rosidl_get_typesupport_target(cpp_typesupport_target ${PROJECT_NAME} rosidl_typesupport_cpp)

target_link_libraries(${PROJECT_NAME}_util ${cpp_typesupport_target})
target_link_libraries(${PROJECT_NAME}_config ${cpp_typesupport_target})
target_link_libraries(${PROJECT_NAME}_bridge ${cpp_typesupport_target})
target_link_libraries(${PROJECT_NAME}_bluez ${cpp_typesupport_target})
target_link_libraries(${PROJECT_NAME}_serial ${cpp_typesupport_target})
target_link_libraries(${PROJECT_NAME}_gatt ${cpp_typesupport_target})
target_link_libraries(${PROJECT_NAME}_mesh ${cpp_typesupport_target})
target_link_libraries(${PROJECT_NAME}_network ${cpp_typesupport_target})
target_link_libraries(${PROJECT_NAME}_ros ${cpp_typesupport_target})
target_link_libraries(${PROJECT_NAME}_peer ${cpp_typesupport_target})
target_link_libraries(${PROJECT_NAME}_bridge_mgr ${cpp_typesupport_target})

# =====================================================================
# ROS 2 executables
# =====================================================================

add_executable(service_node
  src/app/main_service_node.cpp
  src/app/service_node.cpp
  src/app/service_node_cache_events.cpp
  src/app/service_node_notifications.cpp
  src/app/service_node_peer_orchestration.cpp
  src/app/service_node_status.cpp
  src/app/service_node_services.cpp
  src/app/service_node_mesh.cpp
)
target_include_directories(service_node PRIVATE
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
)
target_link_libraries(service_node
  ${PROJECT_NAME}_util
  ${PROJECT_NAME}_config
  ${PROJECT_NAME}_bridge
  ${PROJECT_NAME}_bridge_mgr
  ${PROJECT_NAME}_bluez
  ${PROJECT_NAME}_serial
  ${PROJECT_NAME}_mesh
  ${PROJECT_NAME}_gatt
  ${PROJECT_NAME}_network
  ${PROJECT_NAME}_ros
  ${PROJECT_NAME}_peer
  ${cpp_typesupport_target}
)
target_link_libraries(service_node
  rclcpp::rclcpp ${std_msgs_TARGETS} ${std_srvs_TARGETS} ${builtin_interfaces_TARGETS} ${nav_msgs_TARGETS} ${rcl_interfaces_TARGETS} ament_index_cpp::ament_index_cpp
)

add_executable(user_node
  src/app/main_user_node.cpp
  src/app/user_overlay_node.cpp
)
target_include_directories(user_node PRIVATE
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
)
target_link_libraries(user_node
  ${PROJECT_NAME}_util
  ${PROJECT_NAME}_config
  ${cpp_typesupport_target}
)
target_link_libraries(user_node
  rclcpp::rclcpp ${std_msgs_TARGETS} ${std_srvs_TARGETS} ${builtin_interfaces_TARGETS} ament_index_cpp::ament_index_cpp
)

add_executable(tui_node
  src/app/main_tui_node.cpp
  src/app/central_client_runtime.cpp
  src/app/raw_terminal.cpp
  src/app/tui_node.cpp
)
target_include_directories(tui_node PRIVATE
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
)
target_link_libraries(tui_node
  ${PROJECT_NAME}_util
  ${PROJECT_NAME}_bluez
  ${PROJECT_NAME}_serial
  ${PROJECT_NAME}_gatt
  ${cpp_typesupport_target}
)
target_link_libraries(tui_node
  rclcpp::rclcpp
)

add_executable(mrs_uav_bluetooth_serial_proxy
  src/app/main_serial_proxy.cpp
)
set_target_properties(mrs_uav_bluetooth_serial_proxy PROPERTIES
  OUTPUT_NAME "mrs-uav-bluetooth-serial-proxy"
)

add_executable(mrs_uav_bluetooth_ssh
  src/app/main_bluetooth_ssh.cpp
)
set_target_properties(mrs_uav_bluetooth_ssh PROPERTIES
  OUTPUT_NAME "mrs-uav-bluetooth-ssh"
)

add_executable(random_odometry_publisher
  src/app/main_random_odometry_publisher.cpp
  src/app/random_odometry_publisher_node.cpp
)
target_include_directories(random_odometry_publisher PRIVATE
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
)
target_link_libraries(random_odometry_publisher
  ${PROJECT_NAME}_util
)
target_link_libraries(random_odometry_publisher
  rclcpp::rclcpp ${nav_msgs_TARGETS}
)

# =====================================================================
# Install targets
# =====================================================================

install(TARGETS
  service_node
  user_node
  tui_node
  random_odometry_publisher
  mrs_uav_bluetooth_serial_proxy
  mrs_uav_bluetooth_ssh
  DESTINATION lib/${PROJECT_NAME}
)
install(DIRECTORY include/
  DESTINATION include
)
# Python bytecode is a local validation artifact, not package data. Excluding
# cache directories also prevents stale launch files from surviving renames.
install(DIRECTORY launch config
  DESTINATION share/${PROJECT_NAME}
  PATTERN "__pycache__" EXCLUDE
)

ament_export_dependencies(rosidl_default_runtime)
ament_package()
