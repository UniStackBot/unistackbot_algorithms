cmake_minimum_required(VERSION 3.16)
project(unistackbot_wbc_plugins LANGUAGES CXX)

if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE RelWithDebInfo CACHE STRING "Build type" FORCE)
endif()

set(UNISTACKBOT_BUILD_PINOCCHIO_WBC "AUTO" CACHE STRING "Build Pinocchio WBC plugins (AUTO, ON, OFF)")
set_property(CACHE UNISTACKBOT_BUILD_PINOCCHIO_WBC PROPERTY STRINGS AUTO ON OFF)

find_package(unistackbot_common REQUIRED)
find_package(unistackbot_contract 6 REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(yaml-cpp REQUIRED)

if(UNISTACKBOT_BUILD_PINOCCHIO_WBC STREQUAL "OFF")
  message(STATUS "unistackbot_wbc_plugins: disabled via UNISTACKBOT_BUILD_PINOCCHIO_WBC=OFF")
  install(FILES package.xml DESTINATION share/${PROJECT_NAME})
  return()
endif()

# Locate Pinocchio C++ core + URDF parser directly to avoid ROS Humble pinocchioConfig.cmake
# pulling unrelated Python/eigenpy and coal/octomap targets that emit warnings or missing aliases.
set(_PIN_HINTS /opt/ros/humble /usr/local /usr)
find_path(PINOCCHIO_INCLUDE_DIR
  NAMES pinocchio/algorithm/model.hpp
  HINTS ${_PIN_HINTS}
  PATH_SUFFIXES include)
find_library(PINOCCHIO_DEFAULT_LIB
  NAMES pinocchio_default pinocchio
  HINTS ${_PIN_HINTS}
  PATH_SUFFIXES lib lib/x86_64-linux-gnu)
find_library(PINOCCHIO_PARSERS_LIB
  NAMES pinocchio_parsers
  HINTS ${_PIN_HINTS}
  PATH_SUFFIXES lib lib/x86_64-linux-gnu)
find_path(URDFDOM_HEADERS_DIR
  NAMES urdf_model/model.h
  HINTS ${_PIN_HINTS}
  PATH_SUFFIXES include/urdfdom_headers include)
find_library(URDFDOM_MODEL_LIB
  NAMES urdfdom_model
  HINTS ${_PIN_HINTS}
  PATH_SUFFIXES lib lib/x86_64-linux-gnu)
find_library(URDFDOM_WORLD_LIB
  NAMES urdfdom_world
  HINTS ${_PIN_HINTS}
  PATH_SUFFIXES lib lib/x86_64-linux-gnu)

set(_HAVE_PINOCCHIO FALSE)
if(PINOCCHIO_INCLUDE_DIR AND PINOCCHIO_DEFAULT_LIB AND URDFDOM_HEADERS_DIR AND URDFDOM_MODEL_LIB)
  set(_HAVE_PINOCCHIO TRUE)
endif()

if(NOT _HAVE_PINOCCHIO)
  if(UNISTACKBOT_BUILD_PINOCCHIO_WBC STREQUAL "ON")
    message(FATAL_ERROR "unistackbot_wbc_plugins: Pinocchio C++ libraries/headers not found")
  else()
    message(STATUS "unistackbot_wbc_plugins: Pinocchio not found; skipping WBC build (AUTO)")
    install(FILES package.xml DESTINATION share/${PROJECT_NAME})
    return()
  endif()
endif()

find_package(Boost REQUIRED COMPONENTS filesystem serialization)

add_library(wbc_pinocchio INTERFACE)
target_include_directories(wbc_pinocchio SYSTEM INTERFACE
  "${PINOCCHIO_INCLUDE_DIR}"
  "${URDFDOM_HEADERS_DIR}")
if(EXISTS "${PINOCCHIO_INCLUDE_DIR}/pinocchio/deprecated")
  target_include_directories(wbc_pinocchio SYSTEM INTERFACE
    "${PINOCCHIO_INCLUDE_DIR}/pinocchio/deprecated")
endif()
target_compile_definitions(wbc_pinocchio INTERFACE
  BOOST_MPL_LIMIT_LIST_SIZE=30
  BOOST_MPL_LIMIT_VECTOR_SIZE=30
  BOOST_MPL_CFG_NO_PREPROCESSED_HEADERS
  BOOST_FUSION_INVOKE_MAX_ARITY=12
  PINOCCHIO_ENABLE_TEMPLATE_INSTANTIATION
  PINOCCHIO_WITH_URDFDOM
  PINOCCHIO_URDFDOM_HEADERS_MAJOR_VERSION=1
  PINOCCHIO_URDFDOM_HEADERS_MINOR_VERSION=0
  PINOCCHIO_URDFDOM_HEADERS_PATCH_VERSION=6)
target_link_libraries(wbc_pinocchio INTERFACE
  Eigen3::Eigen
  Boost::filesystem
  Boost::serialization
  "${PINOCCHIO_DEFAULT_LIB}"
  "${URDFDOM_MODEL_LIB}")
if(PINOCCHIO_PARSERS_LIB)
  target_link_libraries(wbc_pinocchio INTERFACE "${PINOCCHIO_PARSERS_LIB}")
endif()
if(URDFDOM_WORLD_LIB)
  target_link_libraries(wbc_pinocchio INTERFACE "${URDFDOM_WORLD_LIB}")
endif()

add_library(wbc_core STATIC
  src/qp_solver.cpp
  src/collision_constraints.cpp
  src/wbc_solver.cpp
  src/motion_planner.cpp)
set_target_properties(wbc_core PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_include_directories(wbc_core BEFORE PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
  $<TARGET_PROPERTY:unistackbot_common::ruckig,INTERFACE_INCLUDE_DIRECTORIES>)
target_compile_features(wbc_core PUBLIC cxx_std_17)
target_link_libraries(wbc_core PUBLIC
  unistackbot_common::ruckig
  unistackbot_common::unistackbot_common
  wbc_pinocchio)

add_library(${PROJECT_NAME} SHARED src/wbc_arm_plugin.cpp)
target_link_libraries(${PROJECT_NAME} PRIVATE
  wbc_core
  yaml-cpp
  unistackbot_common::unistackbot_common
  unistackbot_contract::unistackbot_contract)

foreach(target wbc_core ${PROJECT_NAME})
  target_compile_options(${target} PRIVATE -Wall -Wextra -Wpedantic)
endforeach()

install(TARGETS ${PROJECT_NAME} EXPORT ${PROJECT_NAME}Targets LIBRARY DESTINATION lib/unistackbot_plugins)
install(EXPORT ${PROJECT_NAME}Targets FILE ${PROJECT_NAME}Config.cmake
  NAMESPACE ${PROJECT_NAME}:: DESTINATION lib/cmake/${PROJECT_NAME})
install(DIRECTORY config DESTINATION share/${PROJECT_NAME})
install(FILES package.xml DESTINATION share/${PROJECT_NAME})

include(CTest)
if(BUILD_TESTING)
  add_executable(test_qp_solver test/test_qp_solver.cpp)
  target_link_libraries(test_qp_solver PRIVATE wbc_core)
  add_test(NAME wbc_qp_solver COMMAND test_qp_solver)

  add_executable(test_wbc_core test/test_wbc_core.cpp)
  target_link_libraries(test_wbc_core PRIVATE wbc_core)
  add_test(NAME wbc_core COMMAND test_wbc_core)

  add_executable(test_wbc_plugin test/test_wbc_plugin.cpp)
  target_link_libraries(test_wbc_plugin PRIVATE ${PROJECT_NAME}
    wbc_core
    unistackbot_contract::unistackbot_contract
    ${CMAKE_DL_LIBS})
  add_test(NAME wbc_plugin COMMAND test_wbc_plugin
    "$<TARGET_FILE:${PROJECT_NAME}>"
    "${CMAKE_CURRENT_SOURCE_DIR}/config/r1_pro_upper_body.yaml")

  foreach(target test_qp_solver test_wbc_core test_wbc_plugin)
    target_compile_options(${target} PRIVATE -UNDEBUG -Wall -Wextra -Wpedantic)
  endforeach()
endif()
