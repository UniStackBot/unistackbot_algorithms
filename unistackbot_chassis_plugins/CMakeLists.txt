cmake_minimum_required(VERSION 3.16)
project(unistackbot_chassis_plugins LANGUAGES CXX)

find_package(unistackbot_common REQUIRED)
find_package(unistackbot_contract 6 REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(yaml-cpp REQUIRED)

add_library(swerve_core STATIC
  src/swerve_kinematics.cpp
  src/swerve_trajectory_planner.cpp
  src/swerve_state_machine.cpp
  src/swerve_controller.cpp)
set_target_properties(swerve_core PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_include_directories(swerve_core PUBLIC include)
target_compile_features(swerve_core PUBLIC cxx_std_17)
target_link_libraries(swerve_core PRIVATE Eigen3::Eigen)

add_library(${PROJECT_NAME} SHARED src/swerve_chassis_plugin.cpp)
target_link_libraries(${PROJECT_NAME} PRIVATE swerve_core yaml-cpp
  unistackbot_common::unistackbot_common unistackbot_contract::unistackbot_contract)
foreach(target swerve_core ${PROJECT_NAME})
  target_compile_options(${target} PRIVATE -Wall -Wextra -Wpedantic)
endforeach()
install(TARGETS ${PROJECT_NAME} EXPORT ${PROJECT_NAME}Targets LIBRARY DESTINATION lib/unistackbot_plugins)
install(EXPORT ${PROJECT_NAME}Targets FILE ${PROJECT_NAME}Config.cmake
  NAMESPACE ${PROJECT_NAME}:: DESTINATION lib/cmake/${PROJECT_NAME})
install(DIRECTORY config DESTINATION share/${PROJECT_NAME})
install(FILES package.xml DESTINATION share/${PROJECT_NAME})

include(CTest)
if(BUILD_TESTING)
  add_executable(test_swerve_core test/test_swerve_core.cpp)
  target_link_libraries(test_swerve_core PRIVATE swerve_core)
  add_test(NAME swerve_core COMMAND test_swerve_core)

  add_executable(test_swerve_plugin test/test_swerve_plugin.cpp)
  target_link_libraries(test_swerve_plugin PRIVATE ${PROJECT_NAME}
    unistackbot_contract::unistackbot_contract ${CMAKE_DL_LIBS})
  add_test(NAME swerve_plugin COMMAND test_swerve_plugin
    "$<TARGET_FILE:${PROJECT_NAME}>" "${CMAKE_CURRENT_SOURCE_DIR}/config/r1_pro_chassis.yaml")
  foreach(target test_swerve_core test_swerve_plugin)
    target_compile_options(${target} PRIVATE -UNDEBUG -Wall -Wextra -Wpedantic)
  endforeach()
endif()
