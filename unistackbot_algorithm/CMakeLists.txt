cmake_minimum_required(VERSION 3.8)
project(unistackbot_algorithm)

# colcon 不传 BUILD_TYPE 时默认无优化, 求解器热路径不可接受
if(NOT CMAKE_BUILD_TYPE)
	set(CMAKE_BUILD_TYPE RelWithDebInfo CACHE STRING "" FORCE)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
	add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)

find_package(unistackbot_contract REQUIRED)
ament_export_dependencies(unistackbot_contract)
ament_export_include_directories(include)

option(UNISTACKBOT_ALGORITHM_BUILD_FK "Build urdf_fk FK tool (requires KDL/urdfdom)" ON)

if(UNISTACKBOT_ALGORITHM_BUILD_FK)
	find_package(orocos_kdl_vendor REQUIRED)
	find_package(orocos_kdl REQUIRED)
	find_package(urdf REQUIRED)
	find_package(urdfdom REQUIRED)
	find_package(Eigen3 REQUIRED)
	find_package(kdl_parser REQUIRED)
endif()

if(UNISTACKBOT_ALGORITHM_BUILD_FK)
	add_library(${PROJECT_NAME} SHARED
		urdf_fk/urdf_fk.cpp
	)
	target_include_directories(${PROJECT_NAME} PUBLIC
		$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}>
		$<INSTALL_INTERFACE:include>
	)
	target_compile_features(${PROJECT_NAME} PUBLIC cxx_std_17)
	ament_target_dependencies(${PROJECT_NAME}
		urdf urdfdom orocos_kdl kdl_parser
	)
	target_link_libraries(${PROJECT_NAME} Eigen3::Eigen unistackbot_contract::unistackbot_contract)

	install(TARGETS ${PROJECT_NAME}
		EXPORT export_${PROJECT_NAME}
		ARCHIVE DESTINATION lib
		LIBRARY DESTINATION lib
		RUNTIME DESTINATION bin
	)
	ament_export_libraries(${PROJECT_NAME})
	ament_export_targets(export_${PROJECT_NAME})
	# 传递依赖导出 (2026-11-02 外部包 dogfood 实锤): imported target 的 INTERFACE 带着
	# urdf/urdfdom/KDL 链接依赖出仓, 不导出 dependencies 则外部消费方 find_package 缺传递包
	ament_export_dependencies(orocos_kdl_vendor orocos_kdl urdf urdfdom kdl_parser)
endif()

install(DIRECTORY ik_solver ik_result whole_body base_kinematics chassis
  DESTINATION include FILES_MATCHING PATTERN "*.hpp")
if(UNISTACKBOT_ALGORITHM_BUILD_FK)
  install(DIRECTORY urdf_fk DESTINATION include FILES_MATCHING PATTERN "*.hpp")
endif()

if(BUILD_TESTING)
	find_package(ament_lint_auto REQUIRED)
	ament_lint_auto_find_test_dependencies()
endif()

ament_package()
