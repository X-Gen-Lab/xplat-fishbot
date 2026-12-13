cmake_minimum_required(VERSION 3.19)
project(fishbot_bringup)
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rosgraph_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(fishbot_interfaces REQUIRED)
find_package(Python3 REQUIRED COMPONENTS Interpreter)

get_filename_component(root "${CMAKE_CURRENT_SOURCE_DIR}/../../.." ABSOLUTE)
set_property(
    DIRECTORY
    APPEND
    PROPERTY
        CMAKE_CONFIGURE_DEPENDS
            "${root}/project.json"
            "${root}/config/product.json"
            "${root}/config/product.schema.json"
            "${root}/scripts/profile.py"
            "${root}/src/app/profile.h"
            "${root}/simulation/model.h"
            "${root}/boards/fishbot_4wd_v2/pinmap.json"
            "${root}/scripts/layout.py"
            "${CMAKE_CURRENT_SOURCE_DIR}/compose.py"
            "${CMAKE_CURRENT_SOURCE_DIR}/urdf/reference.urdf"
)
execute_process(
    COMMAND "${Python3_EXECUTABLE}" -B "${root}/scripts/profile.py"
    COMMAND_ERROR_IS_FATAL ANY
)
execute_process(
    COMMAND
        "${Python3_EXECUTABLE}" -B "${CMAKE_CURRENT_SOURCE_DIR}/compose.py"
        "${CMAKE_CURRENT_BINARY_DIR}"
    OUTPUT_VARIABLE selected
    OUTPUT_STRIP_TRAILING_WHITESPACE
    COMMAND_ERROR_IS_FATAL ANY
)
add_executable(simulator simulator.cpp "${root}/simulation/plant.c" ${selected})
set_target_properties(simulator PROPERTIES C_STANDARD 99 CXX_STANDARD 17)
target_compile_options(simulator PRIVATE -Wall -Wextra -Werror)
target_include_directories(
    simulator
    PRIVATE "${root}/simulation" "${root}/src/app"
)
foreach(lib control sensing motion)
    set(component "${root}/components/${lib}")
    set_property(
        DIRECTORY
        APPEND
        PROPERTY CMAKE_CONFIGURE_DEPENDS "${component}/component.json"
    )
    target_include_directories(simulator PRIVATE "${component}/include")
endforeach()
file(READ "${root}/config/product.json" config)
string(JSON radius GET "${config}" simulation radius_m)
target_compile_definitions(simulator PRIVATE FB_SIM_RADIUS_M=${radius})
ament_target_dependencies(simulator rclcpp rosgraph_msgs sensor_msgs fishbot_interfaces)
# Humble exports its message targets separately from the mapper libraries.
find_package(slam_toolbox REQUIRED HINTS ENV AMENT_PREFIX_PATH)
find_package(Boost REQUIRED COMPONENTS serialization thread)
find_package(TBB QUIET)
set(mapper_lib "${slam_toolbox_DIR}/../../../lib")
find_library(
    slam_async
    async_slam_toolbox
    PATHS "${mapper_lib}"
    NO_DEFAULT_PATH
    REQUIRED
)
find_library(
    slam_common
    toolbox_common
    PATHS "${mapper_lib}"
    NO_DEFAULT_PATH
    REQUIRED
)
find_library(
    slam_karto
    kartoSlamToolbox
    PATHS "${mapper_lib}"
    NO_DEFAULT_PATH
    REQUIRED
)
add_executable(virtual_slam virtual_slam.cpp)
set_target_properties(virtual_slam PROPERTIES CXX_STANDARD 17)
target_compile_options(virtual_slam PRIVATE -Wall -Wextra -Werror)
ament_target_dependencies(virtual_slam rclcpp slam_toolbox)
target_link_libraries(
    virtual_slam
    ${slam_async}
    ${slam_common}
    ${slam_karto}
    Boost::serialization
    Boost::thread
)
if(TARGET TBB::tbb)
    target_link_libraries(virtual_slam TBB::tbb)
endif()
install(TARGETS simulator virtual_slam DESTINATION lib/${PROJECT_NAME})
install(FILES lifecycle.py DESTINATION lib/${PROJECT_NAME})
install(PROGRAMS bridge.py DESTINATION lib/${PROJECT_NAME} RENAME bridge)
install(
    PROGRAMS diagnostics.py
    DESTINATION lib/${PROJECT_NAME}
    RENAME diagnostics
)
install(DIRECTORY launch config DESTINATION share/${PROJECT_NAME})
install(
    DIRECTORY "${CMAKE_CURRENT_BINARY_DIR}/urdf"
    DESTINATION share/${PROJECT_NAME}
)
ament_package()
