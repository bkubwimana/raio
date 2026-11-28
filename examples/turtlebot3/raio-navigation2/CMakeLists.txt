cmake_minimum_required(VERSION 3.24)
project(raio_navigation2 LANGUAGES C CXX)
include(FetchContent)

FetchContent_Declare(navigation2
  URL https://codeload.github.com/ros-navigation/navigation2/tar.gz/refs/tags/1.3.14
  URL_HASH SHA256=fc2c952ce93629e5d046adef18edacc841556f8bdb92b6c8cd85a9fe8ed8a7a4
  DOWNLOAD_EXTRACT_TIMESTAMP TRUE)
FetchContent_MakeAvailable(navigation2)
set(amcl "${navigation2_SOURCE_DIR}/nav2_amcl")
set(navfn "${navigation2_SOURCE_DIR}/nav2_navfn_planner")

# Remove the ROS logging include and the plugin registration from build copies.
# The numerical implementations and original source notices remain intact.
file(READ "${navfn}/src/navfn.cpp" planner)
string(REPLACE "#include \"rclcpp/rclcpp.hpp\""
  "#define RCLCPP_DEBUG(...) ((void)0)" planner "${planner}")
file(WRITE "${CMAKE_CURRENT_BINARY_DIR}/navfn.cpp" "${planner}")
file(READ "${amcl}/src/motion_model/differential_motion_model.cpp" motion)
string(REPLACE "#include <pluginlib/class_list_macros.hpp>" "" motion "${motion}")
string(REPLACE "PLUGINLIB_EXPORT_CLASS(nav2_amcl::DifferentialMotionModel, nav2_amcl::MotionModel)"
  "" motion "${motion}")
file(WRITE "${CMAKE_CURRENT_BINARY_DIR}/motion.cpp" "${motion}")

add_library(raio_nav2 SHARED
  bindings.cpp
  "${CMAKE_CURRENT_BINARY_DIR}/navfn.cpp"
  "${CMAKE_CURRENT_BINARY_DIR}/motion.cpp"
  "${amcl}/src/pf/pf.c"
  "${amcl}/src/pf/pf_kdtree.c"
  "${amcl}/src/pf/pf_pdf.c"
  "${amcl}/src/pf/pf_vector.c"
  "${amcl}/src/pf/eig3.c"
  "${amcl}/src/map/map.c"
  "${amcl}/src/map/map_cspace.cpp"
  "${amcl}/src/sensors/laser/laser.cpp"
  "${amcl}/src/sensors/laser/likelihood_field_model.cpp")
target_compile_features(raio_nav2 PRIVATE cxx_std_17)
target_compile_definitions(raio_nav2 PRIVATE HAVE_DRAND48)
target_include_directories(raio_nav2 PRIVATE "${amcl}/include" "${navfn}/include"
  "${navigation2_SOURCE_DIR}/nav2_core/include")
target_link_libraries(raio_nav2 PRIVATE m)
install(TARGETS raio_nav2 LIBRARY DESTINATION raio_navigation2)
install(FILES "${navigation2_SOURCE_DIR}/LICENSE" LICENSE.LGPL-2.1
  DESTINATION raio_navigation2/licenses)
install(DIRECTORY "${amcl}/include/" "${navfn}/include/"
  DESTINATION raio_navigation2/licenses/headers FILES_MATCHING PATTERN "*.hpp")
install(DIRECTORY "${amcl}/src/pf/" "${amcl}/src/map/" "${amcl}/src/sensors/"
  DESTINATION raio_navigation2/licenses/source
  FILES_MATCHING PATTERN "*.c" PATTERN "*.cpp")
install(FILES "${navfn}/src/navfn.cpp" "${amcl}/src/motion_model/differential_motion_model.cpp"
  "${navigation2_SOURCE_DIR}/nav2_core/include/nav2_core/planner_exceptions.hpp"
  DESTINATION raio_navigation2/licenses/source)

find_package(Python3 REQUIRED COMPONENTS Interpreter)
set(costmap "${navigation2_SOURCE_DIR}/nav2_costmap_2d")
set(port_headers "${CMAKE_CURRENT_BINARY_DIR}/portable")
set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS prepare_costmap.py)
execute_process(COMMAND "${Python3_EXECUTABLE}" "${CMAKE_CURRENT_SOURCE_DIR}/prepare_costmap.py"
  "${costmap}" "${port_headers}" COMMAND_ERROR_IS_FATAL ANY)
target_sources(raio_nav2 PRIVATE costmap_bindings.cpp "${costmap}/src/costmap_2d.cpp")
target_include_directories(raio_nav2 PRIVATE "${port_headers}"
  "${CMAKE_CURRENT_SOURCE_DIR}" "${costmap}/include" "${navigation2_SOURCE_DIR}/nav2_util/include")
install(FILES "${costmap}/src/costmap_2d.cpp" "${costmap}/plugins/inflation_layer.cpp"
  "${costmap}/include/nav2_costmap_2d/costmap_2d.hpp"
  "${costmap}/include/nav2_costmap_2d/cost_values.hpp"
  "${costmap}/include/nav2_costmap_2d/inflation_layer.hpp"
  "${navigation2_SOURCE_DIR}/nav2_util/include/nav2_util/occ_grid_values.hpp"
  DESTINATION raio_navigation2/licenses/source/costmap)

set(smoother_source "${navigation2_SOURCE_DIR}/nav2_velocity_smoother/src/velocity_smoother.cpp")
set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS prepare_smoother.py)
execute_process(COMMAND "${Python3_EXECUTABLE}" "${CMAKE_CURRENT_SOURCE_DIR}/prepare_smoother.py"
  "${smoother_source}" "${port_headers}/smoother_upstream.inc" COMMAND_ERROR_IS_FATAL ANY)
target_sources(raio_nav2 PRIVATE smoother_bindings.cpp)
install(FILES "${smoother_source}" DESTINATION raio_navigation2/licenses/source/smoother)

set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS prepare_observation_layers.py)
execute_process(COMMAND "${Python3_EXECUTABLE}" "${CMAKE_CURRENT_SOURCE_DIR}/prepare_observation_layers.py"
  "${navigation2_SOURCE_DIR}" "${port_headers}" COMMAND_ERROR_IS_FATAL ANY)
target_sources(raio_nav2 PRIVATE observation_bindings.cpp
  "${port_headers}/voxel_grid.cpp" "${port_headers}/layered_costmap.cpp")
install(FILES "${costmap}/plugins/obstacle_layer.cpp" "${costmap}/plugins/voxel_layer.cpp"
  "${costmap}/src/layered_costmap.cpp" "${costmap}/src/costmap_layer.cpp" "${costmap}/src/footprint.cpp"
  "${costmap}/include/nav2_costmap_2d/layered_costmap.hpp"
  "${costmap}/include/nav2_costmap_2d/costmap_math.hpp"
  "${costmap}/include/nav2_costmap_2d/voxel_layer.hpp"
  "${navigation2_SOURCE_DIR}/nav2_voxel_grid/src/voxel_grid.cpp"
  "${navigation2_SOURCE_DIR}/nav2_voxel_grid/include/nav2_voxel_grid/voxel_grid.hpp"
  DESTINATION raio_navigation2/licenses/source/costmap_observations)
target_sources(raio_nav2 PRIVATE "${costmap}/src/costmap_math.cpp")
if(CMAKE_SYSTEM_NAME STREQUAL "Linux")
  target_link_options(raio_nav2 PRIVATE "LINKER:--no-undefined")
endif()
install(FILES "${costmap}/src/costmap_math.cpp" DESTINATION raio_navigation2/licenses/source/costmap_observations)
install(FILES "${costmap}/plugins/static_layer.cpp" DESTINATION raio_navigation2/licenses/source/costmap_observations)
