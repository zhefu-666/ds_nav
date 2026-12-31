cmake_minimum_required(VERSION 3.16)
project(ds_algorithm_sim_native LANGUAGES CXX)

find_package(Eigen3 REQUIRED NO_MODULE)
find_package(std_msgs REQUIRED)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(planner "${CMAKE_CURRENT_SOURCE_DIR}/../../navigation/minco_planner")
set(controller "${CMAKE_CURRENT_SOURCE_DIR}/../../navigation/minco_controller")
set(qpoases "${controller}/third_party/qpOASES")
file(GLOB qpoases_sources CONFIGURE_DEPENDS "${qpoases}/src/*.cpp")

add_library(ds_algorithm_sim_native SHARED
  native.cpp
  "${planner}/src/utils/minco.cpp"
  "${planner}/src/utils/banded_system.cpp"
  "${planner}/src/utils/trajectory.cpp"
  "${planner}/src/utils/piece.cpp"
  "${planner}/src/utils/root_finder.cpp"
  "${controller}/src/mpc_solver.cpp"
  ${qpoases_sources})
target_compile_definitions(ds_algorithm_sim_native PRIVATE __NO_COPYRIGHT__ LINUX)
target_include_directories(ds_algorithm_sim_native PRIVATE
  "${planner}/include" "${controller}/include" "${qpoases}/include"
  ${std_msgs_INCLUDE_DIRS})
target_link_libraries(ds_algorithm_sim_native PRIVATE Eigen3::Eigen)
target_link_options(ds_algorithm_sim_native PRIVATE -Wl,--no-undefined)

option(DS_ALGO_BUILD_EXTRAS "Build isolated SMAC, Kastar and ROGMap adapters" OFF)
if(DS_ALGO_BUILD_EXTRAS)
  enable_language(C)
  find_package(ament_cmake REQUIRED)
  find_package(rclcpp REQUIRED)
  find_package(rclcpp_lifecycle REQUIRED)
  find_package(visualization_msgs REQUIRED)
  find_package(pcl_conversions REQUIRED)
  find_package(PCL REQUIRED COMPONENTS common io)
  find_package(OpenMP REQUIRED)
  find_package(tf2_ros REQUIRED)
  find_package(nav_msgs REQUIRED)

  set(DS_TDT_ROOT "" CACHE PATH "Path to the approved tdt-nav-kit checkout")
  set(tdt "${DS_TDT_ROOT}/src/YAstar")
  if(NOT EXISTS "${tdt}/kinodynamicAstar.cpp" OR NOT EXISTS "${DS_TDT_ROOT}/LICENCE")
    message(FATAL_ERROR "DS_TDT_ROOT must point to the approved tdt-nav-kit source")
  endif()
  set(rog "${CMAKE_CURRENT_SOURCE_DIR}/../../perception/rog_map")
  set(compat "${CMAKE_CURRENT_SOURCE_DIR}/../../simulation_integration/ds_algorithm_compat/include")
  add_library(ds_algorithm_sim_search SHARED
    search_native.cpp
    "${planner}/src/smac_search/smac_planner_2d_simple.cpp"
    "${rog}/src/rog_map/map_query_interface.cpp"
    "${tdt}/kinodynamicAstar.cpp"
    "${tdt}/yastar.cpp")
  set_target_properties(ds_algorithm_sim_search PROPERTIES CXX_STANDARD 20)
  target_include_directories(ds_algorithm_sim_search PRIVATE
    "${compat}" "${planner}/include" "${rog}/include" "${tdt}")
  # The upstream YAstar header uses std::mutex and std::cout without their headers.
  target_compile_options(ds_algorithm_sim_search PRIVATE "-include" "mutex" "-includeiostream")
  ament_target_dependencies(ds_algorithm_sim_search
    rclcpp rclcpp_lifecycle)
  target_link_libraries(ds_algorithm_sim_search Eigen3::Eigen)
  target_link_options(ds_algorithm_sim_search PRIVATE -Wl,--no-undefined)

  # Compile the same sources privately, without the vehicle package's exported dependencies.
  file(GLOB_RECURSE rog_sources CONFIGURE_DEPENDS "${rog}/src/rog_map/*.cpp"
    "${rog}/src/rog_map_ros/*.cpp" "${rog}/include/rog_map/rog_map_core/raycaster.cpp")
  add_executable(ds_algorithm_sim_map_host map_host.cpp ${rog_sources})
  target_compile_definitions(ds_algorithm_sim_map_host PRIVATE
    QT_NO_VERSION_TAGGING USE_ROS2 ORIGIN_AT_CORNER ROOT_DIR="${rog}/")
  target_include_directories(ds_algorithm_sim_map_host PRIVATE
    "${compat}" "${rog}/include" ${PCL_INCLUDE_DIRS})
  ament_target_dependencies(ds_algorithm_sim_map_host rclcpp rclcpp_lifecycle
    tf2_ros nav_msgs visualization_msgs pcl_conversions)
  target_link_libraries(ds_algorithm_sim_map_host Eigen3::Eigen ${PCL_LIBRARIES}
    OpenMP::OpenMP_CXX yaml-cpp)
  target_link_options(ds_algorithm_sim_map_host PRIVATE -Wl,--no-undefined)
endif()
