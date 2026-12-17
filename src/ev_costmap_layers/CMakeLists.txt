cmake_minimum_required(VERSION 3.8)
project(ev_costmap_layers)

find_package(ament_cmake REQUIRED)
find_package(nav2_costmap_2d REQUIRED)
find_package(pluginlib REQUIRED)

add_library(ev_costmap_layers SHARED src/static_preserving_obstacle_layer.cpp)
target_compile_features(ev_costmap_layers PUBLIC cxx_std_17)
ament_target_dependencies(ev_costmap_layers nav2_costmap_2d pluginlib)
pluginlib_export_plugin_description_file(nav2_costmap_2d plugins.xml)
install(TARGETS ev_costmap_layers LIBRARY DESTINATION lib)

ament_package()
