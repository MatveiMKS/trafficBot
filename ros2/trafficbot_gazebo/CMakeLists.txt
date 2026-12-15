cmake_minimum_required(VERSION 3.5)
project(trafficbot_gazebo)

find_package(ament_cmake REQUIRED)

install(DIRECTORY launch worlds params models rviz
  DESTINATION share/${PROJECT_NAME}/
)

install(PROGRAMS scripts/traffic_light_sim.py scripts/ground_truth_detector.py
  scripts/dataset_collector.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
