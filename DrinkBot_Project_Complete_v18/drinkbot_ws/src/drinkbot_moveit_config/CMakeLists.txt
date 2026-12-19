cmake_minimum_required(VERSION 3.8)
project(drinkbot_moveit_config)

find_package(ament_cmake REQUIRED)

install(DIRECTORY config launch
  DESTINATION share/${PROJECT_NAME}
)

# MoveItConfigsBuilder reads this from the installed share dir to infer the
# SRDF path without printing "Cannot infer SRDF" warnings.
install(FILES .setup_assistant
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
