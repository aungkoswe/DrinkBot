cmake_minimum_required(VERSION 3.8)
project(drinkbot_msgs)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  # ---- messages ----
  "msg/IngredientResult.msg"
  "msg/JarStatus.msg"
  "msg/DsStatus.msg"
  "msg/ArmStatus.msg"
  "msg/OrderStatus.msg"
  # ---- services ----
  "srv/CreateOrder.srv"
  "srv/VerifyJar.srv"
  "srv/DispenseAuthorize.srv"
  "srv/SetSafetyStop.srv"
  "srv/ResetFaults.srv"
  "srv/ClearBay.srv"
  "srv/GraspAttach.srv"
  "srv/GraspDetach.srv"
  # ---- actions ----
  "action/ProcessOrder.action"
  "action/DispenseIngredient.action"
)

ament_package()
