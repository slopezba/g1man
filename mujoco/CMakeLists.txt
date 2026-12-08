cmake_minimum_required(VERSION 3.8)
project(g1_sim)

find_package(ament_cmake REQUIRED)

install(DIRECTORY simulator launch
  DESTINATION share/${PROJECT_NAME}
  PATTERN "__pycache__" EXCLUDE
  PATTERN "MUJOCO_LOG.TXT" EXCLUDE
)
install(FILES
  G1JointBridge.py
  g1_actions.py
  mirror_arm.py
  moveit_brain.py
  run_sim_ai_g1.py
  vision.py
  fastsac_g1_29dof.onnx
  left_arm_safe_zone.json
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
