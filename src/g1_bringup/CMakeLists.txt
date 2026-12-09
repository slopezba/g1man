cmake_minimum_required(VERSION 3.8)
project(g1_bringup)

find_package(ament_cmake REQUIRED)

set(description_dir "${CMAKE_CURRENT_SOURCE_DIR}/../g1pilot/description_files")
set(source_urdf "${description_dir}/urdf/g1_29dof_dx3.urdf")
set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS "${source_urdf}")
file(READ "${source_urdf}" robot)
# The source declares this fixed joint on both sides of the contour link.
# Drop the declaration immediately before the link from the installed copy.
string(REGEX REPLACE "<joint name=\"pelvis_contour_joint\"[^>]*>[^<]*<parent[^>]*/>[^<]*<child[^>]*/>[^<]*</joint>[ \t\r\n]*(<link name=\"pelvis_contour_link\">)"
  "\\1" robot "${robot}")
# Use pelvis as the root of the joint-state-driven TF tree.
string(REGEX REPLACE "  <!-- \\[CAUTION\\] uncomment when convert to mujoco -->[ \t\r\n]*" "" robot "${robot}")
string(REPLACE "<link name=\"world\"></link>" "" robot "${robot}")
string(REGEX REPLACE "<joint name=\"floating_base_joint\"[^>]*>[ \t\r\n]*<parent[^>]*/>[ \t\r\n]*<child[^>]*/>[ \t\r\n]*</joint>" "" robot "${robot}")
# The upstream description embeds a mock arm/waist system. G1System owns these interfaces.
string(REGEX REPLACE "<ros2_control[^>]*>.*</ros2_control>" "" robot "${robot}")
string(REPLACE "package://g1pilot/" "package://g1_bringup/" robot "${robot}")
file(WRITE "${CMAKE_CURRENT_BINARY_DIR}/g1_29dof_dx3.urdf" "${robot}")

string(REGEX MATCHALL "package://g1_bringup/description_files/meshes/[^\"]+" mesh_uris "${robot}")
list(REMOVE_DUPLICATES mesh_uris)
foreach(uri IN LISTS mesh_uris)
  string(REPLACE "package://g1_bringup/description_files/" "" mesh "${uri}")
  get_filename_component(mesh_dir "${mesh}" DIRECTORY)
  install(FILES "${description_dir}/${mesh}"
    DESTINATION "share/${PROJECT_NAME}/description_files/${mesh_dir}")
endforeach()

# Humble's rcl YAML parser cannot infer a type for an empty sequence.
# The bringup sets active_base_dofs as a typed parameter before configuring TPIK.
set(controller_yaml "${CMAKE_CURRENT_SOURCE_DIR}/config/g1_controllers.yaml")
set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS "${controller_yaml}")
file(READ "${controller_yaml}" controller_params)
string(REPLACE "    active_base_dofs: []\n" "" controller_params "${controller_params}")
file(WRITE "${CMAKE_CURRENT_BINARY_DIR}/g1_controllers_humble.yaml" "${controller_params}")

install(FILES "${CMAKE_CURRENT_BINARY_DIR}/g1_controllers_humble.yaml"
  DESTINATION share/${PROJECT_NAME}/config)
install(FILES "${CMAKE_CURRENT_BINARY_DIR}/g1_29dof_dx3.urdf" DESTINATION share/${PROJECT_NAME}/urdf)
install(DIRECTORY urdf config launch DESTINATION share/${PROJECT_NAME})
install(PROGRAMS static_navigator.py configure_tpik.py world_frame_publisher.py DESTINATION lib/${PROJECT_NAME})
ament_package()
