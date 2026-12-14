cmake_minimum_required(VERSION 3.8)
project(simple_arm_description)
find_package(ament_cmake REQUIRED)# Copy the URDF and launch scripts into the installed package.
install(DIRECTORY launch urdf
DESTINATION share/${PROJECT_NAME}
)
ament_package()
