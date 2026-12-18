cmake_minimum_required(VERSION 3.8)
project(detroit_arm_description)

find_package(ament_cmake REQUIRED)

# Description-only package: install the URDF, meshes, config, launch files,
# documentation and maintenance scripts into share/detroit_arm_description so
# that `package://` and `get_package_share_directory()` resolve at runtime.
install(DIRECTORY config
  DESTINATION share/${PROJECT_NAME}
)

install(DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}
)

install(DIRECTORY meshes
  DESTINATION share/${PROJECT_NAME}
)

install(DIRECTORY urdf
  DESTINATION share/${PROJECT_NAME}
)

install(DIRECTORY docs
  DESTINATION share/${PROJECT_NAME}
)

install(DIRECTORY scripts
  DESTINATION share/${PROJECT_NAME}
  USE_SOURCE_PERMISSIONS
  PATTERN "__pycache__" EXCLUDE
  PATTERN "*.pyc" EXCLUDE
)

install(FILES README.md
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
