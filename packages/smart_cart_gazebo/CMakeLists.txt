cmake_minimum_required(VERSION 3.8)
project(smart_cart_gazebo)

find_package(ament_cmake REQUIRED)

# Install worlds, config and models directories
install(DIRECTORY worlds config models
  DESTINATION share/${PROJECT_NAME}
  OPTIONAL
)

ament_package()
