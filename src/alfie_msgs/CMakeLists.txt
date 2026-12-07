cmake_minimum_required(VERSION 3.5)
project(alfie_msgs)

# Default to C99
if(NOT CMAKE_C_STANDARD)
  set(CMAKE_C_STANDARD 99)
endif()

# Default to C++14
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 14)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # the following line skips the linter which checks for copyrights
  # uncomment the line when a copyright and license is not present in all source files
  #set(ament_cmake_copyright_FOUND TRUE)
  # the following line skips cpplint (only works in a git repo)
  # uncomment the line when this package is not in a git repo
  #set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

find_package(rosidl_default_generators REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/ServoMemoryMap.msg"
  "msg/SpeechRequest.msg"
  "msg/Speaking.msg"
  "msg/AudioFrame.msg"
  "msg/ASRResult.msg"
  "msg/RobotLowState.msg"
  "msg/RobotLowCmd.msg"
  "msg/JetsonState.msg"
  "msg/MotorState.msg"
  "msg/ServoState.msg"
  "msg/ServoCmd.msg"
  "msg/HeadCmd.msg"
  "msg/HeadState.msg"
  "msg/EyeCmd.msg"
  "msg/ArmCmd.msg"
  "msg/ArmState.msg"
  "msg/ImuState.msg"
  "msg/BackCmd.msg"
  "msg/BackState.msg"
  "msg/MecanumState.msg"
  "msg/Doa.msg"
  "msg/LedCommand.msg"
  "msg/Detection.msg"
  "msg/Detections.msg"
  "msg/Face.msg"
  "msg/Faces.msg"
  "msg/Pet.msg"
  "msg/Pets.msg"
  "msg/Body.msg"
  "msg/Bodies.msg"
  "msg/SoundEvent.msg"
  "srv/ServoService.srv"
  "srv/EnrollSpeaker.srv"
  "srv/BackRequestCalibration.srv"
  "srv/Detect.srv"
  "srv/EnrollFace.srv"
  "srv/RenamePerson.srv"
  DEPENDENCIES std_msgs sensor_msgs geometry_msgs
 )

ament_package()
