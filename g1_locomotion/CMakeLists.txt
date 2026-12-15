  cmake_minimum_required(VERSION 3.12)
  project(g1_locomotion)

  set(CMAKE_CXX_STANDARD 20)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
  set(CMAKE_CXX_EXTENSIONS OFF)

  if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
    add_compile_options(-Wall -Wextra -Wpedantic)
  endif()

  # find dependencies
  find_package(ament_cmake REQUIRED)
  find_package(rclcpp REQUIRED)
  find_package(geometry_msgs REQUIRED)
  find_package(sensor_msgs REQUIRED)
  find_package(nav_msgs REQUIRED)
  find_package(std_msgs REQUIRED)
  find_package(tf2 REQUIRED)
  find_package(ament_index_cpp REQUIRED)
  find_package(rosidl_default_generators REQUIRED)
  find_package(yaml-cpp REQUIRED)

  if(TARGET yaml-cpp::yaml-cpp)
    set(policy_yaml_target yaml-cpp::yaml-cpp)
  else()
    set(policy_yaml_target yaml-cpp)
  endif()

  set(dependencies
    rclcpp
    geometry_msgs
    sensor_msgs
    nav_msgs
    std_msgs
    tf2
    ament_index_cpp
  )
  include_directories(include)

  rosidl_generate_interfaces(${PROJECT_NAME}_interfaces
    "msg/PolicyList.msg"
    LIBRARY_NAME ${PROJECT_NAME}
  )

  rosidl_get_typesupport_target(policy_typesupport_target
    ${PROJECT_NAME}_interfaces
    "rosidl_typesupport_cpp"
  )

  add_library(${PROJECT_NAME} SHARED 
    src/g1_locomotion/Inference.cpp
    src/g1_locomotion/Policy_manager.cpp
    src/g1_locomotion/Random_movement.cpp
    src/g1_locomotion/Navigation.cpp
    src/g1_locomotion/Move_box.cpp
  )

  
  target_include_directories(${PROJECT_NAME} PUBLIC /usr/local/include)

  target_link_libraries(${PROJECT_NAME} PUBLIC
    rclcpp::rclcpp
    ${geometry_msgs_TARGETS}
    ${sensor_msgs_TARGETS}
    ${nav_msgs_TARGETS}
    ${std_msgs_TARGETS}
    tf2::tf2
    ament_index_cpp::ament_index_cpp
    /usr/local/lib/libonnxruntime.so
    "${policy_typesupport_target}"
    ${policy_yaml_target}
  )

  add_executable(g1_locomotion_main src/g1_locomotion_main.cpp)
  add_executable(random_movement_main src/random_movement_main.cpp)
  add_executable(navigation_main src/navigation_main.cpp)
  add_executable(move_box_main src/move_box_main.cpp)
  add_executable(policy_manager_main src/policy_manager_main.cpp)

  foreach(node IN ITEMS
    g1_locomotion_main
    random_movement_main
    navigation_main
    move_box_main
    policy_manager_main
  )
    target_link_libraries(${node} PRIVATE ${PROJECT_NAME})
  endforeach()

  install(TARGETS
      ${PROJECT_NAME}
      g1_locomotion_main
      random_movement_main
      navigation_main
      move_box_main
      policy_manager_main
      ARCHIVE DESTINATION lib
      LIBRARY DESTINATION lib
      RUNTIME DESTINATION lib/${PROJECT_NAME}
  )

  install(DIRECTORY include/
    DESTINATION include/
  )

  install(DIRECTORY 
    policies
    launch
    config
    scripts
    DESTINATION share/${PROJECT_NAME}
  )

  install(PROGRAMS
    scripts/policy_selector.py
    DESTINATION lib/${PROJECT_NAME}
  )

  ament_export_include_directories(include)
  ament_export_libraries(${PROJECT_NAME})
  ament_export_dependencies(${dependencies})
  ament_export_dependencies(rosidl_default_runtime)

  ament_package()
