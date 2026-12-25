cmake_minimum_required(VERSION 3.5)
project(ros2_bdi_tests)

# Default to C++20
set(CMAKE_CXX_STANDARD 20)

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(ament_cmake_auto REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)

find_package(plansys2_msgs REQUIRED)
find_package(plansys2_executor REQUIRED)
find_package(plansys2_problem_expert REQUIRED)

find_package(ros2_bdi_utils REQUIRED)
find_package(ros2_bdi_interfaces REQUIRED)
find_package(ros2_bdi_skills REQUIRED)
find_package(ros2_bdi_core REQUIRED)

# find_package(javaff_interfaces REQUIRED)

find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)


set(psys2_act_client_dep
    rclcpp
    rclcpp_action
    plansys2_msgs
    plansys2_executor
)

set(bdi_act_client_dep
  rclcpp
  rclcpp_action
  plansys2_msgs
  plansys2_executor
  ros2_bdi_interfaces
  ros2_bdi_utils
  ros2_bdi_skills
  ros2_bdi_core
  # javaff_interfaces
)

set(sensors_dep
  rclcpp
  ros2_bdi_interfaces
  ros2_bdi_utils
  ros2_bdi_skills
  ros2_bdi_core
)

add_executable(movetoward src/actions/generic_cli/generic_cli_raw/movetoward.cpp)
ament_auto_depend_on_packages(movetoward PACKAGES ${psys2_act_client_dep})

add_executable(recharge src/actions/generic_cli/generic_cli_raw/recharge.cpp)
ament_auto_depend_on_packages(recharge PACKAGES ${psys2_act_client_dep})

add_executable(doclean src/actions/cleaner_cli/cleaner_cli_raw/doclean.cpp)
ament_auto_depend_on_packages(doclean PACKAGES ${psys2_act_client_dep})

add_executable(dosweep src/actions/sweeper_cli/sweeper_cli_raw/dosweep.cpp)
ament_auto_depend_on_packages(dosweep PACKAGES ${psys2_act_client_dep})

add_executable(asksweeping src/actions/cleaner_cli/cleaner_cli_raw/asksweeping.cpp)
ament_auto_depend_on_packages(asksweeping PACKAGES ros2_bdi_interfaces ${psys2_act_client_dep})



add_executable(movetoward_bdi src/actions/generic_cli/generic_cli_bdi/movetoward.cpp)
ament_auto_depend_on_packages(movetoward_bdi PACKAGES ${bdi_act_client_dep})

add_executable(recharge_bdi src/actions/generic_cli/generic_cli_bdi/recharge.cpp)
ament_auto_depend_on_packages(recharge_bdi PACKAGES ${bdi_act_client_dep})

add_executable(doclean_bdi src/actions/cleaner_cli/cleaner_cli_bdi/doclean.cpp)
ament_auto_depend_on_packages(doclean_bdi PACKAGES ${bdi_act_client_dep})

add_executable(do_nothing_bdi src/actions/cleaner_cli/cleaner_cli_bdi/do_nothing.cpp)
ament_auto_depend_on_packages(do_nothing_bdi PACKAGES ${bdi_act_client_dep})

add_executable(asksweeping_bdi src/actions/cleaner_cli/cleaner_cli_bdi/asksweeping.cpp)
ament_auto_depend_on_packages(asksweeping_bdi PACKAGES ${bdi_act_client_dep})

add_executable(dosweep_bdi src/actions/sweeper_cli/sweeper_cli_bdi/dosweep.cpp)
ament_auto_depend_on_packages(dosweep_bdi PACKAGES ${bdi_act_client_dep})

add_executable(wp_sensor src/sensors/cleaner_cli/wp_sensor.cpp)
ament_auto_depend_on_packages(wp_sensor PACKAGES ${sensors_dep})


add_executable(pf_move src/actions/printing-floor/move.cpp)
ament_auto_depend_on_packages(pf_move PACKAGES ${bdi_act_client_dep})

add_executable(pf_docking src/actions/printing-floor/docking.cpp)
ament_auto_depend_on_packages(pf_docking PACKAGES ${bdi_act_client_dep})

add_executable(pf_printing src/actions/printing-floor/printing.cpp)
ament_auto_depend_on_packages(pf_printing PACKAGES ${bdi_act_client_dep})

add_executable(pf_recharge src/actions/printing-floor/recharge.cpp)
ament_auto_depend_on_packages(pf_recharge PACKAGES ${bdi_act_client_dep})

add_executable(pf_undocking src/actions/printing-floor/undocking.cpp)
ament_auto_depend_on_packages(pf_undocking PACKAGES ${bdi_act_client_dep})

add_executable(pf_unload_printed_docs src/actions/printing-floor/unload_printed_docs.cpp)
ament_auto_depend_on_packages(pf_unload_printed_docs PACKAGES ${bdi_act_client_dep})

add_executable(gripper_move_bdi src/actions/gripper_bdi/gripper_move.cpp)
ament_auto_depend_on_packages(gripper_move_bdi PACKAGES ${bdi_act_client_dep})

add_executable(gripper_pickup_bdi src/actions/gripper_bdi/gripper_pickup.cpp)
ament_auto_depend_on_packages(gripper_pickup_bdi PACKAGES ${bdi_act_client_dep})

add_executable(gripper_putdown_bdi src/actions/gripper_bdi/gripper_move.cpp)
ament_auto_depend_on_packages(gripper_putdown_bdi PACKAGES ${bdi_act_client_dep})

add_executable(gripper_put_on_carrier_bdi src/actions/gripper_bdi/gripper_put_on_carrier.cpp)
ament_auto_depend_on_packages(gripper_put_on_carrier_bdi PACKAGES ${bdi_act_client_dep})

add_executable(req_carrier_to_come_bdi src/actions/gripper_bdi/req_carrier_to_come.cpp)
ament_auto_depend_on_packages(req_carrier_to_come_bdi PACKAGES ${bdi_act_client_dep})

add_executable(req_carrier_to_go_bdi src/actions/gripper_bdi/req_carrier_to_go.cpp)
ament_auto_depend_on_packages(req_carrier_to_go_bdi PACKAGES ${bdi_act_client_dep})

add_executable(carrier_unload_bdi src/actions/gripper_bdi/carrier_unload.cpp)
ament_auto_depend_on_packages(carrier_unload_bdi PACKAGES ${bdi_act_client_dep})


install(TARGETS
  movetoward
  recharge
  doclean
  asksweeping
  dosweep

  movetoward_bdi
  do_nothing_bdi
  recharge_bdi
  doclean_bdi
  asksweeping_bdi
  dosweep_bdi
  wp_sensor

  pf_move
  pf_docking
  pf_printing
  pf_recharge
  pf_undocking
  pf_unload_printed_docs

  gripper_move_bdi
  gripper_pickup_bdi
  gripper_putdown_bdi
  gripper_put_on_carrier_bdi
  req_carrier_to_come_bdi
  req_carrier_to_go_bdi
  carrier_unload_bdi

  DESTINATION lib/${PROJECT_NAME}
)


install(DIRECTORY
  launch
  pddl
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
