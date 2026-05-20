/****************************************************************************
 * Copyright (c) 2024 PX4 Development Team.
 * SPDX-License-Identifier: BSD-3-Clause
 ****************************************************************************/

#include <vehicle_tracking/mode.hpp>
#include <px4_ros2/components/node_with_mode.hpp>

#include "rclcpp/rclcpp.hpp"

using MyNodeWithMode = px4_ros2::NodeWithMode<VehicleTracking>;

static const std::string kNodeName = "vehicle_tracking_node";
static const bool kEnableDebugOutput = true;

int main(int argc, char* argv[])
{
  rclcpp::init(argc, argv);

  // NodeWithMode wraps the VehicleTracking ModeBase implementation and handles
  // registration with PX4 through the px4_ros2 interface library.
  rclcpp::spin(std::make_shared<MyNodeWithMode>(kNodeName, kEnableDebugOutput));
  rclcpp::shutdown();
  return 0;
}
