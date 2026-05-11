/*
 * Copyright (C) 2026, MASC.
 * @Description: Main entry for the MASC chassis ROS driver.
 */
#include <clocale>
#include <memory>

#include "masc_chassis_ros_driver/chassis_ros_driver_node.hpp"
#include "masc_chassis_ros_driver/ros_api.hpp"

int main(int argc, char *argv[]) {
    if (std::setlocale(LC_ALL, "") == nullptr) {
        std::setlocale(LC_ALL, "C.UTF-8");
    }

    masc_chassis_ros_driver::RosInit(argc, argv);
    masc_chassis_ros_driver::RosNodePtr node;

#if defined(MASC_CHASSIS_USE_ROS2)
    node = std::make_shared<masc_chassis_ros_driver::ChassisRosDriverNode>(
        rclcpp::NodeOptions());
#else
    node = std::make_shared<masc_chassis_ros_driver::ChassisRosDriverNode>();
#endif

    masc_chassis_ros_driver::RosSpin(node);
    masc_chassis_ros_driver::RosShutdown();
    return 0;
}
