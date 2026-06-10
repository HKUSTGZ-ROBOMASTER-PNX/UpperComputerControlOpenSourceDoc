// Copyright 2026 pnx
// Licensed under the MIT License.

#include <memory>

#include <rclcpp/rclcpp.hpp>

#include "rm26_energy_unit_pap/rm26_energy_unit_pap.hpp"

int main(int argc, char ** argv)
{
    rclcpp::init(argc, argv);

    rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions(), 2U);
    auto node = std::make_shared<rm26_energy_unit_pap::Rm26EnergyUnitPap>();
    executor.add_node(node);
    executor.spin();

    rclcpp::shutdown();
    return 0;
}
