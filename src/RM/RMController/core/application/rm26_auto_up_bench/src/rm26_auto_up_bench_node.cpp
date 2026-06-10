// Copyright 2026 pnx
// Licensed under the MIT License.

#include <memory>

#include <rclcpp/rclcpp.hpp>

#include "rm26_auto_up_bench/rm26_auto_up_bench.hpp"

int main(int argc, char ** argv)
{
    rclcpp::init(argc, argv);

    rclcpp::executors::MultiThreadedExecutor executor;
    auto node = std::make_shared<rm26_auto_up_bench::Rm26AutoUpBench>();
    executor.add_node(node);
    executor.spin();

    rclcpp::shutdown();
    return 0;
}
