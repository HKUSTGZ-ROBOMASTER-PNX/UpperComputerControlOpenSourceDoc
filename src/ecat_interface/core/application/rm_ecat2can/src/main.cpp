/*
** Copyright (2019-2020) Robotics Systems Lab - ETH Zurich:
** Markus Staeuble, Jonas Junger, Johannes Pankert, Philipp Leemann,
** Tom Lankhorst, Samuel Bachmann, Gabriel Hottiger, Lennert Nachtigall,
** Mario Mauerer, Remo Diethelm
**
** This file is part of the soem_interface_rsl.
**
** The soem_interface_rsl is free software: you can redistribute it and/or modify
** it under the terms of the GNU General Public License as published by
** the Free Software Foundation, either version 3 of the License, or
** (at your option) any later version.
**
** The seom_interface is distributed in the hope that it will be useful,
** but WITHOUT ANY WARRANTY; without even the implied warranty of
** MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
** GNU General Public License for more details.
**
** You should have received a copy of the GNU General Public License
** along with the soem_interface_rsl.  If not, see <https://www.gnu.org/licenses/>.
*/

#include <rm_ecat2can/rm_ecat2can.hpp>
#include <soem_interface_rsl/EthercatBusBase.hpp>
#include <soem_rsl/soem_rsl/ethercattype.h>

#include <thread>

#include <sched.h>
#include <iostream>
#include <unistd.h>
#include <cstring>
#include <cerrno>

// This shows a minimal example on how to use the soem_interface_rsl library.
// Keep in mind that this is non-working example code, with only minimal error handling

std::atomic<bool> run_loop{true};

void signalHandler(int signum)
{
    std::cout << "Interrupt signal (" << signum << ") received.\n";
    run_loop.store(false);
}

int main(int argc, char **argv)
{

  rclcpp::init(argc, argv);

  auto node_ = std::make_shared<RM_ECAT2CAN::Ethercat2CanMaster>("rm_ecat2can_master");

  rclcpp::spin(node_);
  rclcpp::shutdown();

  return 0;
}
