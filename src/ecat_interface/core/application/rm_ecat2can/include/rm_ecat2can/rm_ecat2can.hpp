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

#pragma once

#include <soem_interface_rsl/EthercatBusBase.hpp>
#include <soem_interface_rsl/EthercatSlaveBase.hpp>

#include "candriver/candriver.hpp"
#include "realtime_tools/realtime_buffer.hpp"
#include "rclcpp/rclcpp.hpp"

#include "rm_ecat2can/master_config.hpp"
#include "rm_ecat2can/slave_config.hpp"

#include "realtime_tools/realtime_publisher.hpp"
#include "std_msgs/msg/int32.hpp"
#include "std_srvs/srv/trigger.hpp"

#include <atomic>
#include <map>
#include <mutex>
#include <memory>
#include <string>
#include <unordered_map>
#include <vector>

#define RX_PDO_ID 0x6000
#define TX_PDO_ID 0x7000

namespace RM_ECAT2CAN
{

  class CanManager;

  struct can_frame_struct
  {
    uint8_t can_channel;  // CAN通道号
    uint32_t std_id : 11; // 标准帧ID
    uint16_t dlc : 4;     // 数据长度
    uint8_t data[8];      // 数据
  } __attribute__((packed));

  struct ecat2can_tx_rx_message
  {
    uint8_t command;     // 命令字
    uint8_t frame_count; // 有效数据帧数
    uint8_t reserved[3];
    can_frame_struct can_frames[17];
  } __attribute__((packed));

  enum class Ecat2Can_Command : uint8_t
  {
    LOOP_TEST = 0x00, // 回环模式，即接收到的消息原封不动发回去
    WORK_MODE = 0x01, // 工作模式，即正常转运can消息
    HW_RESET = 0x02,  // 模块硬件重启复位
    ONLY_FDB = 0x03,  // 只发送从站收到的can反馈，不发送主站消息
  };

  struct RxPdo
  {
    float command1 = 0.0;
    float command2 = 0.0;
  } __attribute__((packed));

  using CanDriver = RM_communication::CanDriver;

  struct CanFrames
  {
    std::vector<can_frame> frames;
    std::chrono::high_resolution_clock::time_point timestamp;
    CanFrames(){
      timestamp = std::chrono::high_resolution_clock::now();
    }
  };

  // ------------------------slave------------------------------

  class Ethercat2CanSlave : public soem_interface_rsl::EthercatSlaveBase
  {
  public:
    Ethercat2CanSlave(const std::string &name, soem_interface_rsl::EthercatBusBase *bus, const uint32_t address, rm_ecat2can_slave::Params params);
    ~Ethercat2CanSlave() override = default;

    std::string getName() const override { return name_; }

    bool startup() override;
    void updateRead() override;
    void updateWrite() override;
    void shutdown() override;

    PdoInfo getCurrentPdoInfo() const override { return pdoInfo_; }

    void sendReset();
    
  private:
    const std::string name_;
    PdoInfo pdoInfo_;
    ecat2can_tx_rx_message reading_;
    ecat2can_tx_rx_message command_;

    std::map<int, std::unique_ptr<CanDriver>> can_drivers_;
    const int MAXCANRXTXMSGSIZE = 17;

    int can_channel_num_;

    int pre_frame_count = 0;

    std::atomic<bool> reset_requested_{false};

    rm_ecat2can_slave::Params params_;

  };

  // ------------------------master------------------------------

  class Ethercat2CanMaster : public rclcpp::Node
  {
  public:
    Ethercat2CanMaster(const std::string &node_name, const rclcpp::NodeOptions &options = rclcpp::NodeOptions());
    ~Ethercat2CanMaster() override ;
  
  private:
    rm_ecat2can_master::Params params_;
    std::unique_ptr<soem_interface_rsl::EthercatBusBase> bus_ = nullptr;

    std::shared_ptr<rclcpp::Rate> communicate_rate_;

    realtime_tools::RealtimePublisher<std_msgs::msg::Int32>::SharedPtr read_time_publisher_;
    realtime_tools::RealtimePublisher<std_msgs::msg::Int32>::SharedPtr write_time_publisher_;

    int loop_loss_counter_ = 0;
    const int LOOP_LOSS_THRESHOLD = 100;

    std::unordered_map<std::string, std::shared_ptr<Ethercat2CanSlave>> slaves_name_map_;
    std::mutex slaves_name_map_mutex_;

    // reset trigger
    std::vector<std::shared_ptr<rclcpp::Service<std_srvs::srv::Trigger>>> reset_service_;
    void resetCallback(const std::string& target_slave, const std::shared_ptr<std_srvs::srv::Trigger::Request> request, std::shared_ptr<std_srvs::srv::Trigger::Response> response);
    std::atomic<bool> reset_requested_{false};
    
    void communicateLoop();
    std::unique_ptr<std::thread> communicate_thread_ = nullptr;
    std::atomic<bool> communicate_thread_running_{true};

    bool initBus();

    bool resetBus();

    bool shutDownBus();

  };


} // namespace RM_ECAT2CAN
