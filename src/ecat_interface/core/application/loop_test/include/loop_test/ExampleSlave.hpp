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

#include "rclcpp/rclcpp.hpp"

#include <array>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#define RX_PDO_ID 0x6000
#define TX_PDO_ID 0x7000

namespace soem_interface_examples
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

  struct LoopbackObservation
  {
    std::size_t sample_index = 0;
    std::size_t write_cycle_index = 0;
    std::size_t read_cycle_index = 0;
    uint32_t expected_sequence = 0;
    uint32_t received_sequence = 0;
    uint32_t expected_signature = 0;
    uint32_t received_signature = 0;
    uint8_t expected_command = 0;
    uint8_t received_command = 0;
    uint8_t expected_frame_count = 0;
    uint8_t received_frame_count = 0;
    uint8_t expected_channel = 0;
    uint8_t received_channel = 0;
    uint16_t expected_std_id = 0;
    uint16_t received_std_id = 0;
    std::array<uint8_t, 3> expected_reserved{{0, 0, 0}};
    std::array<uint8_t, 3> received_reserved{{0, 0, 0}};
    std::array<uint8_t, 8> expected_data{{0, 0, 0, 0, 0, 0, 0, 0}};
    std::array<uint8_t, 8> received_data{{0, 0, 0, 0, 0, 0, 0, 0}};
    double loop_latency_us = 0.0;
    bool matched = false;
    std::string mismatch_reason;
  };

  class ExampleSlave : public soem_interface_rsl::EthercatSlaveBase
  {
  public:
    ExampleSlave(const std::string &name, soem_interface_rsl::EthercatBusBase *bus, const uint32_t address);
    ~ExampleSlave() override = default;

    std::string getName() const override { return name_; }

    bool startup() override;
    void updateRead() override;
    void updateWrite() override;
    void shutdown() override;

    PdoInfo getCurrentPdoInfo() const override { return pdoInfo_; }

    void setMeasurementEnabled(bool enabled);
    void resetMeasurements();

    const std::vector<LoopbackObservation> &getLoopbackObservations() const { return observations_; }
    std::size_t getObservedCount() const { return observed_count_; }
    std::size_t getErrorCount() const { return error_count_; }

  private:
    struct PendingPayload
    {
      ecat2can_tx_rx_message message{};
      uint32_t sequence = 0;
      uint32_t signature = 0;
      std::size_t write_cycle_index = 0;
      std::chrono::steady_clock::time_point write_time{};
    };

    ecat2can_tx_rx_message buildLoopPayload(uint32_t sequence) const;
    LoopbackObservation buildObservation(const PendingPayload &expected,
                                         const ecat2can_tx_rx_message &actual,
                                         std::size_t read_cycle_index,
                                         const std::chrono::steady_clock::time_point &read_time) const;
    std::string getMismatchReason(const PendingPayload &expected, const ecat2can_tx_rx_message &actual) const;
    uint32_t decodeSequence(const ecat2can_tx_rx_message &message) const;
    uint32_t decodeSignature(const ecat2can_tx_rx_message &message) const;
    uint16_t decodeStdId(const ecat2can_tx_rx_message &message) const;
    uint8_t decodeChannel(const ecat2can_tx_rx_message &message) const;
    std::array<uint8_t, 3> extractReserved(const ecat2can_tx_rx_message &message) const;
    std::array<uint8_t, 8> extractFrameData(const ecat2can_tx_rx_message &message) const;

    const std::string name_;
    PdoInfo pdoInfo_;
    ecat2can_tx_rx_message reading_{};
    ecat2can_tx_rx_message command_{};
    PendingPayload last_written_{};
    PendingPayload expected_echo_{};
    bool last_written_valid_ = false;
    bool expected_echo_valid_ = false;
    bool measurement_enabled_ = false;
    std::size_t write_cycle_index_ = 0;
    std::size_t read_cycle_index_ = 0;
    uint32_t next_sequence_ = 1;
    std::size_t observed_count_ = 0;
    std::size_t error_count_ = 0;
    std::size_t mismatch_log_count_ = 0;
    std::vector<LoopbackObservation> observations_;

    static constexpr uint8_t kLoopFrameCount = 1;
    static constexpr uint8_t kLoopChannel = 0;
    static constexpr uint32_t kSignatureSalt = 0xA5A55A5Au;
    static constexpr std::size_t kMaxMismatchLogs = 20;
  };

} // namespace soem_interface_examples
