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

#include <loop_test/ExampleSlave.hpp>

#include <sstream>

namespace soem_interface_examples
{
    namespace
    {
        uint32_t loadUint32LittleEndian(const uint8_t *bytes)
        {
            return static_cast<uint32_t>(bytes[0]) |
                   (static_cast<uint32_t>(bytes[1]) << 8U) |
                   (static_cast<uint32_t>(bytes[2]) << 16U) |
                   (static_cast<uint32_t>(bytes[3]) << 24U);
        }

        void storeUint32LittleEndian(const uint32_t value, uint8_t *bytes)
        {
            bytes[0] = static_cast<uint8_t>(value & 0xFFU);
            bytes[1] = static_cast<uint8_t>((value >> 8U) & 0xFFU);
            bytes[2] = static_cast<uint8_t>((value >> 16U) & 0xFFU);
            bytes[3] = static_cast<uint8_t>((value >> 24U) & 0xFFU);
        }
    } // namespace

    ExampleSlave::ExampleSlave(const std::string &name, soem_interface_rsl::EthercatBusBase *bus, const uint32_t address)
        : soem_interface_rsl::EthercatSlaveBase(bus, address), name_(name)
    {
        pdoInfo_.rxPdoId_ = RX_PDO_ID;
        pdoInfo_.txPdoId_ = TX_PDO_ID;
        pdoInfo_.rxPdoSize_ = sizeof(command_);
        pdoInfo_.txPdoSize_ = sizeof(reading_);
        pdoInfo_.moduleId_ = 0x00123456;
        resetMeasurements();
    }

    bool ExampleSlave::startup()
    {
        command_ = {};
        reading_ = {};
        last_written_ = {};
        expected_echo_ = {};
        last_written_valid_ = false;
        expected_echo_valid_ = false;
        measurement_enabled_ = false;
        write_cycle_index_ = 0;
        read_cycle_index_ = 0;
        next_sequence_ = 1;
        resetMeasurements();
        return true;
    }

    void ExampleSlave::updateRead()
    {
        bus_->readTxPdo(address_, reading_);
        ++read_cycle_index_;

        if (!expected_echo_valid_ || !measurement_enabled_)
        {
            return;
        }

        LoopbackObservation observation = buildObservation(
            expected_echo_,
            reading_,
            read_cycle_index_,
            std::chrono::steady_clock::now());

        observation.sample_index = observed_count_ + 1;
        ++observed_count_;

        if (!observation.matched)
        {
            ++error_count_;
            if (mismatch_log_count_ < kMaxMismatchLogs)
            {
                RCLCPP_WARN(
                    rclcpp::get_logger("ExampleSlave"),
                    "Loop mismatch sample=%zu expected_seq=%u received_seq=%u latency=%.3f us reason=%s",
                    observation.sample_index,
                    observation.expected_sequence,
                    observation.received_sequence,
                    observation.loop_latency_us,
                    observation.mismatch_reason.c_str());
            }
            ++mismatch_log_count_;
        }

        observations_.push_back(std::move(observation));
    }

    void ExampleSlave::updateWrite()
    {
        expected_echo_ = last_written_;
        expected_echo_valid_ = last_written_valid_;

        const uint32_t sequence = next_sequence_++;
        command_ = buildLoopPayload(sequence);
        const auto write_time = std::chrono::steady_clock::now();
        bus_->writeRxPdo(address_, command_);

        last_written_.message = command_;
        last_written_.sequence = sequence;
        last_written_.signature = sequence ^ kSignatureSalt;
        last_written_.write_cycle_index = ++write_cycle_index_;
        last_written_.write_time = write_time;
        last_written_valid_ = true;
    }

    void ExampleSlave::shutdown()
    {
        // Do nothing
    }

    void ExampleSlave::setMeasurementEnabled(const bool enabled)
    {
        measurement_enabled_ = enabled;
    }

    void ExampleSlave::resetMeasurements()
    {
        observations_.clear();
        observed_count_ = 0;
        error_count_ = 0;
        mismatch_log_count_ = 0;
    }

    ecat2can_tx_rx_message ExampleSlave::buildLoopPayload(const uint32_t sequence) const
    {
        ecat2can_tx_rx_message message{};
        const uint32_t signature = sequence ^ kSignatureSalt;

        message.command = static_cast<uint8_t>(Ecat2Can_Command::LOOP_TEST);
        message.frame_count = kLoopFrameCount;
        message.reserved[0] = static_cast<uint8_t>(sequence & 0xFFU);
        message.reserved[1] = static_cast<uint8_t>((sequence >> 8U) & 0xFFU);
        message.reserved[2] = static_cast<uint8_t>((sequence >> 16U) & 0xFFU);

        can_frame_struct &frame = message.can_frames[0];
        frame.can_channel = kLoopChannel;
        frame.std_id = sequence & 0x7FFU;
        frame.dlc = 8;
        storeUint32LittleEndian(sequence, &frame.data[0]);
        storeUint32LittleEndian(signature, &frame.data[4]);
        return message;
    }

    LoopbackObservation ExampleSlave::buildObservation(const PendingPayload &expected,
                                                       const ecat2can_tx_rx_message &actual,
                                                       const std::size_t read_cycle_index,
                                                       const std::chrono::steady_clock::time_point &read_time) const
    {
        LoopbackObservation observation;
        observation.write_cycle_index = expected.write_cycle_index;
        observation.read_cycle_index = read_cycle_index;
        observation.expected_sequence = expected.sequence;
        observation.received_sequence = decodeSequence(actual);
        observation.expected_signature = expected.signature;
        observation.received_signature = decodeSignature(actual);
        observation.expected_command = expected.message.command;
        observation.received_command = actual.command;
        observation.expected_frame_count = expected.message.frame_count;
        observation.received_frame_count = actual.frame_count;
        observation.expected_channel = expected.message.can_frames[0].can_channel;
        observation.received_channel = decodeChannel(actual);
        observation.expected_std_id = expected.message.can_frames[0].std_id;
        observation.received_std_id = decodeStdId(actual);
        observation.expected_reserved = extractReserved(expected.message);
        observation.received_reserved = extractReserved(actual);
        observation.expected_data = extractFrameData(expected.message);
        observation.received_data = extractFrameData(actual);
        observation.loop_latency_us = std::chrono::duration<double, std::micro>(read_time - expected.write_time).count();
        observation.mismatch_reason = getMismatchReason(expected, actual);
        observation.matched = observation.mismatch_reason.empty();
        return observation;
    }

    std::string ExampleSlave::getMismatchReason(const PendingPayload &expected, const ecat2can_tx_rx_message &actual) const
    {
        std::ostringstream reason;

        auto appendReason = [&reason](const std::string &text) {
            if (reason.tellp() > 0)
            {
                reason << ", ";
            }
            reason << text;
        };

        if (actual.command != expected.message.command)
        {
            appendReason("command");
        }
        if (actual.frame_count != expected.message.frame_count)
        {
            appendReason("frame_count");
        }
        if (extractReserved(actual) != extractReserved(expected.message))
        {
            appendReason("reserved");
        }
        if (decodeChannel(actual) != expected.message.can_frames[0].can_channel)
        {
            appendReason("channel");
        }
        if (decodeStdId(actual) != expected.message.can_frames[0].std_id)
        {
            appendReason("std_id");
        }
        if (decodeSequence(actual) != expected.sequence)
        {
            appendReason("sequence");
        }
        if (decodeSignature(actual) != expected.signature)
        {
            appendReason("signature");
        }
        if (extractFrameData(actual) != extractFrameData(expected.message))
        {
            appendReason("payload");
        }
        return reason.str();
    }

    uint32_t ExampleSlave::decodeSequence(const ecat2can_tx_rx_message &message) const
    {
        if (message.frame_count == 0)
        {
            return 0;
        }
        return loadUint32LittleEndian(&message.can_frames[0].data[0]);
    }

    uint32_t ExampleSlave::decodeSignature(const ecat2can_tx_rx_message &message) const
    {
        if (message.frame_count == 0)
        {
            return 0;
        }
        return loadUint32LittleEndian(&message.can_frames[0].data[4]);
    }

    uint16_t ExampleSlave::decodeStdId(const ecat2can_tx_rx_message &message) const
    {
        if (message.frame_count == 0)
        {
            return 0;
        }
        return message.can_frames[0].std_id;
    }

    uint8_t ExampleSlave::decodeChannel(const ecat2can_tx_rx_message &message) const
    {
        if (message.frame_count == 0)
        {
            return 0;
        }
        return message.can_frames[0].can_channel;
    }

    std::array<uint8_t, 3> ExampleSlave::extractReserved(const ecat2can_tx_rx_message &message) const
    {
        return {message.reserved[0], message.reserved[1], message.reserved[2]};
    }

    std::array<uint8_t, 8> ExampleSlave::extractFrameData(const ecat2can_tx_rx_message &message) const
    {
        if (message.frame_count == 0)
        {
            return {0, 0, 0, 0, 0, 0, 0, 0};
        }

        return {
            message.can_frames[0].data[0],
            message.can_frames[0].data[1],
            message.can_frames[0].data[2],
            message.can_frames[0].data[3],
            message.can_frames[0].data[4],
            message.can_frames[0].data[5],
            message.can_frames[0].data[6],
            message.can_frames[0].data[7]};
    }

} // namespace soem_interface_examples
