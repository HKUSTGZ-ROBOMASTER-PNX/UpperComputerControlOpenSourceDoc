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
#include <thread>

namespace {

    struct ExitGuard{
        ExitGuard(std::function<void()> exit_function) : exit_function_(exit_function) {}
        ~ExitGuard() {
            exit_function_();
        }

        private:
            std::function<void()> exit_function_;
    };

};

namespace RM_ECAT2CAN
{

    Ethercat2CanSlave::Ethercat2CanSlave(const std::string &name, soem_interface_rsl::EthercatBusBase *bus, const uint32_t address, rm_ecat2can_slave::Params params)
        : soem_interface_rsl::EthercatSlaveBase(bus, address), name_(name), params_(params)
    {
        pdoInfo_.rxPdoId_ = RX_PDO_ID;
        pdoInfo_.txPdoId_ = TX_PDO_ID;
        pdoInfo_.rxPdoSize_ = sizeof(command_);
        pdoInfo_.txPdoSize_ = sizeof(reading_);
        pdoInfo_.moduleId_ = 0x00123456;

    }

    bool Ethercat2CanSlave::startup()
    {

        // 检查长度
        if (params_.can_ports.size() != params_.channels.size() && !params_.channels.empty())
        {
            MELO_ERROR_STREAM("CAN ports and channels size mismatch");
            throw std::runtime_error("Invalid CAN ports or channels configuration");
        }

        can_channel_num_ = params_.can_ports.size();

        // 初始化CAN口
        for (int i = 0; i < can_channel_num_; ++i)
        {
            // 输出
            MELO_INFO_STREAM("Initializing CAN driver on port: " << params_.can_ports[i] << " for channel: " << params_.channels[i]);
            can_drivers_[params_.channels[i]] = std::make_unique<CanDriver>(params_.can_ports[i]);
        }

        // Do nothing else
        return true;
    }

    void Ethercat2CanSlave::updateRead()
    {
        bus_->readTxPdo(address_, reading_);

        for (int i = 0; i < reading_.frame_count; ++i)
        {
            const can_frame_struct &frame = reading_.can_frames[i];

            int channel = frame.can_channel;

            if (can_drivers_.find(channel) == can_drivers_.end()){
                MELO_ERROR_STREAM("CAN driver for channel " << channel << " not found");
                continue;
            }

            can_frame canFrame;
            canFrame.can_id = frame.std_id;
            canFrame.can_dlc = frame.dlc;
            std::copy(std::begin(frame.data), std::begin(frame.data) + frame.dlc, std::begin(canFrame.data));
            const auto send_result = can_drivers_[channel]->sendMessage(canFrame);
            if (send_result == RM_communication::CanIOResult::ERROR){
                MELO_ERROR_STREAM("Failed to send CAN message on channel " << channel);
                can_drivers_[channel]->reopenCanSocket();
            }
        }
    }

    void Ethercat2CanSlave::updateWrite()
    {

        ExitGuard exit_guard([this]{
            bus_->writeRxPdo(address_, command_);
        });

        command_.frame_count = 0;
        
        if(reset_requested_.load(std::memory_order_acquire)){
            command_.command = static_cast<uint8_t>(Ecat2Can_Command::HW_RESET);
            reset_requested_.store(false, std::memory_order_release);
            return;
        }
        else{
            command_.command = static_cast<uint8_t>(Ecat2Can_Command::WORK_MODE);
        }

        // 接受各个can口的消息

        for (const auto& [channel, driver] : can_drivers_)
        {
            std::vector<can_frame> frames;
            const auto receive_result = driver->receiveAllUniqueMessages(frames);
            if(receive_result == RM_communication::CanIOResult::NO_DATA){
                continue;
            }

            if(receive_result == RM_communication::CanIOResult::ERROR){
                if(driver->isCanOk() == false){
                    MELO_ERROR_STREAM("CAN bus error on channel " << channel);
                    driver->reopenCanSocket();
                }
                continue;
            }

            for(const auto& frame : frames){
                if (command_.frame_count < MAXCANRXTXMSGSIZE)
                {
                    can_frame_struct &pdo_frame = command_.can_frames[command_.frame_count];
                    pdo_frame.can_channel = static_cast<uint8_t>(channel);
                    pdo_frame.std_id = frame.can_id;
                    pdo_frame.dlc = frame.can_dlc;
                    std::copy(std::begin(frame.data), std::begin(frame.data) + frame.can_dlc, std::begin(pdo_frame.data));
                    command_.frame_count++;
                }
                else
                {
                    MELO_WARN_STREAM("Maximum number of CAN frames reached in PDO, some frames may be dropped.");
                    break;
                }
            }
        }

        // exit_guard will do bus_->writeRxPdo(address_, command_);
        
    }

    void Ethercat2CanSlave::shutdown()
    {
        for(auto& [channel, driver] : can_drivers_){
            driver.reset();
        }
        can_drivers_.clear();
        MELO_WARN_STREAM("Shutting down Ethercat2CanSlave slave: " << name_);
    }

    void Ethercat2CanSlave::sendReset(){
        reset_requested_.store(true, std::memory_order_release);
    }

} // namespace RM_ECAT2CAN
