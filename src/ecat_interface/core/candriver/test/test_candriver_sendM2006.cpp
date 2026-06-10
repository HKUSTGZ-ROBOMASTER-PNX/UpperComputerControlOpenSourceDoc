#include "candriver/candriver.hpp"

#include <memory>
#include <iostream>
#include <thread>
#include <unordered_map>
#include <chrono>

using RM_communication::CanDriver;
using RM_communication::CanIOResult;

int main(){
    std::shared_ptr<CanDriver> canport = nullptr;
    std::unordered_map<uint32_t, std::chrono::steady_clock::time_point> last_recv_time;

    try{
        canport = std::make_shared<CanDriver>("can0");
    } catch (const std::exception& e) {
        std::cerr << "Error initializing CanDriver: " << e.what() << std::endl;
        return 1;
    }
    std::cout << "CanDriver initialized successfully." << std::endl;

    can_frame send_frame1 = {};
    can_frame send_frame2 = {};

    send_frame1.can_id = 0x1FF;
    send_frame2.can_id = 0x200;
    send_frame1.can_dlc = 8;
    send_frame2.can_dlc = 8;

    send_frame1.data[2] = 0x17;
    send_frame1.data[3] = 0x77;
    // send_frame2.data[6] = 0x10;
    // send_frame2.data[7] = 0x00;
    // send_frame2.data[0] = 0x10;
    // send_frame2.data[1] = 0x10;

    while(1){

        const auto send_result_1 = canport->sendMessage(send_frame1);
        if (send_result_1 == CanIOResult::OK) {
            std::cout << "Message sent successfully." << std::endl;
        } else {
            if(send_result_1 == CanIOResult::ERROR){
                std::cerr << "Error sending message." << std::endl;
                bool reopened = canport->reopenCanSocket();
                if(!reopened) {
                    std::cerr << "Error reopening CAN socket." << std::endl;
                }
            }
            else{
                std::cout << "Send buffer full, message not sent." << std::endl;
            }
        }

        std::this_thread::sleep_for(std::chrono::milliseconds(10));

        const auto send_result_2 = canport->sendMessage(send_frame2);
        if (send_result_2 == CanIOResult::OK) {
            std::cout << "Message sent successfully." << std::endl;
        } else {
            if(send_result_2 == CanIOResult::ERROR){
                std::cerr << "Error sending message." << std::endl;
                bool reopened = canport->reopenCanSocket();
                if(!reopened) {
                    std::cerr << "Error reopening CAN socket." << std::endl;
                }
            }
            else{
                std::cout << "Send buffer full, message not sent." << std::endl;
            }
        }

        can_frame frame;
        const auto receive_result = canport->receiveMessage(frame);
        if(receive_result != CanIOResult::OK){
            if(receive_result == CanIOResult::ERROR){
                std::cerr << "Error receiving CAN message. try to reopen" << std::endl;
                bool reopened = canport->reopenCanSocket();
                if(!reopened) {
                    std::cerr << "Error reopening CAN socket." << std::endl;
                }
            }
            else{
                std::cout<< "No message received." << std::endl;
            }
            continue;
        }

        // 检测每个id的接收can帧的时间间隔（微秒）
        auto now = std::chrono::steady_clock::now();
        uint32_t id = frame.can_id;
        if (last_recv_time.count(id)) {
            auto interval = std::chrono::duration_cast<std::chrono::microseconds>(now - last_recv_time[id]).count();
            std::cout << "Interval since last frame for id " << std::hex << id << ": " << interval << " us" << std::endl;
        }
        last_recv_time[id] = now;

        // 输出can帧
        std::cout << "Can id " << frame.can_id;
        std::cout << " dlc " << static_cast<int>(frame.can_dlc);
        std::cout << " data ";
        for(int i=0; i< frame.can_dlc; i++){
            // 输出16进制
            std::cout << std::hex << static_cast<int>(frame.data[i]) << " ";
        }
        std::cout << std::endl;

    }
    
    
}
