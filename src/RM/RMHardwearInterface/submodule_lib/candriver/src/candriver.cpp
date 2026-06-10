#include "candriver/candriver.hpp"
#include <cstring>
#include <iostream>
#include <sys/ioctl.h>
#include <unistd.h>
#include <fcntl.h>
#include <sys/select.h>
#include <errno.h>

namespace {

constexpr canid_t kNormalizedCanIdMask = CAN_EFF_MASK;

uint32_t normalize_can_id(canid_t can_id) {
    return static_cast<uint32_t>(can_id & kNormalizedCanIdMask);
}

bool set_socket_nonblocking(int socket_fd) {
    const int flags = fcntl(socket_fd, F_GETFL, 0);
    if (flags == -1) {
        return false;
    }

    return fcntl(socket_fd, F_SETFL, flags | O_NONBLOCK) != -1;
}

}  // namespace

namespace RM_communication{

CanDriver::CanDriver(const std::string ifname):interface_name(ifname) {
    // 检查 ifname 长度
    if (interface_name.size() >= IFNAMSIZ) {
        throw std::runtime_error("CAN interface name is too long");
    }

    if (!openCanSocket()) {
        std::cerr << "Error opening CAN socket." << std::endl;
    }
}

bool CanDriver::openCanSocket() {

    if (isCanOk()) {
        throw std::runtime_error("Socket already opened");
    }

    setCanState(false);
    ifr = {};
    std::strncpy(ifr.ifr_name, interface_name.c_str(), IFNAMSIZ - 1);
    ifr.ifr_name[IFNAMSIZ - 1] = '\0';

    // 创建套接字
    socket_fd = socket(PF_CAN, SOCK_RAW, CAN_RAW);
    if (socket_fd < 0) {
        std::cerr << "Error: Could not create CAN socket. " << strerror(errno) << std::endl;
        setCanState(false);
        closeCanSocket();
        return false;
    }


    // 检查can网口标志
    if (ioctl(socket_fd, SIOCGIFFLAGS, &ifr) < 0) {
        std::cerr << "Error: Could not get interface flags for " << interface_name << ". " << strerror(errno) << std::endl;
        setCanState(false);
        closeCanSocket();
        return false;
    }

    bool up_status = (ifr.ifr_flags & IFF_UP) != 0;

    if (!up_status) {
        // 尝试设置up can网口

        std::cerr << "Error: CAN interface " << interface_name << " is down." << std::endl;

        ifr.ifr_flags |= IFF_UP;
        if (ioctl(socket_fd, SIOCSIFFLAGS, &ifr) < 0) {
            std::cerr << "Error: Could not set interface " << interface_name << " up. " << strerror(errno) << std::endl;
            setCanState(false);
            closeCanSocket();
            return false;
        }
        else{
            std::cout << "Interface " << interface_name << " set to UP." << std::endl;
        }

    }

    // 指定can设备
    if(ioctl(socket_fd, SIOCGIFINDEX, &ifr) < 0) {
        std::cerr << "Error: Could not get interface index for " << interface_name << ". " << strerror(errno) << std::endl;
        setCanState(false);
        closeCanSocket();
        return false;
    }

    if(ifr.ifr_ifindex <= 0) {
        std::cerr << "Error: Invalid interface index for " << interface_name << "." << std::endl;
        setCanState(false);
        closeCanSocket();
        return false;
    }

    // 绑定CAN socket
    addr.can_family = AF_CAN;
    addr.can_ifindex = ifr.ifr_ifindex;

    if (bind(socket_fd, (struct sockaddr *)&addr, sizeof(addr)) < 0) {
        std::cerr << "Error: Could not bind CAN socket. " << strerror(errno) << std::endl;
        closeCanSocket();
        setCanState(false);
        return false;
    }

    if (!set_socket_nonblocking(socket_fd)) {
        std::cerr << "Error: Could not set CAN socket to non-blocking mode. " << strerror(errno) << std::endl;
        closeCanSocket();
        setCanState(false);
        return false;
    }

    setCanState(true);
    return true;
}


void CanDriver::closeCanSocket() {
    if (socket_fd >= 0) {
        close(socket_fd);
        socket_fd = -1;
    }
    setCanState(false);
    return;
}

bool CanDriver::reopenCanSocket() {
    closeCanSocket();
    return openCanSocket();
}

CanIOResult CanDriver::sendMessage(const can_frame& frame) {
    if (!can_is_ok || socket_fd < 0) {
        std::cerr << "Error: CAN socket is not open or interface is down. Cannot send message." << std::endl;
        return CanIOResult::ERROR;
    }

    ssize_t nbytes = -1;
    do {
        nbytes = write(socket_fd, &frame, sizeof(frame));
    } while (nbytes == -1 && errno == EINTR);

    if (nbytes == -1) {
        if (errno == EAGAIN || errno == EWOULDBLOCK) {
            return CanIOResult::WOULD_BLOCK;
        }
        std::cerr << "Error: Could not send CAN message due to an unrecoverable error. " << strerror(errno) << std::endl;
        setCanState(false);
        return CanIOResult::ERROR;
    }

    if (nbytes != static_cast<ssize_t>(sizeof(frame))) {
        std::cerr << "Error: Partial CAN message sent. Sent " << nbytes << " of " << sizeof(frame) << " bytes." << std::endl;
        setCanState(false);
        return CanIOResult::ERROR;
    }

    return CanIOResult::OK;
}

CanIOResult CanDriver::receiveMessage(can_frame& frame) {
    if (!can_is_ok || socket_fd < 0) {
        std::cerr << "Error: CAN socket is not open or interface is down. Cannot receive message." << std::endl;
        return CanIOResult::ERROR;
    }

    can_frame latest_frame = {};
    can_frame temp_frame = {};
    bool found_frame = false;
    ssize_t nbytes = 0;
    while(true){
        do {
            nbytes = read(socket_fd, &temp_frame, sizeof(temp_frame));
        } while (nbytes == -1 && errno == EINTR);

        if (nbytes <= 0) {
            break;
        }

        if(nbytes != sizeof(temp_frame)){
            std::cerr << "Error: Partial CAN message read. Read " << nbytes << " of " << sizeof(temp_frame) << " bytes." << std::endl;
            setCanState(false);
            return CanIOResult::ERROR;
        }
        latest_frame = temp_frame;
        found_frame = true;
    }

    if (nbytes < 0 && errno != EAGAIN && errno != EWOULDBLOCK) {
        std::cerr << "Error: Could not read CAN message due to an unrecoverable error. " << strerror(errno) << std::endl;
        setCanState(false);
        return CanIOResult::ERROR;
    }

    if(found_frame){
        frame = latest_frame;
        return CanIOResult::OK;
    }

    return CanIOResult::NO_DATA;
}

CanDriver::~CanDriver() {
    closeCanSocket();
}

bool CanDriver::isCanOk() {

    if(can_is_ok == false) {
        return false;
    }

    // 检查 socket 是否正常
    if(!((socket_fd >= 0) && (fcntl(socket_fd, F_GETFD) != -1 || errno != EBADF))){
        std::cerr << "Error: CAN socket is not valid." << std::endl;
        setCanState(false);
        return false;
    }

    // 检查 can 网口 状态
    if (ioctl(socket_fd, SIOCGIFFLAGS, &ifr) < 0) {
        std::cerr << "Error: Could not get interface flags for " << interface_name << ". " << strerror(errno) << std::endl;
        setCanState(false);
        return false;
    }

    bool up_status = (ifr.ifr_flags & IFF_UP) != 0;

    if (!up_status) {
        std::cerr << "Error: CAN interface " << interface_name << " is down." << std::endl;
        setCanState(false);
        return false;
    }

    return true;
}

CanIOResult CanDriver::receiveAllUniqueMessages(std::vector<can_frame>& frames) {
    if (!can_is_ok || socket_fd < 0) {
        std::cerr << "Error: CAN socket is not open or interface is down. Cannot receive messages." << std::endl;
        return CanIOResult::ERROR;
    }

    frames.clear();
    if(frames.capacity() == 0){
        frames.reserve(32);
    }
    dedupe_frame_indices_.clear();
    if(dedupe_frame_indices_.bucket_count() == 0){
        dedupe_frame_indices_.reserve(32);
    }

    can_frame temp_frame = {};
    bool found_frame = false;
    ssize_t nbytes = 0;
    while(true){
        do {
            nbytes = read(socket_fd, &temp_frame, sizeof(temp_frame));
        } while (nbytes == -1 && errno == EINTR);

        if (nbytes <= 0) {
            break;
        }

        if(nbytes != sizeof(temp_frame)){
            std::cerr << "Error: Partial CAN message read. Read " << nbytes << " of " << sizeof(temp_frame) << " bytes." << std::endl;
            setCanState(false);
            return CanIOResult::ERROR;
        }

        const uint32_t can_id = normalize_can_id(temp_frame.can_id);
        auto existing = dedupe_frame_indices_.find(can_id);
        if(existing == dedupe_frame_indices_.end()){
            dedupe_frame_indices_.emplace(can_id, frames.size());
            frames.push_back(temp_frame);
        }
        else{
            frames[existing->second] = temp_frame;
        }
        found_frame = true;
    }

    if (nbytes < 0 && errno != EAGAIN && errno != EWOULDBLOCK) {
        std::cerr << "Error: Could not read CAN message due to an unrecoverable error. " << strerror(errno) << std::endl;
        setCanState(false);
        return CanIOResult::ERROR;
    }

    if(!found_frame){
        return CanIOResult::NO_DATA;
    }

    return CanIOResult::OK;
}

CanIOResult CanDriver::receiveAllMessages(std::vector<can_frame>& frames) {
    if (!can_is_ok || socket_fd < 0) {
        std::cerr << "Error: CAN socket is not open or interface is down. Cannot receive messages." << std::endl;
        return CanIOResult::ERROR;
    }

    frames.clear();
    if(frames.capacity() == 0){
        frames.reserve(32);
    }
    can_frame temp_frame = {};
    bool found_frame = false;
    ssize_t nbytes = 0;
    while(true){
        do {
            nbytes = read(socket_fd, &temp_frame, sizeof(temp_frame));
        } while (nbytes == -1 && errno == EINTR);

        if (nbytes <= 0) {
            break;
        }

        if(nbytes != sizeof(temp_frame)){
            std::cerr << "Error: Partial CAN message read. Read " << nbytes << " of " << sizeof(temp_frame) << " bytes." << std::endl;
            setCanState(false);
            return CanIOResult::ERROR;
        }
        frames.push_back(temp_frame);
        found_frame = true;
    }

    if (nbytes < 0 && errno != EAGAIN && errno != EWOULDBLOCK) {
        std::cerr << "Error: Could not read CAN message due to an unrecoverable error. " << strerror(errno) << std::endl;
        setCanState(false);
        return CanIOResult::ERROR;
    }

    if(!found_frame){
        return CanIOResult::NO_DATA;
    }

    return CanIOResult::OK;
}

} // namespace RM_communication
