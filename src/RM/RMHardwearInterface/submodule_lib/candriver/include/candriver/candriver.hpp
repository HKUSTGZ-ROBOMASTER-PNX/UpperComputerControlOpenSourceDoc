#include<linux/can.h>
#include<sys/socket.h>
#include<linux/can.h>
#include<linux/can/raw.h>
#include<sys/ioctl.h>
#include<net/if.h>
#include<unistd.h>
#include<fcntl.h>
#include<errno.h>
#include<string.h>
#include<stdlib.h>
#include<cstddef>
#include<cstdint>
#include<string>
#include<stdexcept>
#include<unordered_map>
#include<vector>

namespace RM_communication{

enum class CanIOResult : std::uint8_t {
    OK = 0,
    NO_DATA = 1,
    WOULD_BLOCK = 2,
    ERROR = 3
};

class CanDriver{
protected:
    // can socket 创建的文件描述符 -1 表示创建失败
    int socket_fd = -1;
    // can socket 地址
    struct sockaddr_can addr;
    struct ifreq ifr;
    // can interface name
    std::string interface_name;

    // can口是否初始化正常
    bool can_is_ok = false;

    // Reused dedupe map for receiveAllUniqueMessages().
    std::unordered_map<uint32_t, std::size_t> dedupe_frame_indices_;


protected:
    /**
     * @brief 关闭当前的can socket，允许重复调用
     * 
     * @return true 成功
     * @return false 失败
     */
    void closeCanSocket();

    /**
     * @brief 绑定CAN socket ，必须对应closeCanSocket()之后才可再次调用，必须在
     * 
     * @return true 成功
     * @return false 失败
     */
    bool openCanSocket();

    /**
     * @brief Set the Can State object
     * 
     * @param state 
     */
    void setCanState(bool state) {
        can_is_ok = state;
    }

public:

    /**
     * @brief 重新打开CAN socket
     * 
     * @return true 
     * @return false 
     */
    bool reopenCanSocket();

    /**
     * @brief Construct a new Can Driver object
     * 
     * @param ifname 指定的Can网口名称
     */
    CanDriver(const std::string ifname);

    /**
     * @brief 发送CAN消息
     * 
     * @param frame 要发送的CAN帧
     * @return true 成功
     * @return false 失败
     */
    CanIOResult sendMessage(const can_frame& frame);

    /**
     * @brief 接收CAN消息读取最新的一帧
     * 
     * @param frame 要接收的CAN帧
     * @return true 成功
     * @return false 失败
     */
    CanIOResult receiveMessage(can_frame& frame);

    /**
     * @brief 接收CAN消息读取所有未读帧，并去重
     * 
     * @param frames 要接收的CAN帧数组
     * @return true 成功
     * @return false 失败
     */
    CanIOResult receiveAllUniqueMessages(std::vector<can_frame>& frames);

    /**
     * @brief 接收CAN消息读取所有未读帧，包括重复帧
     * 
     * @param frames 要接收的CAN帧数组
     * @return true 成功
     * @return false 失败
     */
    CanIOResult receiveAllMessages(std::vector<can_frame>& frames);

    /**
     * @brief 检查CAN状态，其只会检查到socket和网口状态,并不会检查指定can设备之后的操作
     * 
     * @return true CAN状态正常
     * @return false CAN状态异常
     */
    bool isCanOk();

    /**
     * @brief Destroy the Can Driver object
     * 
     */
    ~CanDriver();

};

} // namespace RM_communication
