#include "rm_candevice_hardware_interface/rm_candevice_hardware_interface.hpp"

#include <algorithm>
#include <cctype>
#include <limits>
#include <pluginlib/class_loader.hpp>
#include <sstream>

namespace RM_hardware_interface{

RM_CanDeviceHardwareInterface::~RM_CanDeviceHardwareInterface(){
    RCLCPP_INFO(get_node()->get_logger(), "Destroying RM_CanDeviceHardwareInterface ...");

    {
        std::scoped_lock<std::mutex> lock(callback_mutex_);
        zero_position_sub_.reset();
        enable_device_sub_.reset();
        force_disable_all_device();

        // Destroy plugin instances before loader to avoid dangling plugin deleters.
        devices_.clear();
    }
    can_driver_.reset();
    can_device_loader_.reset();
    
    RCLCPP_INFO(get_node()->get_logger(), "RM_CanDeviceHardwareInterface destroyed.");
}

CallbackReturn RM_CanDeviceHardwareInterface::on_init(const HardwareInfo & hardware_info){

    // 填充 info_.name
    info_ = hardware_info;

    RCLCPP_INFO(get_node()->get_logger(), "Initializing ...");

    // can port
    if (hardware_info.hardware_parameters.find("can_port") != hardware_info.hardware_parameters.end()) {
        can_port_ = hardware_info.hardware_parameters.at("can_port");
    }
    else{
        RCLCPP_WARN(get_node()->get_logger(), "Can port not specified, using default can0");
        can_port_ = "can0";
    }

    if(can_port_.empty()){
        RCLCPP_ERROR(get_node()->get_logger(), "Can port is empty!");
        return CallbackReturn::ERROR;
    }

    RCLCPP_INFO(get_node()->get_logger(), "CAN port: %s", can_port_.c_str());

    devices_.clear();

    device_configs_.clear();
    for (const auto & device : hardware_info.joints) {
        device_configs_.emplace_back(device);
    }
    for (const auto & device : hardware_info.gpios) {
        device_configs_.emplace_back(device);
    }
    for (const auto & device : hardware_info.sensors) {
        device_configs_.emplace_back(device);
    }

    // device_read_lost_counts_
    device_read_lost_counts_.clear();
    device_read_lost_counts_.resize(device_configs_.size(), 0);
    device_target_receive_headers_.clear();
    header_device_dispatch_map_.clear();
    device_indices_accept_all_frames_.clear();
    device_received_target_frame_in_cycle_.assign(device_configs_.size(), false);


    // 输出device configs
    RCLCPP_INFO(get_node()->get_logger(), "Found %zu devices:", device_configs_.size());
    for (const auto & device_config : device_configs_) {
        RCLCPP_INFO(get_node()->get_logger(), "  Device name: %s, type: %s",
                    device_config.name.c_str(), device_config.type.c_str());
    }

    // can read mode
    if (hardware_info.hardware_parameters.find("read_all_frames") != hardware_info.hardware_parameters.end()) {
        const std::string& read_all_str = hardware_info.hardware_parameters.at("read_all_frames");
        if(read_all_str == "1" || read_all_str == "true" || read_all_str == "True"){
            can_read_mode_ = CanReadMode::READ_ALL;
        }
        else{
            can_read_mode_ = CanReadMode::READ_UNIQUIE;
        }
    }
    else{
        can_read_mode_ = CanReadMode::READ_UNIQUIE;
    }
    RCLCPP_INFO(
        get_node()->get_logger(),
        "CAN read mode: %s",
        can_read_mode_ == CanReadMode::READ_ALL ? "READ_ALL" : "READ_UNIQUIE"
    );

    // 得到device归零话题
    zero_position_topic_ = "zero";
    if (hardware_info.hardware_parameters.find("zero_topic") != hardware_info.hardware_parameters.end()) {
        zero_position_topic_ = hardware_info.hardware_parameters.at("zero_topic");
    }
    else{
        RCLCPP_WARN(get_node()->get_logger(), "Zero topic not specified, using default 'zero'");
        zero_position_topic_ = "zero";
    }

    RCLCPP_INFO(get_node()->get_logger(), "Zero topic: %s", zero_position_topic_.c_str());

    // 得到device使能话题
    enable_device_topic_ = "enable";
    if (hardware_info.hardware_parameters.find("enable_topic") != hardware_info.hardware_parameters.end()) {
        enable_device_topic_ = hardware_info.hardware_parameters.at("enable_topic");
    }
    else{
        RCLCPP_WARN(get_node()->get_logger(), "Enable topic not specified, using default 'enable'");
        enable_device_topic_ = "enable";
    }

    RCLCPP_INFO(get_node()->get_logger(), "Enable topic: %s", enable_device_topic_.c_str());

    // load device

    try{
        if(!can_device_loader_){
            can_device_loader_ = std::make_unique<pluginlib::ClassLoader<CANDeviceInterface>>(
                "rm_candevice_hardware_interface",
                "RM_hardware_interface::CANDeviceInterface"
            );
        }
    }
    catch(const pluginlib::PluginlibException & e){
        RCLCPP_ERROR(
            get_node()->get_logger(),
            "Failed to create CAN device plugin loader: %s",
            e.what()
        );
        return CallbackReturn::ERROR;
    }

    // 使用 general config 更新 device config
    for(auto & device_config : device_configs_){
        mix_config(hardware_info.hardware_parameters, device_config.parameters);
    }

    for(const auto & device_config : device_configs_){

        std::string plugin_name = "";
        if(device_config.parameters.find("type") != device_config.parameters.end()){
            plugin_name = device_config.parameters.at("type");

            // 检查是否为包内置支持的设备类型
            if(PACKAGE_SUPPORTED_CAN_DEVICE_MAP.find(plugin_name) != PACKAGE_SUPPORTED_CAN_DEVICE_MAP.end()){
                plugin_name = PACKAGE_SUPPORTED_CAN_DEVICE_MAP.at(plugin_name);
                RCLCPP_INFO(
                    get_node()->get_logger(),
                    "Device type '%s' is mapped to plugin '%s'.",
                    device_config.parameters.at("type").c_str(),
                    plugin_name.c_str()
                );
            }

        }
        else{
            RCLCPP_ERROR(
                get_node()->get_logger(),
                "Device '%s' type not specified in parameters.",
                device_config.name.c_str()
            );
            return CallbackReturn::ERROR;
        }
        RCLCPP_INFO(
            get_node()->get_logger(),
            "Loading CAN device plugin '%s' for device '%s' ...",
            plugin_name.c_str(),
            device_config.name.c_str()
        );

        try{
            auto can_device = can_device_loader_->createSharedInstance(plugin_name);
            auto res = can_device->initialize(
                this->get_node(),
                device_config.name,
                device_config
            );
            if(res != CallbackReturn::SUCCESS){
                RCLCPP_ERROR(
                    get_node()->get_logger(),
                    "Failed to initialize CAN device plugin for device '%s'.",
                    device_config.name.c_str()
                );
                return CallbackReturn::ERROR;
            }
            devices_.push_back(can_device);
            RCLCPP_INFO(
                get_node()->get_logger(),
                "Successfully loaded CAN device plugin for device '%s' of type '%s'.",
                device_config.name.c_str(),
                device_config.type.c_str()
            );
        }
        catch(const pluginlib::LibraryLoadException & e){
            RCLCPP_ERROR(
                get_node()->get_logger(),
                "Failed to load CAN device plugin for device '%s': %s",
                device_config.name.c_str(),
                e.what()
            );
            return CallbackReturn::ERROR;
        }
    }

    // disable config
    
    // 失能设备时发送失能帧的次数，增加这个参数是因为有些设备在失能时可能会丢帧，所以可以发送多次失能帧来增加成功率
    if (hardware_info.hardware_parameters.find("disable_send_times") != hardware_info.hardware_parameters.end()) {
        try{
            disable_send_times_ = std::stoi(hardware_info.hardware_parameters.at("disable_send_times"));
        }
        catch(std::exception & e){
            RCLCPP_ERROR(
                get_node()->get_logger(),
                "Failed to parse disable_send_times parameter: %s",
                e.what()
            );
            disable_send_times_ = 5;
        }
    }
    else{
        disable_send_times_ = 5;
    }

    // 每次发送失能帧之间的时间间隔，单位毫秒
    if (hardware_info.hardware_parameters.find("disable_send_interval_ms") != hardware_info.hardware_parameters.end()) {
        try{
            disable_send_interval_ms_ = std::stoi(hardware_info.hardware_parameters.at("disable_send_interval_ms"));
        }
        catch(std::exception & e){
            RCLCPP_ERROR(
                get_node()->get_logger(),
                "Failed to parse disable_send_interval_ms parameter: %s",
                e.what()            );
            disable_send_interval_ms_ = 10;
        }
    }
    else{
        disable_send_interval_ms_ = 10;
    }
    RCLCPP_INFO(
        get_node()->get_logger(),
        "Disable send times: %zu, disable send interval: %d ms",
        disable_send_times_,
        disable_send_interval_ms_
    );

    // debug
    if (hardware_info.hardware_parameters.find("debug") != hardware_info.hardware_parameters.end()) {
        try{
            const std::string& debug_str = hardware_info.hardware_parameters.at("debug");
            if(debug_str == "1" || debug_str == "true" || debug_str == "True"){
                debug_ = true;
            }
            else{
                debug_ = false;
            }
        }
        catch(std::exception & e){
            RCLCPP_ERROR(
                get_node()->get_logger(),
                "Failed to parse debug parameter: %s",
                e.what()
            );
            debug_ = false;
        }
    }
    else{
        debug_ = false;
    }

    RCLCPP_INFO(
        get_node()->get_logger(),
        "Debug mode: %s",
        debug_ ? "true" : "false"
    );

    return CallbackReturn::SUCCESS;

}

CallbackReturn RM_CanDeviceHardwareInterface::on_configure(const rclcpp_lifecycle::State & previous_state){

    RCLCPP_INFO(get_node()->get_logger(), "on_configure with previous state: %s", previous_state.label().c_str());

    if(debug_){
        // 调试用的 publisher
        write_time_interval_publishers_ = std::make_shared<realtime_tools::RealtimePublisher<std_msgs::msg::Float32>>(get_node()->create_publisher<std_msgs::msg::Float32>(std::string(get_node()->get_name()) + "/write_time_interval", 10));
        read_time_interval_publishers_ = std::make_shared<realtime_tools::RealtimePublisher<std_msgs::msg::Float32>>(get_node()->create_publisher<std_msgs::msg::Float32>(std::string(get_node()->get_name()) + "/read_time_interval", 10));
        last_read_time_ = get_node()->now();
        last_write_time_ = get_node()->now();
        read_can_frame_publisher_ = std::make_shared<realtime_tools::RealtimePublisher<rm_hardware_interface::msg::RawCan>>(get_node()->create_publisher<rm_hardware_interface::msg::RawCan>(std::string(get_node()->get_name()) + "/read_can_frame", 10));
        write_can_frame_publisher_ = std::make_shared<realtime_tools::RealtimePublisher<rm_hardware_interface::msg::RawCan>>(get_node()->create_publisher<rm_hardware_interface::msg::RawCan>(std::string(get_node()->get_name()) + "/write_can_frame", 10));
        read_time_use_publishers_ = std::make_shared<realtime_tools::RealtimePublisher<std_msgs::msg::Float32>>(get_node()->create_publisher<std_msgs::msg::Float32>(std::string(get_node()->get_name()) + "/read_time_use", 10));
        write_time_use_publishers_ = std::make_shared<realtime_tools::RealtimePublisher<std_msgs::msg::Float32>>(get_node()->create_publisher<std_msgs::msg::Float32>(std::string(get_node()->get_name()) + "/write_time_use", 10));
    }

    // 初始化 CAN 驱动
    can_driver_ = std::make_shared<candriver>(can_port_);

    std::vector<can_frame> can_frame_to_send;
    device_target_receive_headers_.clear();
    device_target_receive_headers_.reserve(devices_.size());
    device_received_target_frame_in_cycle_.assign(devices_.size(), false);

    // 初始化每个 device
    for(size_t i=0; i<devices_.size(); ++i){
        std::vector<can_frame> device_init_frames;
        auto result = devices_[i]->configure(device_init_frames);

        if(result != CallbackReturn::SUCCESS){
            RCLCPP_ERROR(
                get_node()->get_logger(),
                "Failed to configure device '%s'.",
                device_configs_[i].name.c_str()
            );
            return CallbackReturn::ERROR;
        }

        can_frame_to_send.insert(
            can_frame_to_send.end(),
            device_init_frames.begin(),
            device_init_frames.end()
        );

        std::vector<uint16_t> target_headers;
        auto parse_result = parse_target_receive_headers_param(
            device_configs_[i].parameters,
            target_headers,
            device_configs_[i].name
        );
        if(parse_result != CallbackReturn::SUCCESS){
            return CallbackReturn::ERROR;
        }

        std::vector<uint16_t> plugin_headers;
        auto plugin_result = devices_[i]->get_target_receive_headers(plugin_headers);
        if(plugin_result != CallbackReturn::SUCCESS){
            RCLCPP_ERROR(
                get_node()->get_logger(),
                "Failed to get target receive headers for device '%s'.",
                device_configs_[i].name.c_str()
            );
            return CallbackReturn::ERROR;
        }

        target_headers.insert(
            target_headers.end(),
            plugin_headers.begin(),
            plugin_headers.end()
        );
        std::sort(target_headers.begin(), target_headers.end());
        target_headers.erase(
            std::unique(target_headers.begin(), target_headers.end()),
            target_headers.end()
        );
        device_target_receive_headers_.push_back(std::move(target_headers));
    }

    rebuild_receive_dispatch_cache();

    // 发送初始化帧
    for(const auto & frame : can_frame_to_send){
        send_can_frame(frame);
    }

    // 创建 enable/zero 订阅者
    try{
        zero_position_sub_ = get_node()->create_subscription<std_msgs::msg::Bool>(
            zero_position_topic_, 10,
            std::bind(&RM_CanDeviceHardwareInterface::zero_position_callback, this, std::placeholders::_1)
        );

        enable_device_sub_ = get_node()->create_subscription<std_msgs::msg::Bool>(
            enable_device_topic_, 10,
            std::bind(&RM_CanDeviceHardwareInterface::enable_device_callback, this, std::placeholders::_1)
        );
    }
    catch(const std::exception & e){
        RCLCPP_ERROR(get_node()->get_logger(), "Failed to create subscriptions with error: %s", e.what());
        return CallbackReturn::ERROR;
    }

    return CallbackReturn::SUCCESS;
}

CallbackReturn RM_CanDeviceHardwareInterface::on_activate(const rclcpp_lifecycle::State & previous_state){
    RCLCPP_INFO(get_node()->get_logger(), "on_activate with previous state: %s", previous_state.label().c_str());

    for(size_t i=0; i<devices_.size(); ++i){
        std::vector<can_frame> enable_frames;
        auto result = devices_[i]->activate(enable_frames);
        if(result != CallbackReturn::SUCCESS){
            RCLCPP_ERROR(
                get_node()->get_logger(),
                "Failed to activate device '%s'.",
                device_configs_[i].name.c_str()
            );
            return CallbackReturn::ERROR;
        }
        for(const auto & frame : enable_frames){
            send_can_frame(frame);
        }
    }

    return CallbackReturn::SUCCESS;
}

CallbackReturn RM_CanDeviceHardwareInterface::on_deactivate(const rclcpp_lifecycle::State & previous_state){

    RCLCPP_INFO(get_node()->get_logger(), "on_deactivate with previous state: %s", previous_state.label().c_str());


    for(size_t i=0; i<devices_.size(); ++i){
        std::vector<can_frame> enable_frames;
        auto result = devices_[i]->deactivate(enable_frames);
        if(result != CallbackReturn::SUCCESS){
            RCLCPP_ERROR(
                get_node()->get_logger(),
                "Failed to deactivate device '%s'.",
                device_configs_[i].name.c_str()
            );
            return CallbackReturn::ERROR;
        }
        for(const auto & frame : enable_frames){
            send_can_frame(frame);
        }
    }

    return CallbackReturn::SUCCESS;
}

CallbackReturn RM_CanDeviceHardwareInterface::on_cleanup(const rclcpp_lifecycle::State & previous_state){

    RCLCPP_INFO(get_node()->get_logger(), "on_cleanup with previous state: %s", previous_state.label().c_str());

    {
        std::scoped_lock<std::mutex> lock(callback_mutex_);
        zero_position_sub_.reset();
        enable_device_sub_.reset();
    }

    for(size_t i=0; i<devices_.size(); ++i){
        std::vector<can_frame> cleanup_frames;
        auto result = devices_[i]->cleanup(cleanup_frames);
        if(result != CallbackReturn::SUCCESS){
            RCLCPP_ERROR(
                get_node()->get_logger(),
                "Failed to cleanup device '%s'.",
                device_configs_[i].name.c_str()
            );
            return CallbackReturn::ERROR;
        }
        for(const auto & frame : cleanup_frames){
            send_can_frame(frame);
        }
    }

    can_driver_.reset();
    write_time_interval_publishers_.reset();
    read_time_interval_publishers_.reset();
    read_can_frame_publisher_.reset();
    write_can_frame_publisher_.reset();
    read_time_use_publishers_.reset();
    write_time_use_publishers_.reset();

    return CallbackReturn::SUCCESS;

}

CallbackReturn RM_CanDeviceHardwareInterface::on_error(const rclcpp_lifecycle::State & previous_state){
    RCLCPP_INFO(get_node()->get_logger(), "on_error with previous state: %s", previous_state.label().c_str());

    {
        std::scoped_lock<std::mutex> lock(callback_mutex_);
        zero_position_sub_.reset();
        enable_device_sub_.reset();
    }

    // force disable all device
    force_disable_all_device();

    return CallbackReturn::SUCCESS;
}

CallbackReturn RM_CanDeviceHardwareInterface::on_shutdown(const rclcpp_lifecycle::State & previous_state){
    RCLCPP_INFO(get_node()->get_logger(), "on_shutdown with previous state: %s", previous_state.label().c_str());

    {
        std::scoped_lock<std::mutex> lock(callback_mutex_);
        zero_position_sub_.reset();
        enable_device_sub_.reset();
    }
    
    for(size_t i=0; i<devices_.size(); ++i){
        std::vector<can_frame> enable_frames;
        auto result = devices_[i]->shutdown(enable_frames);
        if(result != CallbackReturn::SUCCESS){
            RCLCPP_ERROR(
                get_node()->get_logger(),
                "Failed to shutdown device '%s'.",
                device_configs_[i].name.c_str()
            );
            return CallbackReturn::ERROR;
        }
        for(size_t j=0; j<disable_send_times_; ++j){
            for(const auto & frame : enable_frames){
                send_can_frame(frame);
                std::this_thread::sleep_for(std::chrono::milliseconds(disable_send_interval_ms_));
            }
        }
    }

    can_driver_.reset();
    write_time_interval_publishers_.reset();
    read_time_interval_publishers_.reset();
    read_can_frame_publisher_.reset();
    write_can_frame_publisher_.reset();
    read_time_use_publishers_.reset();
    write_time_use_publishers_.reset();

    return CallbackReturn::SUCCESS;
}

std::vector<StateInterface> RM_CanDeviceHardwareInterface::export_state_interfaces(){
    std::vector<StateInterface> state_interfaces;
    
    for(auto & device : devices_){
        // 获取设备的 state interfaces（使用移动语义）
        auto device_state_interfaces = device->export_state_interfaces();
        
        // 逐个移动元素到目标容器（避免 vector 重新分配时的拷贝）
        for(auto & interface : device_state_interfaces){
            state_interfaces.emplace_back(std::move(interface));
        }
    }
    
    return state_interfaces;  // RVO（返回值优化）不会拷贝
}

std::vector<CommandInterface> RM_CanDeviceHardwareInterface::export_command_interfaces(){
    std::vector<CommandInterface> command_interfaces;
    
    for(auto & device : devices_){
        // 获取设备的 command interfaces（使用移动语义）
        auto device_command_interfaces = device->export_command_interfaces();
        
        // 逐个移动元素到目标容器（避免 vector 重新分配时的拷贝）
        for(auto & interface : device_command_interfaces){
            command_interfaces.emplace_back(std::move(interface));
        }
    }
    
    return command_interfaces;  // RVO（返回值优化）不会拷贝
}

// 工具函数

CallbackReturn RM_CanDeviceHardwareInterface::parse_target_receive_headers_param(
    const std::unordered_map<std::string, std::string>& parameters,
    std::vector<uint16_t>& headers,
    const std::string& device_name
){
    headers.clear();

    const auto param_it = parameters.find("target_receive_headers");
    if(param_it == parameters.end()){
        return CallbackReturn::SUCCESS;
    }

    std::istringstream stream(param_it->second);
    std::string token;
    while(stream >> token){
        try{
            size_t parsed_chars = 0;
            const unsigned long value = std::stoul(token, &parsed_chars, 0);
            if(parsed_chars != token.size()){
                RCLCPP_ERROR(
                    get_node()->get_logger(),
                    "Invalid target_receive_headers token '%s' for device '%s'.",
                    token.c_str(),
                    device_name.c_str()
                );
                return CallbackReturn::ERROR;
            }
            if(value > std::numeric_limits<uint16_t>::max()){
                RCLCPP_ERROR(
                    get_node()->get_logger(),
                    "target_receive_headers token '%s' out of uint16 range for device '%s'.",
                    token.c_str(),
                    device_name.c_str()
                );
                return CallbackReturn::ERROR;
            }
            headers.push_back(static_cast<uint16_t>(value));
        }
        catch(const std::exception & e){
            RCLCPP_ERROR(
                get_node()->get_logger(),
                "Failed to parse target_receive_headers token '%s' for device '%s': %s",
                token.c_str(),
                device_name.c_str(),
                e.what()
            );
            return CallbackReturn::ERROR;
        }
    }

    return CallbackReturn::SUCCESS;
}

void RM_CanDeviceHardwareInterface::rebuild_receive_dispatch_cache(){
    header_device_dispatch_map_.clear();
    device_indices_accept_all_frames_.clear();

    for(size_t device_idx = 0; device_idx < device_target_receive_headers_.size(); ++device_idx){
        const auto & target_headers = device_target_receive_headers_[device_idx];
        if(target_headers.empty()){
            device_indices_accept_all_frames_.push_back(device_idx);
            continue;
        }

        for(const auto header : target_headers){
            header_device_dispatch_map_[header].push_back(device_idx);
        }
    }
}

void RM_CanDeviceHardwareInterface::handle_can_send_result(
    CanIOResult send_result,
    const struct can_frame& frame,
    const char* context
){
    switch(send_result){
    case CanIOResult::OK:
        if(debug_){
            auto can_msg = rm_hardware_interface::msg::RawCan();
            can_msg.id = frame.can_id;
            can_msg.can_dlc = frame.can_dlc;
            for(int i=0; i<8; i++){
                can_msg.data[i] = frame.data[i];
            }
            write_can_frame_publisher_->try_publish(can_msg);
        }
        break;
    case CanIOResult::WOULD_BLOCK:
        RCLCPP_WARN_THROTTLE(
            get_node()->get_logger(),
            *get_clock(),
            5000,
            "CAN send would block during %s, frame 0x%X is skipped this cycle.",
            context,
            frame.can_id
        );
        break;
    case CanIOResult::ERROR:
        if(can_driver_->reopenCanSocket()){
            RCLCPP_WARN(
                get_node()->get_logger(),
                "CAN send failed during %s for frame 0x%X, socket reopened successfully.",
                context,
                frame.can_id
            );
        }
        else{
            RCLCPP_ERROR(
                get_node()->get_logger(),
                "CAN send failed during %s for frame 0x%X, socket reopen failed.",
                context,
                frame.can_id
            );
        }
        break;
    case CanIOResult::NO_DATA:
        break;
    }
}

uint32_t RM_CanDeviceHardwareInterface::normalize_can_header(canid_t can_id){
    return static_cast<uint32_t>(can_id & CAN_EFF_MASK);
}

void RM_CanDeviceHardwareInterface::send_can_frame(const struct can_frame& frame){
    handle_can_send_result(can_driver_->sendMessage(frame), frame, "send_can_frame");
}

void RM_CanDeviceHardwareInterface::zero_position_callback(const std_msgs::msg::Bool::SharedPtr msg){
    if(!msg->data){
        return;
    }

    std::scoped_lock<std::mutex> lock(callback_mutex_);
    for(const auto & device : devices_){
        device->zero();
    }
}

void RM_CanDeviceHardwareInterface::enable_device_callback(const std_msgs::msg::Bool::SharedPtr msg){
    std::scoped_lock<std::mutex> lock(callback_mutex_);
    if(msg->data){
        for(const auto & device : devices_){
            device->enable();
        }
    }
    else{
        for(const auto & device : devices_){
            device->disable();
        }
    }
}

void RM_CanDeviceHardwareInterface::force_disable_all_device(){

    if(can_driver_ == nullptr){
        RCLCPP_ERROR(get_node()->get_logger(), "CAN driver is not initialized! Cannot force disable devices.");
        return;
    }

    RCLCPP_WARN(get_node()->get_logger(), "Force disable all devices!");
    for(const auto & device : devices_){
        const auto & disable_frames = device->get_disable_frames();
        for(const auto & frame : disable_frames){
            send_can_frame(frame);
        }
    }
}

// write / read

return_type RM_CanDeviceHardwareInterface::read(const rclcpp::Time & time, const rclcpp::Duration & period){

    (void) time;
    (void) period;

    if(debug_){
        auto now = get_node()->now();
        auto read_interval = now - last_read_time_;
        std_msgs::msg::Float32 read_interval_msg;
        read_interval_msg.data = static_cast<float>(read_interval.seconds());
        read_time_interval_publishers_->try_publish(read_interval_msg);
        last_read_time_ = now;
    }

    auto start_time = std::chrono::high_resolution_clock::now();

    if(!can_driver_){
        RCLCPP_ERROR_THROTTLE(get_node()->get_logger(), *get_clock(), 5000, "CAN driver is not initialized in read().");
        return return_type::ERROR;
    }

    try{
        if(device_received_target_frame_in_cycle_.size() != devices_.size()){
            device_received_target_frame_in_cycle_.assign(devices_.size(), false);
        }
        else{
            std::fill(
                device_received_target_frame_in_cycle_.begin(),
                device_received_target_frame_in_cycle_.end(),
                false
            );
        }

        read_frames_.clear();
        CanIOResult read_result = CanIOResult::NO_DATA;

        if(can_read_mode_ == CanReadMode::READ_ALL){
            read_result = can_driver_->receiveAllMessages(read_frames_);
        }
        else{
            read_result = can_driver_->receiveAllUniqueMessages(read_frames_);
        }

        if(read_result == CanIOResult::ERROR){
            if(can_driver_->reopenCanSocket()){
                RCLCPP_WARN(get_node()->get_logger(), "CAN read failed and socket reopened successfully.");
            }
            else{
                RCLCPP_ERROR(get_node()->get_logger(), "CAN read failed and socket reopen failed.");
            }
            return return_type::ERROR;
        }

        if(read_result == CanIOResult::NO_DATA){
            RCLCPP_DEBUG_STREAM_THROTTLE(get_node()->get_logger(), *get_clock(), 5000, "No CAN frame received in read cycle, this may caused by low CAN bus traffic not a error.");
        }

        for (auto & received_frame : read_frames_){
            if(debug_){
                auto can_msg = rm_hardware_interface::msg::RawCan();
                can_msg.id = received_frame.can_id;
                can_msg.can_dlc = received_frame.can_dlc;
                for(int i=0; i<8; i++){
                    can_msg.data[i] = received_frame.data[i];
                }
                read_can_frame_publisher_->try_publish(can_msg);
            }

            const auto dispatch_result = [&](size_t device_idx) {
                auto & device = devices_[device_idx];
                auto result = device->read(received_frame);
                if(result == CanProcessResult::SUCCESS){
                    device_received_target_frame_in_cycle_[device_idx] = true;
                }
                else if(result == CanProcessResult::ERROR){
                    RCLCPP_ERROR(get_node()->get_logger(), "Error when processing CAN frame with ID: 0x%X in devices %s", received_frame.can_id, device->get_name().c_str());
                }
            };

            for (const auto device_idx : device_indices_accept_all_frames_){
                dispatch_result(device_idx);
            }

            const uint32_t normalized_header = normalize_can_header(received_frame.can_id);
            if(normalized_header <= std::numeric_limits<uint16_t>::max()){
                auto header_it = header_device_dispatch_map_.find(static_cast<uint16_t>(normalized_header));
                if(header_it != header_device_dispatch_map_.end()){
                    for (const auto device_idx : header_it->second){
                        dispatch_result(device_idx);
                    }
                }
            }
        }
    }
    catch(const std::exception & e){
        RCLCPP_ERROR(get_node()->get_logger(), "Exception when reading CAN message: %s", e.what());
        return return_type::ERROR;
    }

    // 检查设备读丢失情况
    const size_t count_n = std::min(devices_.size(), device_read_lost_counts_.size());
    for(size_t i = 0; i < count_n; i++){
        if(i < device_received_target_frame_in_cycle_.size() && device_received_target_frame_in_cycle_[i]){
            device_read_lost_counts_[i] = 0;
            continue;
        }

        device_read_lost_counts_[i]++;
        if(device_read_lost_counts_[i] > 1000){
            RCLCPP_WARN(get_node()->get_logger(), "Device %s read lost count exceeded 1000", devices_[i]->get_name().c_str());
            device_read_lost_counts_[i] = 0;
        }
    }

    if(debug_){
        auto end_time =  std::chrono::high_resolution_clock::now();
        auto read_time_use = std::chrono::duration_cast<std::chrono::microseconds>(end_time - start_time).count();
        std_msgs::msg::Float32 read_time_use_msg;
        read_time_use_msg.data = static_cast<float>(read_time_use) / 1000000.0f;
        read_time_use_publishers_->try_publish(read_time_use_msg);
    }

    return return_type::OK;

}

return_type RM_CanDeviceHardwareInterface::write(const rclcpp::Time & time, const rclcpp::Duration & period){

    (void) time;
    (void) period;

    if(debug_){
        auto now = get_node()->now();
        auto write_interval = now - last_write_time_;
        std_msgs::msg::Float32 write_interval_msg;
        write_interval_msg.data = static_cast<float>(write_interval.seconds());
        write_time_interval_publishers_->try_publish(write_interval_msg);
        last_write_time_ = now;
    }

    auto start_time = std::chrono::high_resolution_clock::now();

    if(!can_driver_){
        RCLCPP_ERROR_THROTTLE(get_node()->get_logger(), *get_clock(), 5000, "CAN driver is not initialized in write().");
        return return_type::ERROR;
    }

    try{
        write_frames_to_send_.clear();
        for (const auto & device : devices_){
            device->write(write_frames_to_send_);
        }

        for (const auto & [can_id, frame] : write_frames_to_send_){
            (void)can_id;
            handle_can_send_result(can_driver_->sendMessage(frame), frame, "write");
        }
    }
    catch(const std::exception & e){
        RCLCPP_ERROR(get_node()->get_logger(), "Exception when writing CAN message: %s", e.what());
        return return_type::ERROR;
    }

    if(debug_){
        auto end_time =  std::chrono::high_resolution_clock::now();
        auto write_time_use = std::chrono::duration_cast<std::chrono::microseconds>(end_time - start_time).count();
        std_msgs::msg::Float32 write_time_use_msg;
        write_time_use_msg.data = static_cast<float>(write_time_use) / 1000000.0f;
        write_time_use_publishers_->try_publish(write_time_use_msg);
    }

    return return_type::OK;
}

void RM_CanDeviceHardwareInterface::mix_config(const std::unordered_map<std::string, std::string>& general_config, std::unordered_map<std::string, std::string>& specific_config){
    for(const auto & [key, value] : general_config){
        if(specific_config.find(key) == specific_config.end()){
            specific_config[key] = value;
        }
    }
}

} // namespace RM_hardware_interface

#include <pluginlib/class_list_macros.hpp>
PLUGINLIB_EXPORT_CLASS(RM_hardware_interface::RM_CanDeviceHardwareInterface, hardware_interface::SystemInterface);
