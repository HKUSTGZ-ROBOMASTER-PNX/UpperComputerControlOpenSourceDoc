#include "rm_ecat2can/rm_ecat2can.hpp"

namespace RM_ECAT2CAN{

Ethercat2CanMaster::Ethercat2CanMaster(const std::string &node_name, const rclcpp::NodeOptions &options)
: Node(node_name, options){

    // 获取参数
    try{
        std::shared_ptr<rm_ecat2can_master::ParamListener> parameter_client = std::make_shared<rm_ecat2can_master::ParamListener>(this->get_node_parameters_interface());

        params_ = parameter_client->get_params();
    }
    catch(const std::exception& e){
        MELO_ERROR_STREAM("Failed to get parameters: " << e.what());
        throw;
    }

    // 设置优先级
    // 设置线程优先级
    pid_t pid = getpid();
    struct sched_param param;
    param.sched_priority = params_.thread_priority;

    if (sched_setscheduler(pid, SCHED_FIFO, &param) == -1) {
        MELO_ERROR_STREAM("Failed to set real-time scheduler: " << strerror(errno));
        MELO_ERROR_STREAM("Need root privileges for real-time scheduling.");
    }

    // 初始化通信频率
    if(params_.communicate_rate > 0){
        communicate_rate_ = std::make_shared<rclcpp::Rate>(params_.communicate_rate);
    }
    else{
        communicate_rate_ = nullptr;
    }

    // 初始化实时发布器
    if (params_.debug) {
        read_time_publisher_ = std::make_shared<realtime_tools::RealtimePublisher<std_msgs::msg::Int32>>(
            this->create_publisher<std_msgs::msg::Int32>(this->get_name() + std::string("/read_time"), 10)
        );
        write_time_publisher_ = std::make_shared<realtime_tools::RealtimePublisher<std_msgs::msg::Int32>>(
            this->create_publisher<std_msgs::msg::Int32>(this->get_name() + std::string("/write_time"), 10)
        );
    }

    // 初始化置零服务
    reset_service_.reserve(params_.slave_names.size());
    for(const auto& slave_name : params_.slave_names){
        auto service = this->create_service<std_srvs::srv::Trigger>(
            std::string(this->get_name()) + "/" + slave_name + "/reset",
            std::bind(&Ethercat2CanMaster::resetCallback, this, slave_name, std::placeholders::_1, std::placeholders::_2)
        );
        reset_service_.push_back(service);
    }

    // 初始化从站
    if(!params_.slave_addresses.empty() && params_.slave_addresses.size() != params_.slave_names.size()){
        throw std::runtime_error("Slave addresses size does not match slave names size");
    }

    if(params_.slave_addresses.empty()){
        for(std::size_t i=1 ; i<=params_.slave_names.size(); ++i){
            params_.slave_addresses.push_back(i);
        }
    }

    slaves_name_map_.reserve(params_.slave_names.size());
    
    // initialize EtherCAT bus communication
    if(initBus()){
        MELO_INFO("ECAT BUS initialized successfully.");
    } else {
        shutDownBus();
        MELO_ERROR("Failed to initialize ECAT BUS.");
    }

    // 启动通信线程
    communicate_thread_ = std::make_unique<std::thread>(&Ethercat2CanMaster::communicateLoop, this);

    MELO_INFO("Ethercat2CanMaster node initialized.");

}

bool Ethercat2CanMaster::initBus() {

    // 初始化EtherCAT总线
    bus_ = std::make_unique<soem_interface_rsl::EthercatBusBase>(params_.bus_name);
    std::unordered_map<std::string, std::shared_ptr<Ethercat2CanSlave>> next_slaves_name_map;
    next_slaves_name_map.reserve(params_.slave_names.size());

    if(!bus_->busIsAvailable()){
        MELO_ERROR_STREAM("EtherCAT bus " << params_.bus_name << " is not available.");
        return false;
    }
    if(!bus_->busIsOk()){
        MELO_ERROR_STREAM("EtherCAT bus " << params_.bus_name << " is not OK.");
        return false;
    }

    for(size_t i=0; i<params_.slave_names.size(); ++i){

        rm_ecat2can_slave::ParamListener param_listener(this->get_node_parameters_interface(), params_.slave_names[i]);
        rm_ecat2can_slave::Params slave_params = param_listener.get_params();

        auto slave = std::make_shared<Ethercat2CanSlave>(params_.slave_names[i], bus_.get(), params_.slave_addresses[i], slave_params);
        if(!bus_->addSlave(slave)){
            MELO_ERROR_STREAM("Failed to add slave: " << params_.slave_names[i] << " at address: " << params_.slave_addresses[i]);
        }
        else{
            next_slaves_name_map.emplace(params_.slave_names[i], slave);
        }
    }

    // if(bus_->getNumberOfSlaves() == 0){
    //     MELO_ERROR("No slaves config ok on the EtherCAT bus.");
    //     return false;
    // }

    if (!bus_->startup(true)) {
        MELO_ERROR("Failed to startup EtherCAT bus.");
        return false;
    }

    for (size_t i = 0; i < params_.slave_names.size(); ++i) {
        MELO_INFO_STREAM("Initialized slave: " << params_.slave_names[i] << " at address: " << params_.slave_addresses[i]);
        bus_->setState(soem_interface_rsl::ETHERCAT_SM_STATE::OPERATIONAL, params_.slave_addresses[i]);

        if (!bus_->waitForState(soem_interface_rsl::ETHERCAT_SM_STATE::OPERATIONAL, params_.slave_addresses[i])) {
            MELO_ERROR_STREAM("Slave " << params_.slave_names[i] << " failed to reach OPERATIONAL state.");
        }
    }

    {
        std::lock_guard<std::mutex> lock(slaves_name_map_mutex_);
        slaves_name_map_ = std::move(next_slaves_name_map);
    }

    return true;

}

bool Ethercat2CanMaster::shutDownBus() {
    {
        std::lock_guard<std::mutex> lock(slaves_name_map_mutex_);
        slaves_name_map_.clear();
    }

    if (bus_) {
        bus_->shutdown();
        bus_.reset();
    }
    MELO_INFO("EtherCAT bus shut down successfully.");
    return true;
}

void Ethercat2CanMaster::communicateLoop() {
    std_msgs::msg::Int32 msg_;
    MELO_INFO("Starting EtherCAT communication loop.");
    while (communicate_thread_running_ && rclcpp::ok()) {
        bool success = bus_!= nullptr && bus_->busIsAvailable() && bus_->busIsOk();

        if(!success){
            MELO_WARN("EtherCAT communication error detected, attempting to reset bus.");
            if(!resetBus()){
                MELO_ERROR("Failed to reset EtherCAT bus.");
            }
        }

        if(success){


            auto start_time = std::chrono::high_resolution_clock::now();

            success = bus_->updateWrite() && success;
            auto write_time = std::chrono::high_resolution_clock::now();
            success = bus_->updateRead() && success;
            auto read_time = std::chrono::high_resolution_clock::now();

            if (params_.debug) {
                msg_.data = static_cast<int32_t>(std::chrono::duration_cast<std::chrono::microseconds>(write_time - start_time).count());
                write_time_publisher_->try_publish(msg_);

                msg_.data = static_cast<int32_t>(std::chrono::duration_cast<std::chrono::microseconds>(read_time - write_time).count());
                read_time_publisher_->try_publish(msg_);
            }

            if(!success){
                MELO_WARN("EtherCAT communication error during updateRead/updateWrite.");
            }

        }

        // 控制循环频率
        if(communicate_rate_ && !communicate_rate_->sleep()){
            communicate_rate_->reset();
            loop_loss_counter_ ++ ;
            if(loop_loss_counter_ >= LOOP_LOSS_THRESHOLD){
                MELO_WARN("EtherCAT communication loop overrun threshold exceeded. %d consecutive overruns.", loop_loss_counter_);
                loop_loss_counter_ = 0;
            }
        }
        else{
            loop_loss_counter_ = 0;
        }
    }
    MELO_INFO("Stopping EtherCAT communication loop.");
}

bool Ethercat2CanMaster::resetBus() {
    shutDownBus();
    if(!initBus()){
        MELO_ERROR("Failed to re-initialize EtherCAT bus during reset.");
        shutDownBus();
        return false;
    }
    MELO_INFO("EtherCAT bus reset successfully.");
    return true;
}

void Ethercat2CanMaster::resetCallback(const std::string& target_slave, const std::shared_ptr<std_srvs::srv::Trigger::Request> request, std::shared_ptr<std_srvs::srv::Trigger::Response> response){
    (void)request;

    std::shared_ptr<Ethercat2CanSlave> target;
    {
        std::lock_guard<std::mutex> lock(slaves_name_map_mutex_);
        auto it = slaves_name_map_.find(target_slave);
        if(it != slaves_name_map_.end()){
            target = it->second;
        }
    }

    if(target){
        target->sendReset();
        response->success = true;
        response->message = "Send Reset successful";
    }
    else{
        response->success = false;
        response->message = "Slave not found: " + target_slave;
    }
}

Ethercat2CanMaster::~Ethercat2CanMaster() {
    // 停止通信线程
    communicate_thread_running_ = false;
    if (communicate_thread_ && communicate_thread_->joinable()) {
        communicate_thread_->join();
    }

    shutDownBus();

    MELO_INFO("Ethercat2CanMaster node shut down.");
}

}// namespace RM_ECAT2CAN
