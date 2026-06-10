#include "rm_candevice_hardware_interface/dm_motor_interface.hpp"

#include <array>

namespace RM_hardware_interface{

void DMMotor::init_debug_publishers_(){

    // debug
    if(params_.find("debug") != params_.end()){
        const std::string& debug_str = params_.at("debug");
        debug_enable_ = (debug_str == "1" || debug_str == "true" || debug_str == "True");
    }else{
        debug_enable_ = false;
    }
    RCLCPP_INFO(
        *get_logger(),
        "DM motor '%s' debug publishing is %s",
        get_name().c_str(),
        debug_enable_ ? "enabled" : "disabled"
    );


	if(!debug_enable_){
		return;
	}

	auto node_ptr = get_node().lock();
	if(!node_ptr){
		RCLCPP_ERROR_STREAM(*get_logger(), "Failed to lock node weak_ptr during debug publisher init for '" << get_name() << "'");
		return;
	}

	debug_state_publishers_.clear();
	debug_ref_publishers_.clear();

	const std::vector<std::string> state_topics = {
		"/state/position",
		"/state/velocity",
		"/state/effort",
		"/state/temperature",
		"/state/temperature_rotor",
		"/state/error_label"
	};

	for(const auto& topic : state_topics){
		debug_state_publishers_.push_back(
			std::make_shared<realtime_tools::RealtimePublisher<std_msgs::msg::Float32>>(
				node_ptr->create_publisher<std_msgs::msg::Float32>(get_name() + topic, 10)
			)
		);
	}

	std::vector<std::string> ref_topics;
	switch (control_model_){
	case ControlModel::MIT:
		ref_topics = {"/ref/position_des", "/ref/velocity_des", "/ref/torque_ff", "/ref/kp", "/ref/kd"};
		break;
	case ControlModel::POSITION:
		ref_topics = {"/ref/position", "/ref/velocity"};
		break;
	case ControlModel::VELOCITY:
		ref_topics = {"/ref/velocity"};
		break;
	case ControlModel::EFFORT:
		ref_topics = {"/ref/effort"};
		break;
	default:
		break;
	}

	for(const auto& topic : ref_topics){
		debug_ref_publishers_.push_back(
			std::make_shared<realtime_tools::RealtimePublisher<std_msgs::msg::Float32>>(
				node_ptr->create_publisher<std_msgs::msg::Float32>(get_name() + topic, 10)
			)
		);
	}

	debug_overtemp_publisher_ = std::make_shared<realtime_tools::RealtimePublisher<std_msgs::msg::Float32>>(
		node_ptr->create_publisher<std_msgs::msg::Float32>(get_name() + "/state/over_temperature", 10)
	);
}

void DMMotor::publish_debug_states_(){
	if(!debug_enable_ || debug_state_publishers_.empty() || state_interfaces_.empty()){
		return;
	}

	if(debug_state_publishers_.size() != state_interfaces_.size()){
		RCLCPP_WARN_STREAM_THROTTLE(
			*get_logger(),
			*get_clock(),
			5000,
			"DM motor " << get_name() << " debug state publishers size mismatch: "
			<< debug_state_publishers_.size() << " vs " << state_interfaces_.size()
		);
		return;
	}

	const size_t n = debug_state_publishers_.size();
	for(size_t i = 0; i < n; ++i){
		auto& pub = debug_state_publishers_[i];
		if(!pub){
			continue;
		}
		if(pub->trylock()){
			pub->msg_.data = static_cast<float>(state_interfaces_[i]);
			pub->unlockAndPublish();
		}
	}

	if(debug_overtemp_publisher_ && debug_overtemp_publisher_->trylock()){
		debug_overtemp_publisher_->msg_.data = over_temperature_ ? 1.0f : 0.0f;
		debug_overtemp_publisher_->unlockAndPublish();
	}
}

void DMMotor::publish_debug_refs_(){
	if(!debug_enable_ || debug_ref_publishers_.empty() || command_interfaces_.empty()){
		return;
	}

	static const std::array<int, 5> kMitIndices = {
		COMMAND_MIT_POSITION_INDEX,
		COMMAND_MIT_VELOCITY_INDEX,
		COMMAND_MIT_TORQUE_INDEX,
		COMMAND_MIT_KP_INDEX,
		COMMAND_MIT_KD_INDEX
	};
	static const std::array<int, 2> kPvIndices = {
		COMMAND_PV_POSITION_INDEX,
		COMMAND_PV_VELOCITY_INDEX
	};
	static const std::array<int, 1> kVelIndices = {
		COMMAND_V_VELOCITY_INDEX
	};
	static const std::array<int, 1> kEffortIndices = {
		COMMAND_E_EFFORT_INDEX
	};

	const int* indices_ptr = nullptr;
	size_t indices_size = 0;
	switch (control_model_){
	case ControlModel::MIT:
		indices_ptr = kMitIndices.data();
		indices_size = kMitIndices.size();
		break;
	case ControlModel::POSITION:
		indices_ptr = kPvIndices.data();
		indices_size = kPvIndices.size();
		break;
	case ControlModel::VELOCITY:
		indices_ptr = kVelIndices.data();
		indices_size = kVelIndices.size();
		break;
	case ControlModel::EFFORT:
		indices_ptr = kEffortIndices.data();
		indices_size = kEffortIndices.size();
		break;
	default:
		return;
	}

	if(debug_ref_publishers_.size() != indices_size){
		RCLCPP_WARN_STREAM_THROTTLE(
			*get_logger(),
			*get_clock(),
			5000,
			"DM motor " << get_name() << " debug ref publishers size mismatch: "
			<< debug_ref_publishers_.size() << " vs " << indices_size
		);
		return;
	}

	const size_t n = indices_size;
	for(size_t i = 0; i < n; ++i){
		const int idx = indices_ptr[i];
		if(idx < 0 || static_cast<size_t>(idx) >= command_interfaces_.size()){
			continue;
		}
		auto& pub = debug_ref_publishers_[i];
		if(!pub){
			continue;
		}
		if(pub->trylock()){
			pub->msg_.data = static_cast<float>(command_interfaces_[idx]);
			pub->unlockAndPublish();
		}
	}
}

} // namespace RM_hardware_interface
