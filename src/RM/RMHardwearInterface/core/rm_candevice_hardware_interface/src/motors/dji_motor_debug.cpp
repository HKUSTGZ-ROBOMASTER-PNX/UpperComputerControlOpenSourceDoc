#include "rm_candevice_hardware_interface/dji_motor_interface.hpp"

#include <array>

namespace RM_hardware_interface{

void DJIMotor::init_debug_publishers_(){

    // debug
    if(params_.find("debug") != params_.end()){
        const std::string& debug_str = params_.at("debug");
        debug_enable_ = (debug_str == "1" || debug_str == "true" || debug_str == "True");
    }else{
        debug_enable_ = false;
    }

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

	static const std::array<std::string, 4> kStateTopics = {
		"/state/position",
		"/state/velocity",
		"/state/effort",
		"/state/current"
	};

	for(const auto& topic : kStateTopics){
		debug_state_publishers_.push_back(
			std::make_shared<realtime_tools::RealtimePublisher<std_msgs::msg::Float32>>(
				node_ptr->create_publisher<std_msgs::msg::Float32>(get_name() + topic, 10)
			)
		);
	}

	if(have_temperature_){
		debug_state_publishers_.push_back(
			std::make_shared<realtime_tools::RealtimePublisher<std_msgs::msg::Float32>>(
				node_ptr->create_publisher<std_msgs::msg::Float32>(get_name() + std::string("/state/temperature"), 10)
			)
		);
	}

	static const std::array<std::string, 1> kEffortRefTopics = {
		"/ref/effort"
	};
	static const std::array<std::string, 1> kCurrentRefTopics = {
		"/ref/current"
	};

	const std::string* ref_topics_ptr = nullptr;
	size_t ref_topics_size = 0;
	if(current_control_){
		ref_topics_ptr = kCurrentRefTopics.data();
		ref_topics_size = kCurrentRefTopics.size();
	}else{
		ref_topics_ptr = kEffortRefTopics.data();
		ref_topics_size = kEffortRefTopics.size();
	}

	for(size_t i = 0; i < ref_topics_size; ++i){
		const auto& topic = ref_topics_ptr[i];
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

void DJIMotor::publish_debug_states_(){
	if(!debug_enable_ || debug_state_publishers_.empty() || state_interfaces_.empty()){
		return;
	}

	if(debug_state_publishers_.size() != state_interfaces_.size()){
		RCLCPP_WARN_STREAM_THROTTLE(
			*get_logger(),
			*get_clock(),
			5000,
			"DJI motor " << get_name() << " debug state publishers size mismatch: "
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

void DJIMotor::publish_debug_refs_(){
	if(!debug_enable_ || debug_ref_publishers_.empty() || command_interfaces_.empty()){
		return;
	}

	static const std::array<int, 1> kCommandIndices = {
		COMMAND_EFFORT_OR_CURRENT_INDEX
	};

	if(debug_ref_publishers_.size() != kCommandIndices.size()){
		RCLCPP_WARN_STREAM_THROTTLE(
			*get_logger(),
			*get_clock(),
			5000,
			"DJI motor " << get_name() << " debug ref publishers size mismatch: "
			<< debug_ref_publishers_.size() << " vs " << kCommandIndices.size()
		);
		return;
	}

	const size_t n = kCommandIndices.size();
	for(size_t i = 0; i < n; ++i){
		const int idx = kCommandIndices[i];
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
