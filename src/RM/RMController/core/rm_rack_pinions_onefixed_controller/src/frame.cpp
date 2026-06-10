#include "rm_rack_pinions_onefixed_controller/rm_rack_pinions_onefixed_controller.hpp"

#include <cmath>
#include <functional>

namespace RM_hardware_interface
{

    RMRackPinionsOnefixedController::RMRackPinionsOnefixedController()
        : controller_interface::ChainableControllerInterface()
    {
    }

    controller_interface::CallbackReturn RMRackPinionsOnefixedController::on_init()
    {
        RCLCPP_INFO(get_node()->get_logger(), "Initializing RMRackPinionsOnefixedController");

        try
        {
            param_listener_ =
                std::make_shared<rm_rack_pinions_onefixed_controller::ParamListener>(get_node());
        }
        catch (const std::exception &e)
        {
            RCLCPP_ERROR(get_node()->get_logger(), "Failed to create ParamListener: %s", e.what());
            return controller_interface::CallbackReturn::ERROR;
        }

        zero_state_.store(RackZeroState::UNZEROED, std::memory_order_relaxed);
        zero_requested_.store(false, std::memory_order_relaxed);
        force_zero_requested_.store(false, std::memory_order_relaxed);
        rise_command_latched_.store(false, std::memory_order_relaxed);
        down_command_latched_.store(false, std::memory_order_relaxed);
        control_mode_reset_requested_.store(true, std::memory_order_relaxed);
        motion_session_reset_requested_.store(false, std::memory_order_relaxed);
        velocity_pid_.reset();
        reset_motion_timeout_state_();

        RCLCPP_INFO(get_node()->get_logger(), "RMRackPinionsOnefixedController initialized");
        return controller_interface::CallbackReturn::SUCCESS;
    }

    controller_interface::InterfaceConfiguration
    RMRackPinionsOnefixedController::command_interface_configuration() const
    {
        controller_interface::InterfaceConfiguration config;
        config.type = controller_interface::interface_configuration_type::INDIVIDUAL;
        config.names.push_back(params_.motor_command_effort);
        return config;
    }

    controller_interface::InterfaceConfiguration
    RMRackPinionsOnefixedController::state_interface_configuration() const
    {
        controller_interface::InterfaceConfiguration config;
        config.type = controller_interface::interface_configuration_type::INDIVIDUAL;
        config.names.push_back(params_.motor_state_position);
        config.names.push_back(params_.motor_state_velocity);
        config.names.push_back(params_.motor_state_effort);
        return config;
    }

    std::vector<hardware_interface::CommandInterface>
    RMRackPinionsOnefixedController::on_export_reference_interfaces()
    {
        std::vector<hardware_interface::CommandInterface> interfaces;
        reference_interfaces_.resize(1, 0.0);
        interfaces.emplace_back(
            std::string(get_node()->get_name()) + "/" + params_.pinion_name,
            "effort",
            &reference_interfaces_[EXPORT_PINION_COMMAND_EFFORT_INDEX_]);
        return interfaces;
    }

    std::vector<hardware_interface::StateInterface>
    RMRackPinionsOnefixedController::on_export_state_interfaces()
    {
        std::vector<hardware_interface::StateInterface> interfaces;
        state_interfaces_values_.resize(3, 0.0);
        interfaces.emplace_back(
            std::string(get_node()->get_name()) + "/" + params_.pinion_name,
            "position",
            &state_interfaces_values_[EXPORT_PINION_STATE_POSITION_INDEX_]);
        interfaces.emplace_back(
            std::string(get_node()->get_name()) + "/" + params_.pinion_name,
            "velocity",
            &state_interfaces_values_[EXPORT_PINION_STATE_VELOCITY_INDEX_]);
        interfaces.emplace_back(
            std::string(get_node()->get_name()) + "/" + params_.pinion_name,
            "effort",
            &state_interfaces_values_[EXPORT_PINION_STATE_EFFORT_INDEX_]);
        return interfaces;
    }

    controller_interface::CallbackReturn
    RMRackPinionsOnefixedController::on_cleanup(const rclcpp_lifecycle::State &previous_state)
    {
        RCLCPP_INFO(get_node()->get_logger(), "Cleaning up from %s",
                    previous_state.label().c_str());

        rise_sub_.reset();
        down_sub_.reset();
        zero_sub_.reset();
        force_zero_sub_.reset();
        tuning_float_subs_.clear();

        zero_state_pub_.reset();
        state_pub_.reset();
        debug_motion_mode_pub_.reset();
        debug_motor_state_effort_pub_.reset();
        debug_pinion_command_effort_pub_.reset();
        debug_motor_command_effort_pub_.reset();
        debug_motor_expand_position_pub_.reset();
        debug_motor_linear_position_pub_.reset();
        debug_pinion_position_pub_.reset();
        debug_pinion_velocity_pub_.reset();
        debug_pinion_effort_pub_.reset();
        debug_limit_blocked_pub_.reset();
        debug_target_pinion_velocity_pub_.reset();
        debug_friction_ff_pub_.reset();
        debug_friction_viscous_term_pub_.reset();
        debug_friction_static_term_pub_.reset();
        debug_gravity_ff_pub_.reset();
        debug_support_ff_pub_.reset();
        debug_down_stage_pub_.reset();
        debug_down_block_counter_pub_.reset();
        debug_pid_error_pub_.reset();
        debug_pid_p_term_pub_.reset();
        debug_pid_i_term_pub_.reset();
        debug_pid_d_term_pub_.reset();
        debug_pid_output_pub_.reset();
        debug_pid_integral_state_pub_.reset();

        reset_runtime_flags_();
        zero_requested_.store(false, std::memory_order_relaxed);
        force_zero_requested_.store(false, std::memory_order_relaxed);
        rise_command_latched_.store(false, std::memory_order_relaxed);
        down_command_latched_.store(false, std::memory_order_relaxed);
        reset_control_mode_();
        reset_pid_and_stage_state_();
        reset_motion_timeout_state_();
        motor_circle_counter_.reset();
        zero_state_.store(RackZeroState::UNZEROED, std::memory_order_relaxed);

        return controller_interface::CallbackReturn::SUCCESS;
    }

    controller_interface::CallbackReturn
    RMRackPinionsOnefixedController::on_configure(const rclcpp_lifecycle::State &previous_state)
    {
        RCLCPP_INFO(
            get_node()->get_logger(),
            "Configuring RMRackPinionsOnefixedController from %s",
            previous_state.label().c_str());

        try
        {
            params_ = param_listener_->get_params();
        }
        catch (const std::exception &e)
        {
            RCLCPP_ERROR(get_node()->get_logger(), "Could not get parameters: %s", e.what());
            return controller_interface::CallbackReturn::ERROR;
        }

        auto infer_interface = [](const std::string &motor_name, const std::string &suffix)
        {
            return motor_name + "/" + suffix;
        };

        params_.motor_state_position = params_.motor_state_position.empty() ? infer_interface(params_.motor, "position") : params_.motor_state_position;
        params_.motor_state_velocity = params_.motor_state_velocity.empty() ? infer_interface(params_.motor, "velocity") : params_.motor_state_velocity;
        params_.motor_state_effort = params_.motor_state_effort.empty() ? infer_interface(params_.motor, "effort") : params_.motor_state_effort;
        params_.motor_command_effort = params_.motor_command_effort.empty() ? infer_interface(params_.motor, "effort") : params_.motor_command_effort;

        chainable_ = params_.chainable;
        debug_mode_ = params_.debug_mode;
        pinion_radius_ = params_.pinion_radius;
        max_pinion_travel_ = params_.max_pinion_travel;
        zero_pinion_position_ = params_.zero_pinion_position;
        zeroing_motor_effort_command_ = params_.zeroing_motor_effort;
        holding_pinion_effort_ = params_.holding_pinion_effort;
        rise_to_holding_frames_ = static_cast<uint32_t>(params_.rise_to_holding_frames);
        rise_target_pinion_velocity_ = params_.rise_target_pinion_velocity;
        down_target_pinion_velocity_ = params_.down_target_pinion_velocity;
        rise_timeout_ = params_.rise_timeout;
        down_timeout_ = params_.down_timeout;
        disable_detect_frames_ = params_.disable_detect_frames;
        block_velocity_tolerance_ = params_.block_velocity_tolerance;
        down_block_detect_frames_ = params_.down_block_detect_frames;
        max_abs_pinion_effort_ = params_.max_abs_pinion_effort;
        max_abs_motor_effort_ = params_.max_abs_motor_effort;
        friction_co_.store(params_.friction_co, std::memory_order_relaxed);
        static_friction_.store(params_.static_friction, std::memory_order_relaxed);
        gravity_pinion_effort_ff_.store(params_.gravity_pinion_effort_ff,
                                        std::memory_order_relaxed);
        support_pinion_effort_ff_.store(params_.support_pinion_effort_ff,
                                        std::memory_order_relaxed);

        if (params_.motor.empty())
        {
            RCLCPP_ERROR(get_node()->get_logger(), "motor must not be empty.");
            return controller_interface::CallbackReturn::ERROR;
        }
        if (params_.pinion_name.empty())
        {
            RCLCPP_ERROR(get_node()->get_logger(), "pinion_name must not be empty.");
            return controller_interface::CallbackReturn::ERROR;
        }
        if (pinion_radius_ <= 0.0 || !std::isfinite(pinion_radius_))
        {
            RCLCPP_ERROR(get_node()->get_logger(), "pinion_radius must be finite and positive.");
            return controller_interface::CallbackReturn::ERROR;
        }
        if (params_.maximum_rotational_range <= 0.0 ||
            !std::isfinite(params_.maximum_rotational_range))
        {
            RCLCPP_ERROR(
                get_node()->get_logger(),
                "maximum_rotational_range must be finite and positive.");
            return controller_interface::CallbackReturn::ERROR;
        }
        if (max_pinion_travel_ <= 0.0 || !std::isfinite(max_pinion_travel_))
        {
            RCLCPP_ERROR(get_node()->get_logger(),
                         "max_pinion_travel must be finite and positive.");
            return controller_interface::CallbackReturn::ERROR;
        }
        if (!std::isfinite(params_.zeroing_motor_effort))
        {
            RCLCPP_ERROR(get_node()->get_logger(), "zeroing_motor_effort must be finite.");
            return controller_interface::CallbackReturn::ERROR;
        }
        if (params_.zero_timeout <= 0.0 || !std::isfinite(params_.zero_timeout))
        {
            RCLCPP_ERROR(get_node()->get_logger(), "zero_timeout must be finite and positive.");
            return controller_interface::CallbackReturn::ERROR;
        }
        if (params_.zero_position_tolerance < 0.0 ||
            !std::isfinite(params_.zero_position_tolerance))
        {
            RCLCPP_ERROR(
                get_node()->get_logger(),
                "zero_position_tolerance must be finite and non-negative.");
            return controller_interface::CallbackReturn::ERROR;
        }
        if (params_.zero_effort_threshold <= 0.0 || !std::isfinite(params_.zero_effort_threshold))
        {
            RCLCPP_ERROR(
                get_node()->get_logger(),
                "zero_effort_threshold must be finite and positive.");
            return controller_interface::CallbackReturn::ERROR;
        }
        if (params_.zero_stable_count <= 0)
        {
            RCLCPP_ERROR(get_node()->get_logger(), "zero_stable_count must be positive.");
            return controller_interface::CallbackReturn::ERROR;
        }
        if (params_.rise_to_holding_frames <= 0)
        {
            RCLCPP_ERROR(get_node()->get_logger(), "rise_to_holding_frames must be positive.");
            return controller_interface::CallbackReturn::ERROR;
        }
        if (!std::isfinite(rise_target_pinion_velocity_) ||
            !std::isfinite(down_target_pinion_velocity_))
        {
            RCLCPP_ERROR(get_node()->get_logger(), "Target pinion velocities must be finite.");
            return controller_interface::CallbackReturn::ERROR;
        }
        if (!std::isfinite(rise_timeout_) || !std::isfinite(down_timeout_))
        {
            RCLCPP_ERROR(get_node()->get_logger(), "rise_timeout and down_timeout must be finite.");
            return controller_interface::CallbackReturn::ERROR;
        }
        if (disable_detect_frames_ <= 0)
        {
            RCLCPP_ERROR(get_node()->get_logger(), "disable_detect_frames must be positive.");
            return controller_interface::CallbackReturn::ERROR;
        }
        if (block_velocity_tolerance_ < 0.0 ||
            !std::isfinite(block_velocity_tolerance_))
        {
            RCLCPP_ERROR(
                get_node()->get_logger(),
                "block_velocity_tolerance must be finite and non-negative.");
            return controller_interface::CallbackReturn::ERROR;
        }
        if (down_block_detect_frames_ <= 0)
        {
            RCLCPP_ERROR(get_node()->get_logger(), "down_block_detect_frames must be positive.");
            return controller_interface::CallbackReturn::ERROR;
        }
        if (!std::isfinite(params_.gravity_pinion_effort_ff) ||
            !std::isfinite(params_.support_pinion_effort_ff))
        {
            RCLCPP_ERROR(get_node()->get_logger(), "Feedforward efforts must be finite.");
            return controller_interface::CallbackReturn::ERROR;
        }
        if (!std::isfinite(params_.friction_co) || !std::isfinite(params_.static_friction))
        {
            RCLCPP_ERROR(get_node()->get_logger(), "Friction feedforward parameters must be finite.");
            return controller_interface::CallbackReturn::ERROR;
        }
        if (!std::isfinite(params_.speed_pid_kp) || !std::isfinite(params_.speed_pid_ki) ||
            !std::isfinite(params_.speed_pid_kd) || !std::isfinite(params_.speed_pid_dead_band) ||
            !std::isfinite(params_.speed_pid_integral_limit) ||
            !std::isfinite(params_.speed_pid_max_output))
        {
            RCLCPP_ERROR(get_node()->get_logger(), "PID parameters must be finite.");
            return controller_interface::CallbackReturn::ERROR;
        }
        if (params_.speed_pid_dead_band < 0.0 || params_.speed_pid_integral_limit < 0.0 ||
            params_.speed_pid_max_output < 0.0)
        {
            RCLCPP_ERROR(
                get_node()->get_logger(),
                "speed_pid_dead_band, speed_pid_integral_limit and speed_pid_max_output must be >= 0.");
            return controller_interface::CallbackReturn::ERROR;
        }
        if (max_abs_pinion_effort_ < 0.0 || !std::isfinite(max_abs_pinion_effort_))
        {
            RCLCPP_ERROR(get_node()->get_logger(),
                         "max_abs_pinion_effort must be finite and >= 0.");
            return controller_interface::CallbackReturn::ERROR;
        }
        if (max_abs_motor_effort_ < 0.0 || !std::isfinite(max_abs_motor_effort_))
        {
            RCLCPP_ERROR(get_node()->get_logger(), "max_abs_motor_effort must be finite and >= 0.");
            return controller_interface::CallbackReturn::ERROR;
        }

        motor_circle_counter_ = std::make_shared<CircleCounter>(params_.maximum_rotational_range);
        velocity_pid_.reset();
        velocity_pid_.set_kp(params_.speed_pid_kp);
        velocity_pid_.set_ki(params_.speed_pid_ki);
        velocity_pid_.set_kd(params_.speed_pid_kd);
        velocity_pid_.set_dead_band(params_.speed_pid_dead_band);
        velocity_pid_.set_integral_limit(params_.speed_pid_integral_limit);
        velocity_pid_.set_max_output(params_.speed_pid_max_output);
        velocity_pid_.set_derivative_on_measurement(params_.speed_pid_derivative_on_measurement);

        tuning_float_subs_.clear();
        if (!chainable_)
        {
            rise_sub_ = get_node()->create_subscription<std_msgs::msg::Bool>(
                params_.rise_topic, 1,
                std::bind(
                    &RMRackPinionsOnefixedController::rise_sub_callback_,
                    this,
                    std::placeholders::_1));
            down_sub_ = get_node()->create_subscription<std_msgs::msg::Bool>(
                params_.down_topic, 1,
                std::bind(
                    &RMRackPinionsOnefixedController::down_sub_callback_,
                    this,
                    std::placeholders::_1));

            const std::string tuning_prefix = std::string(get_node()->get_name()) + "/" +
                                              params_.pinion_name;
            auto create_float_subscription = [this](
                                                 const std::string &topic_name,
                                                 const std::function<void(double)> &setter)
            {
                auto sub = get_node()->create_subscription<std_msgs::msg::Float32>(
                    topic_name, 1,
                    [setter](const std_msgs::msg::Float32::SharedPtr msg)
                    {
                        if (!std::isfinite(msg->data))
                        {
                            return;
                        }
                        setter(static_cast<double>(msg->data));
                    });
                tuning_float_subs_.push_back(sub);
            };

            create_float_subscription(tuning_prefix + "/kp", [this](double value)
                                      { velocity_pid_.set_kp(value); });
            create_float_subscription(tuning_prefix + "/ki", [this](double value)
                                      { velocity_pid_.set_ki(value); });
            create_float_subscription(tuning_prefix + "/kd", [this](double value)
                                      { velocity_pid_.set_kd(value); });
            create_float_subscription(tuning_prefix + "/dead_band", [this](double value)
                                      {
                  if (value >= 0.0) {
                      velocity_pid_.set_dead_band(value);
                  } });
            create_float_subscription(tuning_prefix + "/integral_limit", [this](double value)
                                      {
                  if (value >= 0.0) {
                      velocity_pid_.set_integral_limit(value);
                  } });
            create_float_subscription(tuning_prefix + "/max_output", [this](double value)
                                      {
                  if (value >= 0.0) {
                      velocity_pid_.set_max_output(value);
                  } });
            create_float_subscription(tuning_prefix + "/derivative_on_measurement",
                                      [this](double value)
                                      {
                                          velocity_pid_.set_derivative_on_measurement(std::abs(value) > 1e-9);
                                      });
            create_float_subscription(tuning_prefix + "/gravity_ff", [this](double value)
                                      { gravity_pinion_effort_ff_.store(value, std::memory_order_relaxed); });
            create_float_subscription(tuning_prefix + "/support_ff", [this](double value)
                                      { support_pinion_effort_ff_.store(value, std::memory_order_relaxed); });
            create_float_subscription(tuning_prefix + "/friction_co", [this](double value)
                                      { friction_co_.store(value, std::memory_order_relaxed); });
            create_float_subscription(tuning_prefix + "/static_friction", [this](double value)
                                      { static_friction_.store(value, std::memory_order_relaxed); });
        }

        zero_sub_ = get_node()->create_subscription<std_msgs::msg::Bool>(
            params_.zero_topic, 1,
            std::bind(&RMRackPinionsOnefixedController::zero_sub_callback_, this,
                      std::placeholders::_1));
        force_zero_sub_ = get_node()->create_subscription<std_msgs::msg::Bool>(
            params_.force_zero_topic, 1,
            std::bind(
                &RMRackPinionsOnefixedController::force_zero_sub_callback_, this,
                std::placeholders::_1));

        zero_state_pub_ = std::make_shared<IntPublisher>(
            get_node()->create_publisher<std_msgs::msg::Int8>(params_.is_zero_topic, 1));
        state_pub_ = std::make_shared<IntPublisher>(
            get_node()->create_publisher<std_msgs::msg::Int8>(params_.state_topic, 1));

        if (params_.disable_travel_safety)
        {
            RCLCPP_INFO(get_node()->get_logger(), "Pinion travel safety checks are DISABLED");
        }
        else
        {
            RCLCPP_INFO(get_node()->get_logger(), "Pinion travel safety checks are ENABLED");
        }

        if (debug_mode_)
        {
            debug_motion_mode_pub_ = std::make_shared<IntPublisher>(
                get_node()->create_publisher<std_msgs::msg::Int8>("~/debug/motion_mode",
                                                                  1));
            debug_motor_state_effort_pub_ = std::make_shared<FloatPublisher>(
                get_node()->create_publisher<std_msgs::msg::Float32>(
                    "~/debug/motor_state_effort",
                    1));
            debug_pinion_command_effort_pub_ = std::make_shared<FloatPublisher>(
                get_node()->create_publisher<std_msgs::msg::Float32>(
                    "~/debug/pinion_command_effort",
                    1));
            debug_motor_command_effort_pub_ = std::make_shared<FloatPublisher>(
                get_node()->create_publisher<std_msgs::msg::Float32>(
                    "~/debug/motor_command_effort",
                    1));
            debug_motor_expand_position_pub_ = std::make_shared<FloatPublisher>(
                get_node()->create_publisher<std_msgs::msg::Float32>(
                    "~/debug/motor_expand_position",
                    1));
            debug_motor_linear_position_pub_ = std::make_shared<FloatPublisher>(
                get_node()->create_publisher<std_msgs::msg::Float32>(
                    "~/debug/motor_linear_position",
                    1));
            debug_pinion_position_pub_ = std::make_shared<FloatPublisher>(
                get_node()->create_publisher<std_msgs::msg::Float32>(
                    "~/debug/pinion_position", 1));
            debug_pinion_velocity_pub_ = std::make_shared<FloatPublisher>(
                get_node()->create_publisher<std_msgs::msg::Float32>(
                    "~/debug/pinion_velocity", 1));
            debug_pinion_effort_pub_ = std::make_shared<FloatPublisher>(
                get_node()->create_publisher<std_msgs::msg::Float32>(
                    "~/debug/pinion_effort", 1));
            debug_limit_blocked_pub_ = std::make_shared<BoolPublisher>(
                get_node()->create_publisher<std_msgs::msg::Bool>("~/debug/limit_blocked",
                                                                  1));
            debug_target_pinion_velocity_pub_ = std::make_shared<FloatPublisher>(
                get_node()->create_publisher<std_msgs::msg::Float32>(
                    "~/debug/target_pinion_velocity",
                    1));
            debug_friction_ff_pub_ = std::make_shared<FloatPublisher>(
                get_node()->create_publisher<std_msgs::msg::Float32>("~/debug/friction_ff",
                                                                     1));
            debug_friction_viscous_term_pub_ = std::make_shared<FloatPublisher>(
                get_node()->create_publisher<std_msgs::msg::Float32>(
                    "~/debug/friction_viscous_term", 1));
            debug_friction_static_term_pub_ = std::make_shared<FloatPublisher>(
                get_node()->create_publisher<std_msgs::msg::Float32>(
                    "~/debug/friction_static_term", 1));
            debug_gravity_ff_pub_ = std::make_shared<FloatPublisher>(
                get_node()->create_publisher<std_msgs::msg::Float32>("~/debug/gravity_ff",
                                                                     1));
            debug_support_ff_pub_ = std::make_shared<FloatPublisher>(
                get_node()->create_publisher<std_msgs::msg::Float32>("~/debug/support_ff",
                                                                     1));
            debug_down_stage_pub_ = std::make_shared<IntPublisher>(
                get_node()->create_publisher<std_msgs::msg::Int8>("~/debug/down_stage", 1));
            debug_down_block_counter_pub_ = std::make_shared<Int32Publisher>(
                get_node()->create_publisher<std_msgs::msg::Int32>(
                    "~/debug/down_block_counter", 1));
            debug_pid_error_pub_ = std::make_shared<FloatPublisher>(
                get_node()->create_publisher<std_msgs::msg::Float32>("~/debug/pid/error",
                                                                     1));
            debug_pid_p_term_pub_ = std::make_shared<FloatPublisher>(
                get_node()->create_publisher<std_msgs::msg::Float32>("~/debug/pid/p_term",
                                                                     1));
            debug_pid_i_term_pub_ = std::make_shared<FloatPublisher>(
                get_node()->create_publisher<std_msgs::msg::Float32>("~/debug/pid/i_term",
                                                                     1));
            debug_pid_d_term_pub_ = std::make_shared<FloatPublisher>(
                get_node()->create_publisher<std_msgs::msg::Float32>("~/debug/pid/d_term",
                                                                     1));
            debug_pid_output_pub_ = std::make_shared<FloatPublisher>(
                get_node()->create_publisher<std_msgs::msg::Float32>("~/debug/pid/output",
                                                                     1));
            debug_pid_integral_state_pub_ = std::make_shared<FloatPublisher>(
                get_node()->create_publisher<std_msgs::msg::Float32>(
                    "~/debug/pid/integral_state", 1));
        }

        set_chained_mode(chainable_);
        reset_control_mode_();
        reset_pid_and_stage_state_();
        reset_runtime_flags_();
        reset_motion_timeout_state_();

        if (params_.auto_zero_on_start)
        {
            start_zeroing_(get_node()->get_clock()->now());
        }
        else
        {
            zero_state_.store(RackZeroState::UNZEROED, std::memory_order_relaxed);
        }

        RCLCPP_INFO(get_node()->get_logger(), "Configured RMRackPinionsOnefixedController");
        return controller_interface::CallbackReturn::SUCCESS;
    }

    controller_interface::CallbackReturn
    RMRackPinionsOnefixedController::on_activate(const rclcpp_lifecycle::State &previous_state)
    {
        RCLCPP_INFO(
            get_node()->get_logger(),
            "Activating RMRackPinionsOnefixedController from %s",
            previous_state.label().c_str());
        enter_post_zero_hold_();
        zero_requested_.store(false, std::memory_order_relaxed);
        force_zero_requested_.store(false, std::memory_order_relaxed);
        rise_command_latched_.store(false, std::memory_order_relaxed);
        down_command_latched_.store(false, std::memory_order_relaxed);
        reset_control_mode_();
        reset_pid_and_stage_state_();
        reset_motion_timeout_state_();
        return controller_interface::CallbackReturn::SUCCESS;
    }

    controller_interface::CallbackReturn
    RMRackPinionsOnefixedController::on_deactivate(const rclcpp_lifecycle::State &previous_state)
    {
        RCLCPP_INFO(
            get_node()->get_logger(),
            "Deactivating RMRackPinionsOnefixedController from %s",
            previous_state.label().c_str());
        motor_command_effort_ = 0.0;
        write_motor_command_();
        reset_runtime_flags_();
        zero_requested_.store(false, std::memory_order_relaxed);
        force_zero_requested_.store(false, std::memory_order_relaxed);
        rise_command_latched_.store(false, std::memory_order_relaxed);
        down_command_latched_.store(false, std::memory_order_relaxed);
        reset_control_mode_();
        reset_pid_and_stage_state_();
        reset_motion_timeout_state_();
        return controller_interface::CallbackReturn::SUCCESS;
    }

    controller_interface::return_type
    RMRackPinionsOnefixedController::update_reference_from_subscribers(
        const rclcpp::Time &time, const rclcpp::Duration &period)
    {
        (void)time;
        (void)period;
        return controller_interface::return_type::OK;
    }

    bool RMRackPinionsOnefixedController::on_set_chained_mode(bool chained_mode)
    {
        chainable_ = chained_mode;
        reset_control_mode_();
        return true;
    }

} // namespace RM_hardware_interface
