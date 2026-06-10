#include <rclcpp/rclcpp.hpp>
#include <rclcpp_lifecycle/lifecycle_node.hpp>

#include <std_msgs/msg/float32.hpp>

#include <atomic>

#ifndef DYNAMIC_PID_CONTROLLER__DYNAMIC_PID_CONTROLLER_HPP_
#define DYNAMIC_PID_CONTROLLER__DYNAMIC_PID_CONTROLLER_HPP_


namespace RM_hardware_interface{

class DynamicPIDController{

public:
/**
 * @brief Construct a new Dynamic P I D Controller object
 * 
 * @param node 
 * @param prefix 
 * @param joint_name 
 * @param init_kp 
 * @param init_kd 
 * @param init_dead_band 
 * @param init_ki 
 * @param init_integral_limit 
 * @param init_max_output 
 * @param init_front_feed 仅用于普通PID计算，MIT PID计算时使用传入的前馈力矩参数
 * @param error_limit_A 变速积分限幅A 当积分误差大于该值时，积分清零，如果 error_limit_B >= error_limit_A 则表示不启用该功能
 * @param error_limit_B 变速积分限幅B 当积分误差小于该值时，积分按正常速度累加，如果 error_limit_B >= error_limit_A 则表示不启用该功能
 */
    DynamicPIDController(
        std::shared_ptr<rclcpp_lifecycle::LifecycleNode> node,
        const std::string &  prefix,
        const std::string & joint_name,
        double init_kp,
        double init_kd,
        double init_dead_band,
        double init_ki,
        double init_integral_limit,
        double init_max_output,
        double init_front_feed = 0.0,
        double error_limit_A = 0,
        double error_limit_B = 1e9,
        bool enable_subscribers = true,
        bool init_derivative_on_measurement = false
        ): node_(node), prefix(prefix), joint_name(joint_name){
        kp.store(init_kp);
        kd.store(init_kd);
        dead_band.store(init_dead_band);
        ki.store(init_ki);
        integral_limit.store(init_integral_limit);
        max_output.store(init_max_output);
        front_feed.store(init_front_feed);
        this->error_limit_A.store(error_limit_A);
        this->error_limit_B.store(error_limit_B);
        derivative_on_measurement.store(init_derivative_on_measurement);
        if (enable_subscribers){
            enable_all_subscribers();
        }
    }

/**
 * @brief Construct a new Dynamic P I D Controller object with no ros2 node
 * 
 * @param prefix 
 * @param joint_name 
 * @param init_kp 
 * @param init_kd 
 * @param init_dead_band 
 * @param init_ki 
 * @param init_integral_limit 
 * @param init_max_output 
 * @param init_front_feed 仅用于普通PID计算，MIT PID计算时使用传入的前馈力矩参数
 * @param error_limit_A 变速积分限幅A 当积分误差大于该值时，积分清零，如果 error_limit_B >= error_limit_A 则表示不启用该功能
 * @param error_limit_B 变速积分限幅B 当积分误差小于该值时，积分按正常速度累加，如果 error_limit_B >= error_limit_A 则表示不启用该功能
 */
    DynamicPIDController(
        const std::string &  prefix,
        const std::string & joint_name,
        double init_kp,
        double init_kd,
        double init_dead_band,
        double init_ki,
        double init_integral_limit,
        double init_max_output,
        double init_front_feed = 0.0,
        double error_limit_A = 0,
        double error_limit_B = 1e9,
        bool init_derivative_on_measurement = false
        ): node_(nullptr), prefix(prefix), joint_name(joint_name){
        kp.store(init_kp);
        kd.store(init_kd);
        dead_band.store(init_dead_band);
        ki.store(init_ki);
        integral_limit.store(init_integral_limit);
        max_output.store(init_max_output);
        front_feed.store(init_front_feed);
        this->error_limit_A.store(error_limit_A);
        this->error_limit_B.store(error_limit_B);
        derivative_on_measurement.store(init_derivative_on_measurement);
    }

    /**
     * @brief 普通的pid，只有一个目标值，一个状态值那种，启用了变速积分，启用了死区，积分饱和退回
     * 
     * @param target 
     * @param current 
     * @param front_feed 前馈量
     * @return double 
     */
    double compute(
        double target, 
        double current,
        double front_feed
    ){

        double error = target - current;

        // Dead band
        if (std::abs(error) < dead_band.load()) {
            error = 0.0;
        }

        // Proportional term
        double p_term = kp.load() * error;

        // Integral term (梯形积分，离散化形式)
        integral_error_ += (error + previous_error_)/2.0 * integral_co_(error);
        integral_error_ = _integral_limit(integral_error_);

        double i_term = ki.load() * integral_error_;

        // Derivative term (离散差分)
        double d_term;
        if (derivative_on_measurement.load()) {
            // 微分先行：对测量值微分，避免设定值突变时的微分冲击
            d_term = -kd.load() * (current - previous_measurement_);
        } else {
            // 传统微分：对误差微分
            d_term = kd.load() * (error - previous_error_);
        }
        
        // 计算输出（前馈保持原符号）
        double output = p_term + i_term + d_term + front_feed;
        
        // Anti-windup: 如果输出饱和，则回退积分防止积分饱和
        double limited_output = _output_limit(output);
        if (std::abs(limited_output - output) > 1e-6) {
            double excess = output - limited_output;
            double ki_val = ki.load();
            if (std::abs(ki_val) > 1e-6) {
                integral_error_ -= excess / ki_val;
            }
        }
        
        previous_error_ = error;
        previous_measurement_ = current;

        return limited_output;
    }

    /**
     * @brief 普通的pid，只有一个目标值，一个状态值那种，启用了变速积分，启用了死区，使用内部前馈量，积分饱和退回
     * 
     * @param target 
     * @param current 
     * @return double 
     */
    double compute(double target, double current){
        return compute(target, current, front_feed.load());
    }

    /**
     * @brief MIT PID计算
     * @brief kp*err_pos + kd*err_vel + ki*integral_pos_err + c_ff
     * 
     * @param target_position 目标位置
     * @param target_velocity 目标速度
     * @param position 当前位置信息
     * @param velocity 当前速度信息
     * @param c_ff 前馈力矩
     * @param correct_velocity 是否校正方向速度
     * @return double 
     */
    double compute(double target_position, 
        double target_velocity, 
        double position, 
        double velocity, 
        double c_ff, 
        bool correct_velocity = false
    ){
        double position_error = target_position - position;
        double velocity_error = (target_velocity - velocity);
        double integral_addition = (position_error + previous_error_)/2.0;

        // 如果运动targetvelocity和当前位置期望方向相反，则反向targetvelocity
        if (correct_velocity) {
            if((target_position-position)*target_velocity < 0){
                target_velocity = -target_velocity;
            }
        }
        
        // Dead band
        if (std::abs(position_error) < dead_band.load()) {
            position_error = 0.0;
            velocity_error = 0.0;
            integral_addition = 0.0;
        }

        integral_error_ += integral_addition * integral_co_(position_error);
        integral_error_ = _integral_limit(integral_error_);

        double p_term = kp.load() * position_error;
        double i_term = ki.load() * integral_error_;
        double d_term = kd.load() * velocity_error;

        previous_error_ = position_error;

        return _output_limit(p_term + i_term + d_term + c_ff);
    }

    double get_kp(){ return kp.load(); }
    double get_kd(){ return kd.load(); }
    double get_dead_band(){ return dead_band.load(); }
    double get_ki(){ return ki.load(); }
    double get_integral_limit(){ return integral_limit.load(); }
    double get_max_output(){ return max_output.load(); }
    double get_front_feed(){ return front_feed.load(); }
    bool get_derivative_on_measurement(){ return derivative_on_measurement.load(); }
    void set_kp(double value){ kp.store(value); }
    void set_kd(double value){ kd.store(value); }
    void set_dead_band(double value){ dead_band.store(value); }
    void set_ki(double value){ ki.store(value); }
    void set_integral_limit(double value){ integral_limit.store(value); }
    void set_max_output(double value){ max_output.store(value); }
    void set_front_feed(double value){ front_feed.store(value); }
    void set_derivative_on_measurement(bool value){ derivative_on_measurement.store(value); }

    double output_limit(double val){
        return _output_limit(val);
    }

    double clear_integral(){
        integral_error_ = 0.0;
        return integral_error_;
    }

    bool enable_kp_subscriber(){
        if(node_ == nullptr){
            RCLCPP_WARN(rclcpp::get_logger("DynamicPIDController"), "Cannot create kp subscriber because node_ is nullptr");
            return false;
        }
        kp_subscriber = node_->create_subscription<std_msgs::msg::Float32>(
            prefix + "/" + joint_name + "/kp",
            1,
            [this](const std_msgs::msg::Float32::SharedPtr msg){
                this->kp.store(msg->data);
            });
        return true;
    }

    void disable_kp_subscriber(){
        kp_subscriber.reset();
    }

    bool enable_kd_subscriber(){
        if(node_ == nullptr){
            RCLCPP_WARN(rclcpp::get_logger("DynamicPIDController"), "Cannot create kd subscriber because node_ is nullptr");
            return false;
        }
        kd_subscriber = node_->create_subscription<std_msgs::msg::Float32>(
            prefix + "/" + joint_name + "/kd",
            1,
            [this](const std_msgs::msg::Float32::SharedPtr msg){
                this->kd.store(msg->data);
            });
        return true;
    }

    void disable_kd_subscriber(){
        kd_subscriber.reset();
    }

    bool enable_dead_band_subscriber(){
        if(node_ == nullptr){
            RCLCPP_WARN(rclcpp::get_logger("DynamicPIDController"), "Cannot create dead_band subscriber because node_ is nullptr");
            return false;
        }
        dead_band_subscriber = node_->create_subscription<std_msgs::msg::Float32>(
            prefix + "/" + joint_name + "/dead_band",
            1,
            [this](const std_msgs::msg::Float32::SharedPtr msg){
                this->dead_band.store(msg->data);
            });
        return true;
    }

    void disable_dead_band_subscriber(){
        dead_band_subscriber.reset();
    }

    bool enable_ki_subscriber(){
        if(node_ == nullptr){
            RCLCPP_WARN(rclcpp::get_logger("DynamicPIDController"), "Cannot create ki subscriber because node_ is nullptr");
            return false;
        }
        ki_subscriber = node_->create_subscription<std_msgs::msg::Float32>(
            prefix + "/" + joint_name + "/ki",
            1,
            [this](const std_msgs::msg::Float32::SharedPtr msg){
                this->ki.store(msg->data);
            });
        return true;
    }

    void disable_ki_subscriber(){
        ki_subscriber.reset();
    }

    bool enable_integral_limit_subscriber(){
        if(node_ == nullptr){
            RCLCPP_WARN(rclcpp::get_logger("DynamicPIDController"), "Cannot create integral_limit subscriber because node_ is nullptr");
            return false;
        }
        integral_limit_subscriber = node_->create_subscription<std_msgs::msg::Float32>(
            prefix + "/" + joint_name + "/integral_limit",
            1,
            [this](const std_msgs::msg::Float32::SharedPtr msg){
                this->integral_limit.store(msg->data);
            });
        return true;
    }

    void disable_integral_limit_subscriber(){
        integral_limit_subscriber.reset();
    }

    bool enable_max_output_subscriber(){
        if(node_ == nullptr){
            RCLCPP_WARN(rclcpp::get_logger("DynamicPIDController"), "Cannot create max_output subscriber because node_ is nullptr");
            return false;
        }
        max_output_subscriber = node_->create_subscription<std_msgs::msg::Float32>(
            prefix + "/" + joint_name + "/max_output",
            1,
            [this](const std_msgs::msg::Float32::SharedPtr msg){
                this->max_output.store(msg->data);
            });
        return true;
    }

    void disable_max_output_subscriber(){
        max_output_subscriber.reset();
    }

    bool enable_front_feed_subscriber(){
        if(node_ == nullptr){
            RCLCPP_WARN(rclcpp::get_logger("DynamicPIDController"), "Cannot create front_feed subscriber because node_ is nullptr");
            return false;
        }
        front_feed_subscriber = node_->create_subscription<std_msgs::msg::Float32>(
            prefix + "/" + joint_name + "/front_feed",
            1,
            [this](const std_msgs::msg::Float32::SharedPtr msg){
                this->front_feed.store(msg->data);
            });
        return true;
    }

    void disable_front_feed_subscriber(){
        front_feed_subscriber.reset();
    }

    bool enable_error_limit_A_subscriber(){
        if(node_ == nullptr){
            RCLCPP_WARN(rclcpp::get_logger("DynamicPIDController"), "Cannot create error_limit_A subscriber because node_ is nullptr");
            return false;
        }
        error_limit_A_subscriber = node_->create_subscription<std_msgs::msg::Float32>(
            prefix + "/" + joint_name + "/error_limit_A",
            1,
            [this](const std_msgs::msg::Float32::SharedPtr msg){
                this->error_limit_A.store(msg->data);
            });
        return true;
    }

    void disable_error_limit_A_subscriber(){
        error_limit_A_subscriber.reset();
    }

    bool enable_error_limit_B_subscriber(){
        if(node_ == nullptr){
            RCLCPP_WARN(rclcpp::get_logger("DynamicPIDController"), "Cannot create error_limit_B subscriber because node_ is nullptr");
            return false;
        }
        error_limit_B_subscriber = node_->create_subscription<std_msgs::msg::Float32>(
            prefix + "/" + joint_name + "/error_limit_B",
            1,
            [this](const std_msgs::msg::Float32::SharedPtr msg){
                this->error_limit_B.store(msg->data);
            });
        return true;
    }

    void disable_error_limit_B_subscriber(){
        error_limit_B_subscriber.reset();
    }

    bool enable_derivative_on_measurement_subscriber(){
        if(node_ == nullptr){
            RCLCPP_WARN(rclcpp::get_logger("DynamicPIDController"), "Cannot create derivative_on_measurement subscriber because node_ is nullptr");
            return false;
        }
        derivative_on_measurement_subscriber = node_->create_subscription<std_msgs::msg::Float32>(
            prefix + "/" + joint_name + "/derivative_on_measurement",
            1,
            [this](const std_msgs::msg::Float32::SharedPtr msg){
                this->derivative_on_measurement.store(msg->data != 0.0);
            });
        return true;
    }

    void disable_derivative_on_measurement_subscriber(){
        derivative_on_measurement_subscriber.reset();
    }

    /**
     * @brief Enable all subscribers
     * 
     */
    void enable_all_subscribers(){
        enable_kp_subscriber();
        enable_kd_subscriber();
        enable_dead_band_subscriber();
        enable_ki_subscriber();
        enable_integral_limit_subscriber();
        enable_max_output_subscriber();
        enable_front_feed_subscriber();
        enable_error_limit_A_subscriber();
        enable_error_limit_B_subscriber();
        enable_derivative_on_measurement_subscriber();
    }

    /**
     * @brief Disable all subscribers
     * 
     */
    void disable_all_subscribers(){
        disable_kp_subscriber();
        disable_kd_subscriber();
        disable_dead_band_subscriber();
        disable_ki_subscriber();
        disable_integral_limit_subscriber();
        disable_max_output_subscriber();
        disable_front_feed_subscriber();
        disable_error_limit_A_subscriber();
        disable_error_limit_B_subscriber();
        disable_derivative_on_measurement_subscriber();
    }



private:
    std::atomic<double> kp{0.0};
    std::atomic<double> kd{0.0};
    std::atomic<double> dead_band{0.0};
    std::atomic<double> ki{0.0};
    std::atomic<double> integral_limit{0.0};
    std::atomic<double> max_output{0.0};
    std::atomic<double> front_feed{0.0};
    std::atomic<double> error_limit_A{0.0};
    std::atomic<double> error_limit_B{0.0};
    std::atomic<bool> derivative_on_measurement{false};

    double integral_error_{0.0};

    // 前一次位置误差
    double previous_error_{0.0};
    // 前一次位置测量值
    double previous_measurement_{0.0};

    std::string joint_name;
    std::string prefix;
    std::shared_ptr<rclcpp::Subscription<std_msgs::msg::Float32>> kp_subscriber=nullptr;
    std::shared_ptr<rclcpp::Subscription<std_msgs::msg::Float32>> kd_subscriber=nullptr;
    std::shared_ptr<rclcpp::Subscription<std_msgs::msg::Float32>> dead_band_subscriber=nullptr;
    std::shared_ptr<rclcpp::Subscription<std_msgs::msg::Float32>> ki_subscriber=nullptr;
    std::shared_ptr<rclcpp::Subscription<std_msgs::msg::Float32>> integral_limit_subscriber=nullptr;
    std::shared_ptr<rclcpp::Subscription<std_msgs::msg::Float32>> max_output_subscriber=nullptr;
    std::shared_ptr<rclcpp::Subscription<std_msgs::msg::Float32>> front_feed_subscriber=nullptr;
    std::shared_ptr<rclcpp::Subscription<std_msgs::msg::Float32>> error_limit_A_subscriber=nullptr;
    std::shared_ptr<rclcpp::Subscription<std_msgs::msg::Float32>> error_limit_B_subscriber=nullptr;
    std::shared_ptr<rclcpp::Subscription<std_msgs::msg::Float32>> derivative_on_measurement_subscriber=nullptr;
    std::shared_ptr<rclcpp_lifecycle::LifecycleNode> node_;

    /**
     * @brief 积分限幅
     * 
     * @param val 
     * @return double 
     */
    double _integral_limit(double val){
        double limit = integral_limit.load();
        if (val > limit) return limit;
        if (val < -limit) return -limit;
        return val;
    }

    /**
     * @brief 输出限幅
     * 
     * @param val 
     * @return double 
     */
    double _output_limit(double val){
        double limit = max_output.load();
        if (val > limit) return limit;
        if (val < -limit) return -limit;
        return val;
    }

    /**
     * @brief 计算变速积分参数
     * 
     * @param error 
     * @return double 
     */
    double integral_co_(const double& error) const {
        if(error_limit_B.load() >= error_limit_A.load() - 1e-6){
            return 1.0; // 不启用变速积分限幅功能
        }
        double abs_error = std::abs(error);
        if(abs_error >= error_limit_A.load()){
            return 0.0; // 积分清零
        } else if(abs_error <= error_limit_B.load()){
            return 1.0; // 正常积分
        } else {
            // 线性变速积分
            return (error_limit_A.load() - abs_error) / (error_limit_A.load() - error_limit_B.load());
        }
    }


        

}; // DynamicPIDController



} // namespace RM_hardware_interface

#endif  // DYNAMIC_PID_CONTROLLER__DYNAMIC_PID_CONTROLLER_HPP_