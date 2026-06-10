#ifndef RM_MIT_CONTROLLER__RM_MIT_CONTROLLER_HPP_
#define RM_MIT_CONTROLLER__RM_MIT_CONTROLLER_HPP_

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <memory>
#include <queue>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

#include "controller_interface/chainable_controller_interface.hpp"
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "geometry_msgs/msg/twist_stamped.hpp"
#include "std_msgs/msg/float32.hpp"
#include "std_msgs/msg/string.hpp"
#include "std_msgs/msg/bool.hpp"
#include "rclcpp_lifecycle/node_interfaces/lifecycle_node_interface.hpp"
#include "rclcpp_lifecycle/state.hpp"
#include "realtime_tools/realtime_buffer.hpp"
#include "realtime_tools/realtime_publisher.hpp"
#include "std_srvs/srv/set_bool.hpp"
#include "tf2_msgs/msg/tf_message.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"

#include "rm_mit_controller/rm_mit_controller_parameters.hpp"

#include "pinocchio/algorithm/frames.hpp"
#include "pinocchio/algorithm/geometry.hpp"
#include "pinocchio/algorithm/jacobian.hpp"
#include "pinocchio/algorithm/joint-configuration.hpp"
#include "pinocchio/algorithm/crba.hpp"
#include "pinocchio/algorithm/rnea.hpp"
#include "pinocchio/collision/broadphase.hpp"
#include "pinocchio/parsers/urdf.hpp"
#include "pinocchio/parsers/srdf.hpp"

#include "rm_controller_interface/msg/position_speed_command.hpp"
#include "rm_controller_interface/msg/joint_cartesian_force_command.hpp"
#include "rm_controller_interface/msg/joints_target_command.hpp"
#include "rm_controller_interface/srv/dynamic_load_config.hpp"
#include "rm_controller_interface/srv/mit_controller_model_change.hpp"

#include "rm_watch_dog/rm_watch_dog.hpp"

#include "rm_mit_controller/utile.hpp"

namespace RM_hardware_interface{

// MIT控制器模式宏定义列表
#define MIT_CONTROLLER_MODE_LIST \
    X(FORCE_POTENTIAL_MIXING, 0, "FORCE_POTENTIAL_MIXING") \
    X(GRAVITY, 1, "GRAVITY") \
    X(SAFE_RESTORE, 2, "SAFE_RESTORE") \
    X(IMPEDANCE, 3, "IMPEDANCE") \
    X(UNDEFINED, 4, "UNDEFINED")

// 使用 X-Macro 生成枚举
#define X(name, value, str) name = value,
enum class MITControllerMode{
    MIT_CONTROLLER_MODE_LIST
};
#undef X

// 使用 X-Macro 生成字符串到枚举的转换函数
inline MITControllerMode string_to_mit_controller_mode(const std::string & mode_string){
    #define X(name, value, str) if(mode_string == str) return MITControllerMode::name;
    MIT_CONTROLLER_MODE_LIST
    #undef X
    return MITControllerMode::UNDEFINED;
}

// 使用 X-Macro 生成枚举到字符串的转换函数
inline std::string mit_controller_mode_to_string(const MITControllerMode & mode){
    #define X(name, value, str) if(mode == MITControllerMode::name) return str;
    MIT_CONTROLLER_MODE_LIST
    #undef X
    return "UNDEFINED";
}

struct ControlledJointRuntime{
    std::string name;
    size_t model_index{0};
    pinocchio::JointIndex joint_id{0};
    size_t velocity_index{0};
    pinocchio::FrameIndex anchor_body_frame_id{0};
    std::string anchor_body_frame_name;
    size_t command_interface_start_index{0};
    bool mit_motor_support{false};
    bool enable_velocity_compensation{false};
    double safe_restore_trigger_threshold{0.0};
    double safe_restore_restore_threshold{0.0};
    double motor_enable_threshold{0.0};

    std::unique_ptr<JointControlParam> control_param{nullptr};
    ChangeAbleParam::UniquePtr effort_ff_max_param{nullptr};
    ChangeAbleParam::UniquePtr coulomb_friction_param{nullptr};
    ChangeAbleParam::UniquePtr viscous_friction_param{nullptr};
    ChangeAbleParam::UniquePtr coulomb_friction_tanh_smooth_alpha_param{nullptr};
    ChangeAbleParam::UniquePtr safe_restore_kp_param{nullptr};
    ChangeAbleParam::UniquePtr safe_restore_kd_param{nullptr};
    std::unique_ptr<DisturbanceObserver> disturbance_observer{nullptr};
};

struct GravityTfRuntimeState{
    bool has_valid_transform{false};
    std::array<double, 3> gravity_linear{0.0, 0.0, 0.0};
};

struct CartesianForceRuntimeState{
    bool valid{false};
    pinocchio::JointIndex target_joint_id{0};
    pinocchio::FrameIndex anchor_frame_id{0};
    std::array<double, 6> wrench_anchor_local{0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
    int64_t received_time_ns{0};
    int64_t valid_for_ns{0};
};

class RMMitController : public controller_interface::ChainableControllerInterface{

public:
    RMMitController() = default;

    controller_interface::CallbackReturn on_init() override;

    controller_interface::InterfaceConfiguration command_interface_configuration() const override;

    controller_interface::InterfaceConfiguration state_interface_configuration() const override;

    controller_interface::CallbackReturn on_cleanup(const rclcpp_lifecycle::State & previous_state) override;

    controller_interface::CallbackReturn on_configure(const rclcpp_lifecycle::State & previous_state) override;

    controller_interface::CallbackReturn on_activate(const rclcpp_lifecycle::State & previous_state) override;

    controller_interface::CallbackReturn on_deactivate(const rclcpp_lifecycle::State & previous_state) override;

    controller_interface::return_type update_and_write_commands(const rclcpp::Time & time, const rclcpp::Duration & period) override;

    std::vector<hardware_interface::CommandInterface> on_export_reference_interfaces() override;

    std::vector<hardware_interface::StateInterface> on_export_state_interfaces() override;

    controller_interface::return_type update_reference_from_subscribers(const rclcpp::Time & time, const rclcpp::Duration & period) override;

    bool on_set_chained_mode(bool chained_mode) override;

private:
    controller_interface::CallbackReturn wait_for_robot_model();
    controller_interface::CallbackReturn build_target_model();
    controller_interface::CallbackReturn validate_gravity_tf_config();
    controller_interface::CallbackReturn init_joint_sets();
    controller_interface::CallbackReturn validate_and_prepare_control_params();
    controller_interface::CallbackReturn create_param_handles_and_pid();
    controller_interface::CallbackReturn configure_mit_and_interface_index();
    controller_interface::CallbackReturn setup_comm_channels();
    controller_interface::CallbackReturn initialize_runtime_state();
    void refresh_gravity_tf_cache();
    void apply_gravity_tf_locked();
    std::array<double, 3> compute_gravity_vector_in_robot_frame(const geometry_msgs::msg::TransformStamped & tf) const;
    void clear_cartesian_force_request();
    void chained_command_callback(
        const rm_controller_interface::msg::JointsTargetCommand::SharedPtr msg);
    void cartesian_force_command_callback(
        const rm_controller_interface::msg::JointCartesianForceCommand::SharedPtr msg);
    void clean_model_callback(const std_msgs::msg::Bool::SharedPtr msg);
    void safe_restore_mode_change_service_callback(
        const std::shared_ptr<std_srvs::srv::SetBool::Request> request,
        std::shared_ptr<std_srvs::srv::SetBool::Response> response);
    void refresh_publisher_subscription_caches_callback();
    void refresh_gravity_tf_cache_callback();

    // 配置安全恢复模型
    bool config_safe_restore_model();

    // dob 观测器配置
    bool config_disturbance_observers();

    double control_period_sec_;

    std::mutex model_mtx_;
    // 整车模型
    std::unique_ptr<pinocchio::Model> model_=nullptr;
    // 整车data
    std::unique_ptr<pinocchio::Data> data_=nullptr;

    // sub 机械臂 模型
    std::unique_ptr<pinocchio::Model> target_model_=nullptr;
    // sub 机械臂 data
    std::unique_ptr<pinocchio::Data> target_data_=nullptr;
    // lock for target_model_
    std::timed_mutex target_model_mtx_;

    // original model
    std::unique_ptr<pinocchio::Model> original_model_=nullptr;

    std::shared_ptr<rm_mit_controller::ParamListener> param_listener_=nullptr;

    rm_mit_controller::Params params_;
    std::string param_topic_prefix_;

    // tf2 buffer
    std::shared_ptr<tf2_ros::Buffer> tf2_buffer_=nullptr;
    // tf2 listener
    std::shared_ptr<tf2_ros::TransformListener> tf2_listener_=nullptr;
    rclcpp::TimerBase::SharedPtr gravity_tf_refresh_timer_=nullptr;
    realtime_tools::RealtimeBuffer<GravityTfRuntimeState> gravity_tf_state_buffer_;
    pinocchio::Motion default_target_gravity_;
    bool gravity_tf_last_valid_{false};

    // 受控关节运行时信息，按控制输出顺序排列
    std::vector<ControlledJointRuntime> controlled_joint_runtimes_;

    // 控制模式
    std::atomic<MITControllerMode> current_control_mode_{MITControllerMode::GRAVITY};
    // 当前控制帧是否处于安全恢复模式
    std::atomic<bool> safe_restore_mode_{false};
    // 是否允许进入安全恢复模式，可由参数和服务切换
    std::atomic<bool> safe_restore_enabled_{false};
    // 受控关节聚合后的电机使能状态
    std::atomic<bool> motor_enabled_{false};
    // 上一控制帧是否检测到电机失能
    bool previous_motor_disabled_{true};
    // sub 模式切换服务
    rclcpp::Service<std_srvs::srv::SetBool>::SharedPtr safe_restore_mode_change_service_=nullptr;
    const static std::string SAFE_RESTORE_MODE_CHANGE_SERVICE_NAME;

    // 检查是否进入安全恢复模式
    MITControllerMode _get_current_control_mode();

    // services
    rclcpp::Service<rm_controller_interface::srv::MITControllerModelChange>::SharedPtr control_model_change_service_=nullptr;
    void control_model_change_service_callback(
        const std::shared_ptr<rm_controller_interface::srv::MITControllerModelChange::Request> request,
        std::shared_ptr<rm_controller_interface::srv::MITControllerModelChange::Response> response);

    // subscribers for model xml
    std::string robot_description_topic_;
    std::shared_ptr<rclcpp::Subscription<std_msgs::msg::String>> robot_description_subscriber_=nullptr;
    void robot_description_callback(const std_msgs::msg::String::SharedPtr msg);

    // control model pub
    static const std::string CONTROL_MODEL_PUBLISHER_TOPIC;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr control_model_raw_publisher_=nullptr;
    realtime_tools::RealtimePublisher<std_msgs::msg::String>::SharedPtr control_model_publisher_=nullptr;
    rclcpp::TimerBase::SharedPtr publisher_subscription_refresh_timer_=nullptr;
    // control model msg
    std_msgs::msg::String control_model_msg_;
    MITControllerMode control_model_msg_mode_{MITControllerMode::UNDEFINED};
    std::atomic<bool> has_active_control_model_subscriber_cache_{false};

    // chainable controller interface
    bool chained_mode_=false;
    std::shared_ptr<rclcpp::Subscription<rm_controller_interface::msg::JointsTargetCommand>> chained_command_subscriber_=nullptr;
    std::shared_ptr<rclcpp::Subscription<rm_controller_interface::msg::JointCartesianForceCommand>> cartesian_force_subscriber_=nullptr;
    // command buffer
    realtime_tools::RealtimeBuffer<std::shared_ptr<rm_controller_interface::msg::JointsTargetCommand>> chained_command_buffer_;
    realtime_tools::RealtimeBuffer<CartesianForceRuntimeState> cartesian_force_state_buffer_;

    // 关节名 -> 在模型中的位置
    std::unordered_map<std::string, size_t> controlled_joint_name_to_model_index_map_;
    std::vector<size_t> joint_id_to_controlled_index_;

    // all joint names in target_model_，顺序就是模型中的顺序
    std::vector<std::string> all_joint_names_;

    // watch dog
    std::shared_ptr<Watchdog> watch_dog_=nullptr;
    std::string cartesian_force_topic_;

    // 调试 publisher 仍按 all_joint_names_ 全量关节顺序存储
    std::vector<JointStateRefDebugPublisher> joint_debug_publishers_;

    // dynamic load load
    std::shared_ptr<rclcpp::Service<rm_controller_interface::srv::DynamicLoadConfig>> dynamic_load_config_service_=nullptr;
    void dynamic_load_config_callback(const rm_controller_interface::srv::DynamicLoadConfig::Request::SharedPtr request,
                                     rm_controller_interface::srv::DynamicLoadConfig::Response::SharedPtr response);

    // 取消模型的所有额外负载
    std::shared_ptr<rclcpp::Subscription<std_msgs::msg::Bool>> clean_model_subscriber_=nullptr;
    std::atomic<bool> clean_model_{false};
    std::vector<bool> joint_id_is_controlled_;
    std::vector<bool> joint_chain_fully_controlled_;

    // debug mode
    bool debug_mode_{false};
    std::atomic<bool> has_any_active_debug_subscriber_cache_{false};
    bool has_any_velocity_compensation_{false};
    bool should_compute_mass_matrix_{false};

    // MIT 控制接口写入数据位置定义
    static const int WRITE_MIT_INTERFACE_POSITION_DES = 0;
    // MIT 控制接口写入数据速度定义
    static const int WRITE_MIT_INTERFACE_VELOCITY_DES = 1;
    // MIT 控制接口写入数据前馈力/力矩定义
    static const int WRITE_MIT_INTERFACE_EFFORT_FF = 2;
    // MIT 控制接口写入数据位置比例增益定义
    static const int WRITE_MIT_INTERFACE_KP = 3;
    // MIT 控制接口写入数据速度比例增益定义
    static const int WRITE_MIT_INTERFACE_KD = 4;
    // MIT 控制接口写入数据总大小定义
    static const int WRITE_MIT_INTERFACE_SIZE = 5;

    // 非 MIT 控制接口写入数据位置定义
    static const int WRITE_NO_MIT_INTERFACE_EFFORT = 0;
    // 非 MIT 控制接口写入数据总大小定义
    static const int WRITE_NO_MIT_INTERFACE_SIZE = 1;

    // 关节状态接口读取数据位置定义
    static const int READ_STATE_INTERFACE_POSITION = 0;
    // 关节状态接口读取数据速度定义
    static const int READ_STATE_INTERFACE_VELOCITY = 1;
    // 关节状态接口读取数据力/力矩定义
    static const int READ_STATE_INTERFACE_EFFORT = 2;
    // 关节状态接口读取数据总大小定义
    static const int READ_STATE_INTERFACE_SIZE = 3;
    static constexpr unsigned int RT_INTERFACE_MAX_TRIES = 3;
    static constexpr auto RT_MODEL_LOCK_TIMEOUT = std::chrono::microseconds(50);

    // 关节参考接口读取数据位置定义
    static const int READ_REFERENCE_INTERFACE_POSITION = 0;
    // 关节参考接口读取数据速度定义
    static const int READ_REFERENCE_INTERFACE_VELOCITY = 1;
    // 关节参考接口读取数据总大小定义
    static const int READ_REFERENCE_INTERFACE_SIZE = 2;

    // 控制部分

    // 期望关节位置
    Eigen::VectorXd ref_p_;
    // 期望关节速度
    Eigen::VectorXd ref_v_;
    // 计算出来的期望关节力/力矩
    Eigen::VectorXd ref_e_;
    // 当前关节位置
    Eigen::VectorXd state_p_;
    // 当前关节速度
    Eigen::VectorXd state_v_;
    // 当前关节力/力矩
    Eigen::VectorXd state_e_;

    // nle(q,dq) = c(q,dq) + g(q)
    pinocchio::context::Data::VectorXs nonlinear_effects_;
    // G(q)
    pinocchio::context::Data::VectorXs G_;
    // 机械臂关节惯量矩阵
    pinocchio::context::Data::MatrixXs M_;
    // 机械臂关节惯量向量，从M_的对角线提取
    Eigen::VectorXd M_diag_;
    Eigen::Matrix<double, 6, Eigen::Dynamic> cartesian_force_jacobian_;
    Eigen::VectorXd tau_model_extra_;
    Eigen::VectorXd extra_tau_controlled_;

    // --- dob 观测器 ---

    // pre effort command
    Eigen::VectorXd tau_command_previous_;
    // 每个受控关节连续超出 effort 差值阈值的帧数
    std::vector<size_t> motor_disable_frame_counts_;
    // 每个受控关节当前是否判定为失能
    std::vector<bool> joint_motor_disabled_;

    // pre pos state for trigger_model_change_
    // Eigen::VectorXd pre_state_positions_;

    /**
     * @brief 写入控制接口，模拟mit控制器，如果写入电机是mit支持电机，则会交给电机计算，反之则由本控制器计算
     * @param pos_des 期望位置
     * @param vel_des 期望速度
     * @param effort_ff 前馈力/力矩
     * @param controlled_index 关节在受控关节运行时数组中的索引
     * @param only_write_effort 仅写入 effort_ff，不进行 pid 计算，kp,kd 设置为0
     * @return 是否写入成功
     */
    [[nodiscard]] bool _write_into_mit_interface(
        double pos_des,
        double vel_des,
        double effort_ff,
        const ControlledJointRuntime & joint_runtime,
        size_t controlled_index,
        bool only_write_effort = false
    );

    [[nodiscard]] bool _write_joint_command_interfaces(
        const ControlledJointRuntime & joint_runtime,
        double pos_des,
        double vel_des,
        double effort_ff,
        double kp,
        double kd,
        double effort,
        bool continue_on_failure = false
    );

    bool _is_mit_motor_supported(size_t controlled_index) const;

    /**
     * @brief update current state and robot model
     */
    bool _update_current_state();

    /**
     * @brief 更新参考值
     */
    bool _update_ref_state();

    /**
     * @brief 计算单个受控关节的模型补偿力/力矩，包含摩擦力补偿、重力补偿和速度补偿
     */
    double _compute_joint_compensation_torque(const ControlledJointRuntime & joint_runtime) const;

    /**
     * @brief 重力补偿模式
     */
    bool _control_model_gravity();

    /**
     * @brief 力位混合力控制模式
     */
    bool _control_model_force_potential_mixing();

    /**
     * @brief 阻抗控制模式
     */
    bool _control_model_impedance(const rclcpp::Time & time);

    /**
     * @brief 计算当前有效笛卡尔力请求映射得到的额外关节力矩
     */
    void _compute_cartesian_force_extra_torque(const rclcpp::Time & time);

    /**
     * @brief 突变后柔和恢复控制模式，使用ruckig进行轨迹规划
     */
    bool _control_model_safe_restore();

    void _refresh_publisher_subscription_caches();
    void _publish_control_mode(MITControllerMode mode);

}; // class RMMitController


} // namespace RM_hardware_interface

#include <pluginlib/class_list_macros.hpp>
PLUGINLIB_EXPORT_CLASS(RM_hardware_interface::RMMitController, controller_interface::ChainableControllerInterface);
    

#endif // RM_MIT_CONTROLLER__RM_MIT_CONTROLLER_HPP_
