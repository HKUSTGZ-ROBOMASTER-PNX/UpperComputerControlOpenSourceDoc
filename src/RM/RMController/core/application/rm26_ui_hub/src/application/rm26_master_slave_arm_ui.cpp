#include "rm26_ui_hub/application/rm26_master_slave_arm_ui.hpp"

#include <algorithm>
#include <cmath>

namespace
{

double rad_to_degree(double angle_in_rad)
{
    return angle_in_rad * 180.0 / M_PI;
}

} // namespace

namespace rm26_ui_hub
{

MasterSlaveArmUI::MasterSlaveArmUI(rclcpp::NodeOptions options)
    : GeneralUiDrawer("master_slave_arm_ui", options)
{
    this->declare_parameter<std::string>("master_arm_joint_state_topic",
        "/custom_controller/joint_states");
    this->declare_parameter<std::string>("slave_arm_joint_state_topic", "/rm_custom_controller/is_following");
    this->declare_parameter<std::string>("following_service_status_topic",
        "/following_service/status");
    this->declare_parameter<std::vector<std::string> >("master_joint_names",
        DEFAULT_MASTER_JOINT_NAMES);
    this->declare_parameter<std::vector<std::string> >("slave_joint_names", DEFAULT_SLAVE_JOINT_NAMES);
    this->declare_parameter<std::vector<std::string> >("slave_shape_names", SLAVE_SHAPE_NAMES);
    this->declare_parameter<std::vector<std::string> >("master_shape_names", MASTER_SHAPE_NAMES);
    this->declare_parameter<std::string>("following_status_shape_name", FOLLOWING_STATUS_SHAPE_NAME);
    this->declare_parameter<std::vector<double> >("zero_point_joint_positions_in_rand",
        ZERO_POINT_JOINT_POSITIONS_IN_RAND);
    this->declare_parameter<std::vector<double> >("link_lengths", LINK_LENGTHS);
    this->declare_parameter<int>("base_x", base_x_);
    this->declare_parameter<int>("base_y", base_y_);
    this->declare_parameter<int>("slave_color", slave_color_);
    this->declare_parameter<int>("master_color", master_color_);
    this->declare_parameter<int>("layer", layer_);
    this->declare_parameter<double>("time_out_s", time_out_s_);
    this->declare_parameter<int>("width", width_);
    this->declare_parameter<int>("font_size", font_size_);
    this->declare_parameter<int>("no_following_color", no_following_color_);
    this->declare_parameter<int>("following_color", following_color_);
    this->declare_parameter<double>("circle_radius", circle_radius_);
    this->declare_parameter<int>("character_baise_x", character_baise_x_);
    this->declare_parameter<int>("character_baise_y", character_baise_y_);
    this->declare_parameter<double>("arc_full_angle_in_degree", arc_full_angle_in_degree_);

    this->get_parameter("master_arm_joint_state_topic", master_arm_joint_state_topic_);
    this->get_parameter("slave_arm_joint_state_topic", slave_arm_joint_state_topic_);
    this->get_parameter("following_service_status_topic", following_service_status_topic_);
    this->get_parameter("base_x", base_x_);
    this->get_parameter("base_y", base_y_);
    this->get_parameter("slave_color", slave_color_);
    this->get_parameter("master_color", master_color_);
    this->get_parameter("layer", layer_);
    this->get_parameter("time_out_s", time_out_s_);
    this->get_parameter("width", width_);
    this->get_parameter("font_size", font_size_);
    this->get_parameter("no_following_color", no_following_color_);
    this->get_parameter("following_color", following_color_);
    this->get_parameter("circle_radius", circle_radius_);
    this->get_parameter("character_baise_x", character_baise_x_);
    this->get_parameter("character_baise_y", character_baise_y_);
    this->get_parameter("arc_full_angle_in_degree", arc_full_angle_in_degree_);
    {
        std::vector<std::string> master_joint_names_str;
        std::vector<std::string> slave_joint_names_str;
        std::vector<std::string> slave_shape_names_str;
        std::vector<std::string> master_shape_names_str;
        std::vector<double> zero_point_joint_positions_in_rand;
        std::vector<double> link_lengths;
        std::string following_status_shape_name_str;
        this->get_parameter("slave_shape_names", slave_shape_names_str);
        this->get_parameter("master_shape_names", master_shape_names_str);
        this->get_parameter("following_status_shape_name", following_status_shape_name_str);
        this->get_parameter("zero_point_joint_positions_in_rand", zero_point_joint_positions_in_rand);
        this->get_parameter("master_joint_names", master_joint_names_str);
        this->get_parameter("slave_joint_names", slave_joint_names_str);
        this->get_parameter("link_lengths", link_lengths);

        if (slave_shape_names_str.size() != ARM_JOINT_NUM ||
            master_shape_names_str.size() != ARM_JOINT_NUM)
        {
            RCLCPP_ERROR(this->get_logger(),
                "The size of slave_shape_names and master_shape_names should be %d", ARM_JOINT_NUM);
            throw std::runtime_error("The size of slave_shape_names and master_shape_names should be 7");
        }
        if (master_joint_names_str.size() != ARM_JOINT_NUM ||
            slave_joint_names_str.size() != ARM_JOINT_NUM)
        {
            RCLCPP_ERROR(this->get_logger(),
                "The size of master_joint_names and slave_joint_names should be %d", ARM_JOINT_NUM);
            throw std::runtime_error("The size of master_joint_names and slave_joint_names should be 7");
        }
        if (zero_point_joint_positions_in_rand.size() != ARM_JOINT_NUM) {
            RCLCPP_ERROR(this->get_logger(),
                "The size of zero_point_joint_positions_in_rand should be %d", ARM_JOINT_NUM);
            throw std::runtime_error("The size of zero_point_joint_positions_in_rand should be 7");
        }
        if (link_lengths.size() != ARM_JOINT_NUM) {
            RCLCPP_ERROR(this->get_logger(), "The size of link_lengths should be %d", ARM_JOINT_NUM);
            throw std::runtime_error("The size of link_lengths should be 7");
        }

        for (int i = 0; i < ARM_JOINT_NUM; ++i) {
            ShapeName slave_shape_name{};
            ShapeName master_shape_name{};
            if (slave_shape_names_str[i].size() != 3 || master_shape_names_str[i].size() != 3) {
                RCLCPP_ERROR(this->get_logger(),
                    "Each shape name in slave_shape_names and master_shape_names should be 3 characters long");
                throw std::runtime_error(
                          "Each shape name in slave_shape_names and master_shape_names should be 3 characters long");
            }
            std::copy_n(slave_shape_names_str[i].begin(), 3, slave_shape_name.begin());
            std::copy_n(master_shape_names_str[i].begin(), 3, master_shape_name.begin());
            slave_shape_names_[i] = slave_shape_name;
            master_shape_names_[i] = master_shape_name;
            zero_point_joint_positions_[i] = zero_point_joint_positions_in_rand[i];
            link_lengths_[i] = link_lengths[i];
            slave_joint_names_[i] = slave_joint_names_str[i];
            master_joint_names_[i] = master_joint_names_str[i];
            slave_name_pos_map_[slave_joint_names_[i]] = i;
            master_name_pos_map_[master_joint_names_[i]] = i;
        }
        if (following_status_shape_name_str.size() != 3) {
            RCLCPP_ERROR(this->get_logger(), "following_status_shape_name should be 3 characters long");
            throw std::runtime_error("following_status_shape_name should be 3 characters long");
        }
        std::copy_n(following_status_shape_name_str.begin(), 3, following_status_shape_name_.begin());
    }

    master_arm_subscription_ = this->create_subscription<sensor_msgs::msg::JointState>(
        master_arm_joint_state_topic_,
        1,
        [this](const sensor_msgs::msg::JointState::SharedPtr msg) {
            this->master_arm_callback(msg);
        });
    slave_arm_subscription_ = this->create_subscription<sensor_msgs::msg::JointState>(
        slave_arm_joint_state_topic_,
        1,
        [this](const sensor_msgs::msg::JointState::SharedPtr msg) {
            this->slave_arm_callback(msg);
        });
    following_service_status_subscription_ = this->create_subscription<std_msgs::msg::Bool>(
        following_service_status_topic_,
        1,
        [this](const std_msgs::msg::Bool::SharedPtr msg) {
            this->following_service_status_callback(msg);
        });

    const auto render_period = std::chrono::duration_cast<std::chrono::nanoseconds>(
        std::chrono::duration<double>(std::max(time_out_s_, 0.01)));
    render_timer_ = this->create_wall_timer(
        render_period,
        [this]() {
            render_timer_callback();
        });

    RCLCPP_INFO(this->get_logger(), "Parameters:");
    RCLCPP_INFO(this->get_logger(), "master_arm_joint_state_topic: %s",
        master_arm_joint_state_topic_.c_str());
    RCLCPP_INFO(this->get_logger(), "slave_arm_joint_state_topic: %s",
        slave_arm_joint_state_topic_.c_str());
    RCLCPP_INFO(this->get_logger(), "following_service_status_topic: %s",
        following_service_status_topic_.c_str());
    RCLCPP_INFO(this->get_logger(), "base_x: %d", base_x_);
    RCLCPP_INFO(this->get_logger(), "base_y: %d", base_y_);
    RCLCPP_INFO(this->get_logger(), "slave_color: %d", slave_color_);
    RCLCPP_INFO(this->get_logger(), "master_color: %d", master_color_);
    RCLCPP_INFO(this->get_logger(), "layer: %d", layer_);
    RCLCPP_INFO(this->get_logger(), "time_out_s: %f", time_out_s_);
    RCLCPP_INFO(this->get_logger(), "width: %d", width_);
    RCLCPP_INFO(this->get_logger(), "font_size: %d", font_size_);
    RCLCPP_INFO(this->get_logger(), "no_following_color: %d", no_following_color_);
    RCLCPP_INFO(this->get_logger(), "following_color: %d", following_color_);
    RCLCPP_INFO(this->get_logger(), "circle_radius: %f", circle_radius_);
    RCLCPP_INFO(this->get_logger(), "character_baise_x: %d", character_baise_x_);
    RCLCPP_INFO(this->get_logger(), "character_baise_y: %d", character_baise_y_);
    RCLCPP_INFO(this->get_logger(), "arc_full_angle_in_degree: %f", arc_full_angle_in_degree_);
}

void MasterSlaveArmUI::master_arm_callback(const sensor_msgs::msg::JointState::SharedPtr msg)
{
    const auto joint_positions =
        parse_joint_positions(msg, master_name_pos_map_, master_joint_names_);
    if (!joint_positions.has_value()) {
        return;
    }

    latest_master_joint_positions_ = joint_positions;
    master_dirty_ = true;
}

void MasterSlaveArmUI::slave_arm_callback(const sensor_msgs::msg::JointState::SharedPtr msg)
{
    const auto joint_positions =
        parse_joint_positions(msg, slave_name_pos_map_, slave_joint_names_);
    if (!joint_positions.has_value()) {
        return;
    }

    latest_slave_joint_positions_ = joint_positions;
    slave_dirty_ = true;
}

void MasterSlaveArmUI::following_service_status_callback(const std_msgs::msg::Bool::SharedPtr msg)
{
    latest_following_status_ = msg->data;
    following_dirty_ = true;
}

void MasterSlaveArmUI::render_timer_callback()
{
    if (master_dirty_ && latest_master_joint_positions_.has_value()) {
        draw_arm(*latest_master_joint_positions_, master_shape_names_, master_color_);
        master_dirty_ = false;
    }

    if (slave_dirty_ && latest_slave_joint_positions_.has_value()) {
        draw_arm(*latest_slave_joint_positions_, slave_shape_names_, slave_color_);
        slave_dirty_ = false;
    }

    if (following_dirty_ && latest_following_status_.has_value()) {
        submit_following_status(*latest_following_status_);
        following_dirty_ = false;
    }
}

std::optional<MasterSlaveArmUI::JointPositions>
MasterSlaveArmUI::parse_joint_positions(
    const sensor_msgs::msg::JointState::SharedPtr & msg,
    const std::unordered_map<std::string, uint32_t> & name_pos_map,
    const std::array<std::string, ARM_JOINT_NUM> & expected_joint_names) const
{
    JointPositions joint_positions{};
    joint_positions.fill(std::nan(""));

    for (size_t i = 0; i < msg->name.size(); ++i) {
        const auto & joint_name = msg->name[i];
        const auto map_it = name_pos_map.find(joint_name);
        if (map_it == name_pos_map.end()) {
            continue;
        }
        const uint32_t pos = map_it->second;
        if (pos < ARM_JOINT_NUM && i < msg->position.size()) {
            joint_positions[pos] = msg->position[i] + zero_point_joint_positions_[pos];
        }
    }

    for (int i = 0; i < ARM_JOINT_NUM; ++i) {
        if (std::isnan(joint_positions[i])) {
            RCLCPP_WARN(
                this->get_logger(),
                "Received joint state with missing joint positions, joint: %s. The arm shape will not be drawn",
                expected_joint_names[i].c_str());
            return std::nullopt;
        }
    }

    return joint_positions;
}

void MasterSlaveArmUI::submit_following_status(bool following)
{
    auto request = std::make_shared<rm_ui::srv::DrawShape::Request>();
    request->figure_name = following_status_shape_name_;
    request->layer = static_cast<uint8_t>(layer_);
    request->color = static_cast<uint8_t>(following ? following_color_ : no_following_color_);
    request->figure_type = rm_ui::srv::DrawShape_Request::TYPE_STRING;
    request->text = following ? "Follow" : "Not Following";
    request->font_size = static_cast<uint16_t>(font_size_);
    request->start_x = static_cast<uint16_t>(base_x_ + character_baise_x_);
    request->start_y = static_cast<uint16_t>(base_y_ + character_baise_y_);
    request->width = static_cast<uint16_t>(width_);

    DrawRequestOptions options;
    options.auto_resolve_conflicts = false;
    options.on_complete = [this](const DrawShapeResult & result) {
            if (!result.success || !result.response.success) {
                RCLCPP_ERROR_THROTTLE(
                    this->get_logger(),
                    *this->get_clock(),
                    1000,
                    "Failed to update following status");
            }
        };

    submit_draw_shape_request(
        request,
        std::move(options));
}

void MasterSlaveArmUI::draw_arm(
    const JointPositions & joint_positions,
    const std::array<ShapeName, ARM_JOINT_NUM> & shape_names,
    int color)
{
    const auto template_request = [this, color]() {
            auto request = std::make_shared<rm_ui::srv::DrawShape::Request>();
            request->layer = static_cast<uint8_t>(layer_);
            request->color = static_cast<uint8_t>(color);
            request->width = static_cast<uint16_t>(width_);
            return request;
        }();

    double previous_joint_end_x = base_x_;
    double previous_joint_end_y = base_y_;
    double previous_joint_angle = 0.0;

    std::vector<std::shared_ptr<rm_ui::srv::DrawShape::Request> > requests;
    requests.reserve(ARM_JOINT_NUM);

    {
        auto request = std::make_shared<rm_ui::srv::DrawShape::Request>(*template_request);
        request->figure_name = shape_names[0];
        request->figure_type = rm_ui::srv::DrawShape_Request::TYPE_ARC;
        request->start_x = static_cast<uint16_t>(base_x_);
        request->start_y = static_cast<uint16_t>(base_y_);
        request->x_semiaxis = static_cast<uint16_t>(circle_radius_);
        request->y_semiaxis = static_cast<uint16_t>(circle_radius_);
        request->start_angle = static_cast<uint16_t>(cal_start_angle(joint_positions[0]));
        request->end_angle = static_cast<uint16_t>(cal_end_angle(joint_positions[0]));
        requests.push_back(request);
    }

    {
        auto request = std::make_shared<rm_ui::srv::DrawShape::Request>(*template_request);
        request->figure_name = shape_names[1];
        request->figure_type = rm_ui::srv::DrawShape_Request::TYPE_LINE;
        request->start_x = static_cast<uint16_t>(base_x_);
        request->start_y = static_cast<uint16_t>(base_y_);
        request->end_x = static_cast<uint16_t>(base_x_ + link_lengths_[1] *
            std::cos(joint_positions[1]));
        request->end_y = static_cast<uint16_t>(base_y_ + link_lengths_[1] *
            std::sin(joint_positions[1]));
        previous_joint_end_x = request->end_x;
        previous_joint_end_y = request->end_y;
        previous_joint_angle = joint_positions[1];
        requests.push_back(request);
    }

    {
        auto request = std::make_shared<rm_ui::srv::DrawShape::Request>(*template_request);
        request->figure_name = shape_names[2];
        request->figure_type = rm_ui::srv::DrawShape_Request::TYPE_LINE;
        request->start_x = static_cast<uint16_t>(previous_joint_end_x);
        request->start_y = static_cast<uint16_t>(previous_joint_end_y);
        request->end_x = static_cast<uint16_t>(
            previous_joint_end_x - link_lengths_[2] *
            std::cos(joint_positions[2] - previous_joint_angle));
        request->end_y = static_cast<uint16_t>(
            previous_joint_end_y + link_lengths_[2] *
            std::sin(joint_positions[2] - previous_joint_angle));
        previous_joint_end_x = request->end_x;
        previous_joint_end_y = request->end_y;
        previous_joint_angle = joint_positions[2] - previous_joint_angle;
        requests.push_back(request);
    }

    {
        auto request = std::make_shared<rm_ui::srv::DrawShape::Request>(*template_request);
        request->figure_name = shape_names[3];
        request->figure_type = rm_ui::srv::DrawShape_Request::TYPE_ARC;
        request->start_x = static_cast<uint16_t>(previous_joint_end_x);
        request->start_y = static_cast<uint16_t>(previous_joint_end_y);
        request->x_semiaxis = static_cast<uint16_t>(circle_radius_);
        request->y_semiaxis = static_cast<uint16_t>(circle_radius_);
        request->start_angle = static_cast<uint16_t>(cal_start_angle(joint_positions[3]));
        request->end_angle = static_cast<uint16_t>(cal_end_angle(joint_positions[3]));
        requests.push_back(request);
    }

    {
        auto request = std::make_shared<rm_ui::srv::DrawShape::Request>(*template_request);
        request->figure_name = shape_names[4];
        request->figure_type = rm_ui::srv::DrawShape_Request::TYPE_LINE;
        request->start_x = static_cast<uint16_t>(previous_joint_end_x);
        request->start_y = static_cast<uint16_t>(previous_joint_end_y);
        request->end_x = static_cast<uint16_t>(
            previous_joint_end_x - link_lengths_[4] *
            std::cos(joint_positions[4] + previous_joint_angle));
        request->end_y = static_cast<uint16_t>(
            previous_joint_end_y + link_lengths_[4] *
            std::sin(joint_positions[4] + previous_joint_angle));
        previous_joint_end_x = request->end_x;
        previous_joint_end_y = request->end_y;
        previous_joint_angle = joint_positions[4] + previous_joint_angle;
        requests.push_back(request);
    }

    {
        auto request = std::make_shared<rm_ui::srv::DrawShape::Request>(*template_request);
        request->figure_name = shape_names[5];
        request->figure_type = rm_ui::srv::DrawShape_Request::TYPE_LINE;
        request->start_x = static_cast<uint16_t>(previous_joint_end_x);
        request->start_y = static_cast<uint16_t>(previous_joint_end_y);
        request->end_x = static_cast<uint16_t>(
            previous_joint_end_x - link_lengths_[5] *
            std::cos(joint_positions[5] + previous_joint_angle));
        request->end_y = static_cast<uint16_t>(
            previous_joint_end_y + link_lengths_[5] *
            std::sin(joint_positions[5] + previous_joint_angle));
        previous_joint_end_x = request->end_x;
        previous_joint_end_y = request->end_y;
        previous_joint_angle = joint_positions[5] + previous_joint_angle;
        requests.push_back(request);
    }

    {
        auto request = std::make_shared<rm_ui::srv::DrawShape::Request>(*template_request);
        request->figure_name = shape_names[6];
        request->figure_type = rm_ui::srv::DrawShape_Request::TYPE_ARC;
        request->start_x = static_cast<uint16_t>(previous_joint_end_x);
        request->start_y = static_cast<uint16_t>(previous_joint_end_y);
        request->x_semiaxis = static_cast<uint16_t>(circle_radius_);
        request->y_semiaxis = static_cast<uint16_t>(circle_radius_);
        request->start_angle = static_cast<uint16_t>(cal_start_angle(joint_positions[6]));
        request->end_angle = static_cast<uint16_t>(cal_end_angle(joint_positions[6]));
        requests.push_back(request);
    }

    for (const auto & request : requests) {
        DrawRequestOptions options;
        options.auto_resolve_conflicts = true;
        options.on_complete = [this](const DrawShapeResult & result) {
                if (!result.success || !result.response.success) {
                    RCLCPP_ERROR_THROTTLE(
                        this->get_logger(),
                        *this->get_clock(),
                        1000,
                        "Failed to call draw shape service to draw arm");
                }
            };

        submit_draw_shape_request(
            request,
            std::move(options));
    }
}

double MasterSlaveArmUI::cal_start_angle(const double & joint_angle_in_rad)
{
    double angle = rad_to_degree(joint_angle_in_rad) - arc_full_angle_in_degree_ / 2.0;

    while(angle < 0.0) {
        angle += 360.0;
    }

    return angle;
}

double MasterSlaveArmUI::cal_end_angle(const double & joint_angle_in_rad)
{
    double angle = rad_to_degree(joint_angle_in_rad) + arc_full_angle_in_degree_ / 2.0;

    while(angle < 0.0) {
        angle += 360.0;
    }

    return angle;
}

} // namespace rm26_ui_hub

#include "rclcpp_components/register_node_macro.hpp"
RCLCPP_COMPONENTS_REGISTER_NODE(rm26_ui_hub::MasterSlaveArmUI)
