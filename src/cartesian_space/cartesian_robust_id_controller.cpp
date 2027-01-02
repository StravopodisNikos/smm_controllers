#include "smm_controllers/cartesian_space/cartesian_robust_id_controller.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <unordered_set>
#include <iostream>
#include "smm_screws/robot_parameters.h"
#include <stdexcept>
#include <sstream>

#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include "pluginlib/class_list_macros.hpp"

#include "smm_controllers/core/smm_controller_utils.hpp"

namespace smm_controllers
{

CartesianRobustInvDynController::CartesianRobustInvDynController()
: controller_interface::ControllerInterface()
{
}

controller_interface::CallbackReturn CartesianRobustInvDynController::on_init()
{
  try {
    auto_declare<std::vector<std::string>>("joints", std::vector<std::string>{});

    auto_declare<std::vector<double>>("kp_position", std::vector<double>{});
    auto_declare<std::vector<double>>("kd_position", std::vector<double>{});

    auto_declare<std::vector<double>>("kp_orientation", std::vector<double>{});
    auto_declare<std::vector<double>>("kd_orientation", std::vector<double>{});

    auto_declare<std::vector<double>>("lambda_position", std::vector<double>{});
    auto_declare<std::vector<double>>("lambda_orientation", std::vector<double>{});

    auto_declare<std::vector<double>>("k1_position", std::vector<double>{});
    auto_declare<std::vector<double>>("k1_orientation", std::vector<double>{});

    auto_declare<std::vector<double>>("k2_position", std::vector<double>{});
    auto_declare<std::vector<double>>("k2_orientation", std::vector<double>{});

    auto_declare<double>("tanh_kappa", 5.0);

    auto_declare<std::vector<double>>("x_des", std::vector<double>{});
    auto_declare<std::vector<double>>("orientation_des", std::vector<double>{});

    auto_declare<double>("reference_timeout_s", 0.25);
    auto_declare<bool>("hold_initial_position", true);
    auto_declare<bool>("publish_error_state", true);
    auto_declare<bool>("publish_desired_state", true);
    auto_declare<bool>("publish_current_state", true);
    auto_declare<bool>("publish_full_debug_state", true);

    // Velocity & Torque limits
    auto_declare<double>("effort_limit", 80.0); // this is a compromise between stepper and dxl max torques
    auto_declare<bool>("enforce_velocity_limits", true);
    auto_declare<double>("default_velocity_limit", 4.0841); // same as xacro
    auto_declare<double>("velocity_soft_margin", 0.25);
    auto_declare<double>("velocity_brake_gain", 15.0);
    auto_declare<std::vector<double>>("joint_velocity_limits", std::vector<double>{});
    auto_declare<std::vector<double>>("joint_effort_limits", std::vector<double>{});

    auto_declare<std::string>(
      "kinematics_data_dir",
      "/home/nikos/ros2_ws/src/smm_class_pkgs/smm_data/synthesis/yaml");

    auto_declare<std::string>(
      "dynamics_data_dir",
      "/home/nikos/ros2_ws/src/smm_class_pkgs/smm_data/synthesis/yaml");

    auto_declare<std::string>("gravity_representation", "body");
    auto_declare<std::string>("fixed_frame", "world");

    auto_declare<double>("task_acceleration_scale", 1.0);
    auto_declare<double>("condition_soft_limit", 500.0);
    auto_declare<double>("condition_hard_limit", 2000.0);
    auto_declare<bool>("orientation_condition_scaling", true);
    
    auto_declare<std::string>("operational_dynamics_method","exact_with_damped_fallback");
    auto_declare<double>("operational_damping",1.0e-3);

  } catch (const std::exception & e) {
    RCLCPP_ERROR(
      get_node()->get_logger(),
      "Exception during on_init: %s",
      e.what());
    return controller_interface::CallbackReturn::ERROR;
  }

  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::InterfaceConfiguration
CartesianRobustInvDynController::command_interface_configuration() const
{
  controller_interface::InterfaceConfiguration config;
  config.type = controller_interface::interface_configuration_type::INDIVIDUAL;
  config.names = make_interface_names(joint_names_, hardware_interface::HW_IF_EFFORT);
  return config;
}

controller_interface::InterfaceConfiguration
CartesianRobustInvDynController::state_interface_configuration() const
{
  controller_interface::InterfaceConfiguration config;
  config.type = controller_interface::interface_configuration_type::INDIVIDUAL;

  auto position_names =
    make_interface_names(joint_names_, hardware_interface::HW_IF_POSITION);

  auto velocity_names =
    make_interface_names(joint_names_, hardware_interface::HW_IF_VELOCITY);

  config.names.reserve(position_names.size() + velocity_names.size());
  config.names.insert(config.names.end(), position_names.begin(), position_names.end());
  config.names.insert(config.names.end(), velocity_names.begin(), velocity_names.end());

  return config;
}

controller_interface::CallbackReturn CartesianRobustInvDynController::on_configure(
  const rclcpp_lifecycle::State &)
{
  try {
    {
        std::lock_guard<std::mutex> lock(reference_mutex_);
        reference_accepting_ = false;
        reference_pending_ = false;
        latest_trajectory_stamp_ns_ = 0;
    }
    reference_timeout_s_ = get_node()->get_parameter("reference_timeout_s").as_double();
    if (!std::isfinite(reference_timeout_s_) || reference_timeout_s_ < 0.1 ||
        reference_timeout_s_ > 2.0)
    {
        RCLCPP_ERROR(get_node()->get_logger(), "reference_timeout_s must be 0.1..2.0 s");
        return controller_interface::CallbackReturn::ERROR;
    }

    joint_names_ = get_node()->get_parameter("joints").as_string_array();

    kp_position_ = get_node()->get_parameter("kp_position").as_double_array();
    kd_position_ = get_node()->get_parameter("kd_position").as_double_array();

    kp_orientation_ = get_node()->get_parameter("kp_orientation").as_double_array();
    kd_orientation_ = get_node()->get_parameter("kd_orientation").as_double_array();

    x_des_ = get_node()->get_parameter("x_des").as_double_array();
    orientation_des_ = get_node()->get_parameter("orientation_des").as_double_array();

    hold_initial_position_ =
        get_node()->get_parameter("hold_initial_position").as_bool();

    publish_error_state_ =
        get_node()->get_parameter("publish_error_state").as_bool();

    publish_desired_state_ =
        get_node()->get_parameter("publish_desired_state").as_bool();

    publish_current_state_ =
        get_node()->get_parameter("publish_current_state").as_bool();

    publish_full_debug_state_ =
        get_node()->get_parameter("publish_full_debug_state").as_bool();

    kinematics_data_dir_ =
        get_node()->get_parameter("kinematics_data_dir").as_string();

    dynamics_data_dir_ =
        get_node()->get_parameter("dynamics_data_dir").as_string();

    gravity_representation_ =
        get_node()->get_parameter("gravity_representation").as_string();

    fixed_frame_ =
        get_node()->get_parameter("fixed_frame").as_string();

    task_acceleration_scale_ =
        get_node()->get_parameter("task_acceleration_scale").as_double();

    condition_soft_limit_ =
        get_node()->get_parameter("condition_soft_limit").as_double();

    condition_hard_limit_ =
        get_node()->get_parameter("condition_hard_limit").as_double();

    orientation_condition_scaling_ =
        get_node()->get_parameter("orientation_condition_scaling").as_bool();

    operational_dynamics_method_ =
        get_node()->get_parameter("operational_dynamics_method").as_string();

    operational_damping_ =
        get_node()->get_parameter("operational_damping").as_double();

    const auto lambda_position =
        get_node()->get_parameter("lambda_position").as_double_array();

    const auto lambda_orientation =
        get_node()->get_parameter("lambda_orientation").as_double_array();

    const auto k1_position =
        get_node()->get_parameter("k1_position").as_double_array();

    const auto k1_orientation =
        get_node()->get_parameter("k1_orientation").as_double_array();

    const auto k2_position =
        get_node()->get_parameter("k2_position").as_double_array();

    const auto k2_orientation =
        get_node()->get_parameter("k2_orientation").as_double_array();

    tanh_kappa_ =
        get_node()->get_parameter("tanh_kappa").as_double();

    effort_limit_ =
        get_node()->get_parameter("effort_limit").as_double();

    const auto n = joint_names_.size();

    // Selected nonredundant Cartesian task: [linear; angular], at most 6 rows.
    if (n < 3 || n > 6 || n > static_cast<std::size_t>(robot_params::MAX_DOF)) {
        throw std::runtime_error("Expected 3..6 active SMM joints within the core DOF limit.");
    }
    const std::unordered_set<std::string> unique_names(joint_names_.begin(), joint_names_.end());
    if (unique_names.size() != n || unique_names.count("") != 0) {
        throw std::runtime_error("Joint names must be nonempty and unique.");
    }
    if (fixed_frame_.empty() || kinematics_data_dir_.empty() || dynamics_data_dir_.empty() ||
        kinematics_data_dir_ != dynamics_data_dir_) {
        throw std::runtime_error("Use the same nonempty synthesis directory for both adapters.");
    }
    if (!std::isfinite(task_acceleration_scale_) || task_acceleration_scale_ < 0.0 ||
        !std::isfinite(condition_soft_limit_) || condition_soft_limit_ < 1.0 ||
        !std::isfinite(condition_hard_limit_) || condition_hard_limit_ <= condition_soft_limit_ ||
        !std::isfinite(operational_damping_) || operational_damping_ <= 0.0 ||
        operational_damping_ > std::numeric_limits<float>::max()) {
        throw std::runtime_error("Invalid acceleration scale, conditioning limits or damping.");
    }
    const auto valid_gains = [](const std::vector<double> & v) {
        return std::all_of(v.begin(), v.end(), [](double x) {
            return std::isfinite(x) && x >= 0.0;
        });
    };
    for (const auto * v : {&kp_position_, &kd_position_, &kp_orientation_, &kd_orientation_}) {
        if (!valid_gains(*v)) {
            throw std::runtime_error("PD gains must be finite and nonnegative.");
        }
    }
    for (const auto * v : {&lambda_position, &lambda_orientation, &k1_position,
                          &k1_orientation, &k2_position, &k2_orientation}) {
        if (!valid_gains(*v)) {
            throw std::runtime_error("Robust gains must be finite and nonnegative.");
        }
    }
    if (!hold_initial_position_ && x_des_.empty()) {
        throw std::runtime_error("Provide x_des or enable initial-pose hold.");
    }
    if (n > 3 && hold_initial_position_ && x_des_.empty() && !orientation_des_.empty()) {
        // Both existing controllers hold the measured orientation in this mode.
        RCLCPP_WARN(get_node()->get_logger(), "Initial-pose hold ignores orientation_des.");
    }

    if (
        kp_position_.size() != 3 ||
        kd_position_.size() != 3 ||
        kp_orientation_.size() != 3 ||
        kd_orientation_.size() != 3)
    {
        RCLCPP_ERROR(
        get_node()->get_logger(),
        "Cartesian pose gains must all have exactly 3 values. "
        "kp_position=%zu kd_position=%zu kp_orientation=%zu kd_orientation=%zu",
        kp_position_.size(),
        kd_position_.size(),
        kp_orientation_.size(),
        kd_orientation_.size());
        return controller_interface::CallbackReturn::ERROR;
    }

    if (
        lambda_position.size() != 3 ||
        lambda_orientation.size() != 3 ||
        k1_position.size() != 3 ||
        k1_orientation.size() != 3 ||
        k2_position.size() != 3 ||
        k2_orientation.size() != 3)
        {
        RCLCPP_ERROR(
            get_node()->get_logger(),
            "Robust Cartesian gains must all have exactly 3 values. "
            "lambda_position=%zu lambda_orientation=%zu k1_position=%zu "
            "k1_orientation=%zu k2_position=%zu k2_orientation=%zu",
            lambda_position.size(),
            lambda_orientation.size(),
            k1_position.size(),
            k1_orientation.size(),
            k2_position.size(),
            k2_orientation.size());

        return controller_interface::CallbackReturn::ERROR;
    }

    if (!std::isfinite(tanh_kappa_) || tanh_kappa_ <= 0.0 ||
        !std::isfinite(effort_limit_) || effort_limit_ <= 0.0) {
        throw std::runtime_error("tanh_kappa and effort_limit must be finite and positive.");
    }

    // Effort limits
    const auto joint_effort_limits_param =
      get_node()->get_parameter("joint_effort_limits").as_double_array();

    joint_effort_limits_.resize(n);

    if (joint_effort_limits_param.empty()) {
      joint_effort_limits_.setConstant(effort_limit_);
    } else if (joint_effort_limits_param.size() == n) {
      for (std::size_t i = 0; i < n; ++i) {
        joint_effort_limits_(i) = joint_effort_limits_param[i];
      }
    } else {
      throw std::runtime_error(
        "joint_effort_limits must be empty or have size equal to number of active joints.");
    }

    for (Eigen::Index i = 0; i < joint_effort_limits_.size(); ++i) {
      if (!std::isfinite(joint_effort_limits_(i)) || joint_effort_limits_(i) <= 0.0) {
        throw std::runtime_error("All joint_effort_limits values must be positive.");
      }
    }

    RCLCPP_INFO(
      get_node()->get_logger(),
      "Joint effort limits loaded. First joint limit=%.3f Nm, scalar fallback=%.3f Nm",
      joint_effort_limits_(0),
      effort_limit_);

    std::ostringstream oss;
    oss << "Joint effort limits: ";
    for (Eigen::Index i = 0; i < joint_effort_limits_.size(); ++i) {
      oss << joint_names_[static_cast<std::size_t>(i)]
          << "=" << joint_effort_limits_(i) << " ";
    }

    RCLCPP_INFO(
      get_node()->get_logger(),
      "%s",
      oss.str().c_str());

    // Velocity limits
    enforce_velocity_limits_ =
      get_node()->get_parameter("enforce_velocity_limits").as_bool();

    default_velocity_limit_ =
      get_node()->get_parameter("default_velocity_limit").as_double();

    velocity_soft_margin_ =
      get_node()->get_parameter("velocity_soft_margin").as_double();

    velocity_brake_gain_ =
      get_node()->get_parameter("velocity_brake_gain").as_double();

    const auto joint_velocity_limits_param =
      get_node()->get_parameter("joint_velocity_limits").as_double_array();

    if (!std::isfinite(default_velocity_limit_) || default_velocity_limit_ <= 0.0 ||
        !std::isfinite(velocity_soft_margin_) || velocity_soft_margin_ <= 0.0 ||
        !std::isfinite(velocity_brake_gain_) || velocity_brake_gain_ < 0.0) {
        throw std::runtime_error("Invalid velocity limiter configuration.");
    }

    joint_velocity_limits_.resize(n);

    if (joint_velocity_limits_param.empty()) {
      joint_velocity_limits_.setConstant(default_velocity_limit_);
    } else if (joint_velocity_limits_param.size() == 1) {
      joint_velocity_limits_.setConstant(joint_velocity_limits_param[0]);
    } else if (joint_velocity_limits_param.size() == n) {
      for (std::size_t i = 0; i < n; ++i) {
        joint_velocity_limits_(i) = joint_velocity_limits_param[i];
      }
    } else {
      throw std::runtime_error(
        "joint_velocity_limits must be empty, size 1, or equal to number of active joints.");
    }

    for (Eigen::Index i = 0; i < joint_velocity_limits_.size(); ++i) {
      if (!std::isfinite(joint_velocity_limits_(i)) || joint_velocity_limits_(i) <= 0.0) {
        throw std::runtime_error("All joint_velocity_limits values must be positive.");
      }
    }

    RCLCPP_INFO(
      get_node()->get_logger(),
      "Velocity-limit torque filter: enabled=%s, default_velocity_limit=%.4f rad/s, "
      "soft_margin=%.4f rad/s, brake_gain=%.4f",
      enforce_velocity_limits_ ? "true" : "false",
      default_velocity_limit_,
      velocity_soft_margin_,
      velocity_brake_gain_);

    if (!x_des_.empty() && x_des_.size() != 3) {
        RCLCPP_ERROR(
        get_node()->get_logger(),
        "Parameter 'x_des' must be empty or have exactly 3 values. Got %zu.",
        x_des_.size());
        return controller_interface::CallbackReturn::ERROR;
    }

    if (!orientation_des_.empty() && orientation_des_.size() != 4) {
        RCLCPP_ERROR(
        get_node()->get_logger(),
        "Parameter 'orientation_des' must be empty or have exactly 4 values [x,y,z,w]. Got %zu.",
        orientation_des_.size());
        return controller_interface::CallbackReturn::ERROR;
    }

    if (!expandVector3(x_des_, x_des_eig_, "x_des")) {
        return controller_interface::CallbackReturn::ERROR;
    }

    if (!quaternionVectorToRotation(orientation_des_, R_des_, "orientation_des")) {
        return controller_interface::CallbackReturn::ERROR;
    }

    xdot_des_eig_.setZero();
    omega_des_.setZero();

    q_.resize(static_cast<Eigen::Index>(n));
    qdot_.resize(static_cast<Eigen::Index>(n));

    gravity_.resize(static_cast<Eigen::Index>(n));
    tau_task_.resize(static_cast<Eigen::Index>(n));
    tau_.resize(static_cast<Eigen::Index>(n));

    q_error_debug_.resize(static_cast<Eigen::Index>(n));
    qdot_error_debug_.resize(static_cast<Eigen::Index>(n));

    Jop_.resize(6, static_cast<Eigen::Index>(n));

    singular_values_.resize(std::min<size_t>(6, n));
    jacobian_column_norms_.resize(static_cast<Eigen::Index>(n));

    wrench_cmd_.resize(static_cast<Eigen::Index>(n));

    Mx_.resize(n, n);
    Cx_.resize(n);
    Gx_.resize(n);
    Jx_.resize(n, n);
    dJx_.resize(n, n);

    operational_error_.resize(n);
    operational_velocity_error_.resize(n);
    operational_acceleration_ref_.resize(n);
    operational_wrench_.resize(n);

    lambda_.resize(static_cast<Eigen::Index>(n));
    k1_.resize(static_cast<Eigen::Index>(n));
    k2_.resize(static_cast<Eigen::Index>(n));

    sliding_variable_.resize(static_cast<Eigen::Index>(n));
    nominal_wrench_.resize(static_cast<Eigen::Index>(n));
    robust_wrench_.resize(static_cast<Eigen::Index>(n));

    q_.setZero();
    qdot_.setZero();

    gravity_.setZero();
    tau_task_.setZero();
    tau_.setZero();

    q_error_debug_.setZero();
    qdot_error_debug_.setZero();

    x_.setZero();
    xdot_.setZero();
    R_.setIdentity();
    omega_.setZero();

    x_error_.setZero();
    xdot_error_.setZero();
    orientation_error_.setZero();
    omega_error_.setZero();

    force_cmd_.setZero();
    moment_cmd_.setZero();
    wrench_cmd_.setZero();

    Jop_.setZero();

    singular_values_.setZero();
    jacobian_column_norms_.setZero();
    jacobian_condition_ = 0.0;

    Mx_.setZero();
    Cx_.setZero();
    Gx_.setZero();
    Jx_.setZero();
    dJx_.setZero();

    operational_error_.setZero();
    operational_velocity_error_.setZero();
    operational_acceleration_ref_.setZero();
    operational_wrench_.setZero();

    lambda_.setZero();
    k1_.setZero();
    k2_.setZero();

    for (std::size_t i = 0; i < n; ++i) {
        if (i < 3) {
            lambda_(static_cast<Eigen::Index>(i)) = lambda_position[i];
            k1_(static_cast<Eigen::Index>(i)) = k1_position[i];
            k2_(static_cast<Eigen::Index>(i)) = k2_position[i];
        } else {
            const std::size_t oi = i - 3;

            if (oi < 3) {
            lambda_(static_cast<Eigen::Index>(i)) = lambda_orientation[oi];
            k1_(static_cast<Eigen::Index>(i)) = k1_orientation[oi];
            k2_(static_cast<Eigen::Index>(i)) = k2_orientation[oi];
            }
        }
    }

    sliding_variable_.setZero();
    nominal_wrench_.setZero();
    robust_wrench_.setZero();

    if (!kinematics_adapter_.initialize(kinematics_data_dir_)) {
        RCLCPP_ERROR(
        get_node()->get_logger(),
        "Failed to initialize SmmKinematicsAdapter with kinematics_data_dir='%s'",
        kinematics_data_dir_.c_str());
        return controller_interface::CallbackReturn::ERROR;
    }

    if (!dynamics_adapter_.initialize(
        dynamics_data_dir_,
        gravity_representation_,
        operational_dynamics_method_,
        operational_damping_))
    {
    RCLCPP_ERROR(
        get_node()->get_logger(),
        "Failed to initialize dynamics adapter.");

    return CallbackReturn::ERROR;
    }

    if (kinematics_adapter_.dof() != static_cast<int>(n)) {
        RCLCPP_ERROR(
        get_node()->get_logger(),
        "DOF mismatch. Controller joints=%zu, kinematics DOF=%d",
        n,
        kinematics_adapter_.dof());
        return controller_interface::CallbackReturn::ERROR;
    }

    if (dynamics_adapter_.dof() != static_cast<int>(n)) {
        RCLCPP_ERROR(
        get_node()->get_logger(),
        "DOF mismatch. Controller joints=%zu, dynamics DOF=%d",
        n,
        dynamics_adapter_.dof());
        return controller_interface::CallbackReturn::ERROR;
    }

    configured_reference_ = CartesianReference{};
    configured_reference_.position = x_des_eig_;
    configured_reference_.orientation = R_des_;

    // Same command/telemetry split as RIDOSC*.
    desired_cartesian_sub_ =
        get_node()->create_subscription<geometry_msgs::msg::PoseStamped>(
            "~/desired_cartesian_pose", rclcpp::QoS(1).reliable().durability_volatile(),
            std::bind(&CartesianRobustInvDynController::desiredCartesianCallback,
                this, std::placeholders::_1));

    trajectory_sub_ =
        get_node()->create_subscription<trajectory_msgs::msg::MultiDOFJointTrajectory>(
            "~/desired_cartesian_trajectory", rclcpp::QoS(1).best_effort().durability_volatile(),
            std::bind(&CartesianRobustInvDynController::trajectoryCallback,
                this, std::placeholders::_1));

    reference_echo_pub_ =
        get_node()->create_publisher<trajectory_msgs::msg::MultiDOFJointTrajectory>(
            "~/applied_cartesian_setpoint", rclcpp::QoS(1).best_effort().durability_volatile());
    reference_echo_msg_.header.frame_id = fixed_frame_;
    reference_echo_msg_.joint_names = {"tcp"};
    reference_echo_msg_.points.resize(1);
    reference_echo_msg_.points[0].transforms.resize(1);
    reference_echo_msg_.points[0].velocities.resize(1);
    reference_echo_msg_.points[0].accelerations.resize(1);

    if (publish_desired_state_) {
        desired_cartesian_pub_ =
        get_node()->create_publisher<geometry_msgs::msg::PoseStamped>(
            "~/desired_cartesian_state",
            rclcpp::SystemDefaultsQoS());
    }

    if (publish_current_state_) {
        current_cartesian_pub_ =
        get_node()->create_publisher<geometry_msgs::msg::PoseStamped>(
            "~/current_cartesian_state",
            rclcpp::SystemDefaultsQoS());
    }

    if (publish_error_state_) {
        position_error_pub_ =
        get_node()->create_publisher<geometry_msgs::msg::Vector3Stamped>(
            "~/cartesian_error_state",
            rclcpp::SystemDefaultsQoS());

        orientation_error_pub_ =
        get_node()->create_publisher<geometry_msgs::msg::Vector3Stamped>(
            "~/orientation_error_state",
            rclcpp::SystemDefaultsQoS());

        error_state_pub_ =
        get_node()->create_publisher<sensor_msgs::msg::JointState>(
            "~/error_state",
            rclcpp::SystemDefaultsQoS());

        q_error_pubs_.clear();
        q_error_msgs_.clear();

        q_error_pubs_.reserve(n);
        q_error_msgs_.resize(n);

        for (size_t i = 0; i < n; ++i) {
        const std::string topic_name =
            "~/q_error_" + std::to_string(i);

        q_error_pubs_.push_back(
            get_node()->create_publisher<std_msgs::msg::Float64>(
            topic_name,
            rclcpp::SystemDefaultsQoS()));
        }
    }

    if (publish_full_debug_state_) {
        task_force_pub_ =
        get_node()->create_publisher<geometry_msgs::msg::Vector3Stamped>(
            "~/task_force",
            rclcpp::SystemDefaultsQoS());

        task_moment_pub_ =
        get_node()->create_publisher<geometry_msgs::msg::Vector3Stamped>(
            "~/task_moment",
            rclcpp::SystemDefaultsQoS());

        task_torque_pub_ =
        get_node()->create_publisher<sensor_msgs::msg::JointState>(
            "~/task_torque",
            rclcpp::SystemDefaultsQoS());

        gravity_torque_pub_ =
        get_node()->create_publisher<sensor_msgs::msg::JointState>(
            "~/gravity_torque",
            rclcpp::SystemDefaultsQoS());

        commanded_torque_pub_ =
        get_node()->create_publisher<sensor_msgs::msg::JointState>(
            "~/commanded_torque",
            rclcpp::SystemDefaultsQoS());

        jacobian_condition_pub_ =
        get_node()->create_publisher<std_msgs::msg::Float64>(
            "~/jacobian_condition",
            rclcpp::SystemDefaultsQoS());

        jacobian_singular_values_pub_ =
        get_node()->create_publisher<sensor_msgs::msg::JointState>(
            "~/jacobian_singular_values",
            rclcpp::SystemDefaultsQoS());

        jacobian_column_norms_pub_ =
        get_node()->create_publisher<sensor_msgs::msg::JointState>(
            "~/jacobian_column_norms",
            rclcpp::SystemDefaultsQoS());

        // Common task-space diagnostics; identical message layout to RIDOSC*.
        const std::vector<std::string> components{"x", "y", "z", "rx", "ry", "rz"};
        const auto init_debug = [&](auto & pub, auto & msg, const char * topic) {
            pub = get_node()->create_publisher<sensor_msgs::msg::JointState>(
                topic, rclcpp::SystemDefaultsQoS());
            msg.name.assign(components.begin(), components.begin() + n);
            msg.header.frame_id = fixed_frame_;
            msg.effort.resize(n, 0.0);
        };
        init_debug(sliding_variable_pub_, sliding_variable_msg_, "~/sliding_variable");
        init_debug(nominal_wrench_pub_, nominal_wrench_msg_, "~/nominal_wrench");
        init_debug(robust_wrench_pub_, robust_wrench_msg_, "~/robust_wrench");

        task_torque_msg_.name = joint_names_;
        gravity_torque_msg_.name = joint_names_;
        commanded_torque_msg_.name = joint_names_;
        jacobian_column_norms_msg_.name = joint_names_;

        jacobian_singular_values_msg_.name.clear();
        for (Eigen::Index i = 0; i < singular_values_.size(); ++i) {
        jacobian_singular_values_msg_.name.push_back(
            "sigma_" + std::to_string(i + 1));
        }
    }

    RCLCPP_INFO(
        get_node()->get_logger(),
        "Configured CartesianRobustInvDynController with %zu joints.", n);

    RCLCPP_INFO(
        get_node()->get_logger(),
        "Cartesian reference topics: ~/desired_cartesian_pose and ~/desired_cartesian_trajectory");

    return controller_interface::CallbackReturn::SUCCESS;
  } catch (const std::exception & e) {
    RCLCPP_ERROR(get_node()->get_logger(), "RIDOSC configure failed: %s", e.what());
    return controller_interface::CallbackReturn::ERROR;
  }
}

controller_interface::CallbackReturn CartesianRobustInvDynController::on_activate(
  const rclcpp_lifecycle::State &)
{
  const auto n = joint_names_.size();

  if (command_interfaces_.size() != n) {
    RCLCPP_ERROR(
      get_node()->get_logger(),
      "Expected %zu effort command interfaces, got %zu.",
      n,
      command_interfaces_.size());
    return controller_interface::CallbackReturn::ERROR;
  }

  if (state_interfaces_.size() != 2 * n) {
    RCLCPP_ERROR(
      get_node()->get_logger(),
      "Expected %zu state interfaces, got %zu.",
      2 * n,
      state_interfaces_.size());
    return controller_interface::CallbackReturn::ERROR;
  }

  // Validate actual loaned interfaces, not merely their count.
  const auto expected_commands = command_interface_configuration().names;
  const auto expected_states = state_interface_configuration().names;
  for (std::size_t i = 0; i < n; ++i) {
    if (command_interfaces_[i].get_name() != expected_commands[i]) {
      RCLCPP_ERROR(get_node()->get_logger(), "RIDOSC command interface order mismatch.");
      return controller_interface::CallbackReturn::ERROR;
    }
  }
  for (std::size_t i = 0; i < 2 * n; ++i) {
    if (state_interfaces_[i].get_name() != expected_states[i]) {
      RCLCPP_ERROR(get_node()->get_logger(), "RIDOSC state interface order mismatch.");
      return controller_interface::CallbackReturn::ERROR;
    }
  }

  RCLCPP_INFO(
    get_node()->get_logger(),
    "Command interface order:");

  for (std::size_t i = 0; i < command_interfaces_.size(); ++i) {
    RCLCPP_INFO(
      get_node()->get_logger(),
      "  command_interfaces_[%zu] = %s/%s ; expected joint_names_[%zu] = %s",
      i,
      command_interfaces_[i].get_prefix_name().c_str(),
      command_interfaces_[i].get_interface_name().c_str(),
      i,
      joint_names_[i].c_str());
  }

  if (!readStateInterfaces()) {
    return controller_interface::CallbackReturn::ERROR;
  }

  if (!computeCartesianPoseKinematics()) {
    return controller_interface::CallbackReturn::ERROR;
  }

  x_des_eig_ = configured_reference_.position;
  R_des_ = configured_reference_.orientation;
  xdot_des_eig_.setZero();
  omega_des_.setZero();
  xddot_des_eig_.setZero();
  omega_dot_des_.setZero();
  trajectory_active_ = false;
  applied_trajectory_stamp_ns_ = 0;
  last_reference_echo_ns_ = -1;

  if (hold_initial_position_ && x_des_.empty()) {
    x_des_eig_ = x_;
    R_des_ = R_;

    xdot_des_eig_.setZero();
    omega_des_.setZero();

    RCLCPP_INFO(
      get_node()->get_logger(),
      "CartesianRobustInvDynController holding initial TCP pose.");
  }

  tau_.setZero();
  tau_task_.setZero();
  if (!writeCommandInterfaces()) {
    return controller_interface::CallbackReturn::ERROR;
  }

  {
    std::lock_guard<std::mutex> lock(reference_mutex_);
    reference_pending_ = false;
    latest_trajectory_stamp_ns_ = 0;
    reference_accepting_ = true;
  }
  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn CartesianRobustInvDynController::on_deactivate(
  const rclcpp_lifecycle::State & previous_state)
{
  (void)previous_state;
  {
    std::lock_guard<std::mutex> lock(reference_mutex_);
    reference_accepting_ = false;
    reference_pending_ = false;
    latest_trajectory_stamp_ns_ = 0;
  }
  trajectory_active_ = false;
  // Best-effort zero effort in simulation. This is not a gravity-supporting stop.
  tau_.setZero();
  tau_task_.setZero();
  return writeCommandInterfaces() ? controller_interface::CallbackReturn::SUCCESS :
         controller_interface::CallbackReturn::ERROR;
}

controller_interface::return_type CartesianRobustInvDynController::update(
  const rclcpp::Time & time,
  const rclcpp::Duration &)
{
  // Never publish a newly successful command on a failed computation/write.
  const auto fault = [this](const char * reason) {
    RCLCPP_ERROR_THROTTLE(get_node()->get_logger(), *get_node()->get_clock(),
      1000, "RIDOSC update failed: %s; requesting zero effort (simulation only).", reason);
    tau_.setZero();
    tau_task_.setZero();
    if (!writeCommandInterfaces()) {
      RCLCPP_ERROR(get_node()->get_logger(), "RIDOSC fault: zero effort write failed.");
    }
    return controller_interface::return_type::ERROR;
  };

  try {
    applyPendingReference(time);
    if (!readStateInterfaces()) {
      return fault("invalid state");
    }
    if (!computeCartesianPoseKinematics()) {
      return fault("invalid TCP kinematics");
    }
    if (!computeCartesianInvDynCommand()) {
      return fault("invalid inverse dynamics");
    }
    if (!writeCommandInterfaces()) {
      return fault("effort write");
    }
    publishDesiredCartesianState();
    publishAppliedReference(time);
    publishCurrentCartesianState();
    publishCartesianErrorState();
    publishDebugState();
    publishFullDebugState();
  } catch (const std::exception & e) {
    return fault(e.what());
  }
  return controller_interface::return_type::OK;
}

void CartesianRobustInvDynController::desiredCartesianCallback(
  const geometry_msgs::msg::PoseStamped::SharedPtr msg)
{
  if (msg && !acceptDesiredCartesianState(*msg)) {
    RCLCPP_WARN_THROTTLE(get_node()->get_logger(), *get_node()->get_clock(),
      1000, "Rejected Cartesian pose command (frame/value or active trajectory).");
  }
}

bool CartesianRobustInvDynController::acceptDesiredCartesianState(
  const geometry_msgs::msg::PoseStamped & msg)
{
  if (msg.header.frame_id != fixed_frame_) {
    return false;
  }

  CartesianReference next;  // stationary reference: all derivatives are zero
  const auto & p = msg.pose.position;
  const auto & q = msg.pose.orientation;
  next.position << p.x, p.y, p.z;
  Eigen::Quaterniond rotation(q.w, q.x, q.y, q.z);
  const double norm = rotation.norm();
  if (!next.position.allFinite() || !rotation.coeffs().allFinite() ||
      !std::isfinite(norm) || norm < 1.e-9)
  {
    return false;
  }
  rotation.normalize();
  next.orientation = rotation.toRotationMatrix();
  return enqueueReference(next);
}

void CartesianRobustInvDynController::trajectoryCallback(
  const trajectory_msgs::msg::MultiDOFJointTrajectory::SharedPtr msg)
{
  const auto reject = [this]() {
    RCLCPP_WARN_THROTTLE(get_node()->get_logger(), *get_node()->get_clock(),
      1000, "Rejected Cartesian trajectory setpoint (shape/frame/time/value).");
  };
  if (!msg || msg->header.frame_id != fixed_frame_ ||
      msg->joint_names.size() != 1 || msg->joint_names[0] != "tcp" ||
      msg->points.size() != 1)
  {
    reject();
    return;
  }
  const auto & point = msg->points[0];
  if (point.transforms.size() != 1 || point.velocities.size() != 1 ||
      point.accelerations.size() != 1 || point.time_from_start.sec != 0 ||
      point.time_from_start.nanosec != 0)
  {
    reject();
    return;
  }
  const auto & tf = point.transforms[0];
  const auto & vel = point.velocities[0];
  const auto & acc = point.accelerations[0];
  CartesianReference next;
  next.position << tf.translation.x, tf.translation.y, tf.translation.z;
  next.velocity << vel.linear.x, vel.linear.y, vel.linear.z;
  next.omega << vel.angular.x, vel.angular.y, vel.angular.z;
  next.acceleration << acc.linear.x, acc.linear.y, acc.linear.z;
  next.angular_acceleration << acc.angular.x, acc.angular.y, acc.angular.z;

  Eigen::Quaterniond rotation(tf.rotation.w, tf.rotation.x,
    tf.rotation.y, tf.rotation.z);
  const double norm = rotation.norm();
  if (!next.position.allFinite() || !next.velocity.allFinite() ||
      !next.omega.allFinite() || !next.acceleration.allFinite() ||
      !next.angular_acceleration.allFinite() || !rotation.coeffs().allFinite() ||
      !std::isfinite(norm) || norm < 1.e-9 ||
      msg->header.stamp.sec < 0 || msg->header.stamp.nanosec >= 1000000000U)
  {
    reject();
    return;
  }
  rotation.normalize();
  next.orientation = rotation.toRotationMatrix();
  next.stamp_ns = static_cast<std::int64_t>(msg->header.stamp.sec) * 1000000000LL +
    msg->header.stamp.nanosec;
  next.trajectory = true;
  if (!enqueueReference(next)) {
    reject();
  }
}

bool CartesianRobustInvDynController::enqueueReference(
  const CartesianReference & reference)
{
  // Lock only in the non-update callback. The update thread never waits for it.
  std::lock_guard<std::mutex> lock(reference_mutex_);
  if (!reference_accepting_) {
    return false;
  }
  const auto now_ns = get_node()->now().nanoseconds();
  const auto timeout_ns = static_cast<std::int64_t>(reference_timeout_s_ * 1.e9);
  if (reference.trajectory) {
    if (reference.stamp_ns <= latest_trajectory_stamp_ns_ ||
        reference.stamp_ns > now_ns + 50000000LL ||
        now_ns - reference.stamp_ns > timeout_ns)
    {
      return false;
    }
    latest_trajectory_stamp_ns_ = reference.stamp_ns;
  } else if (latest_trajectory_stamp_ns_ > 0 &&
      now_ns - latest_trajectory_stamp_ns_ <= timeout_ns)
  {
    // Do not allow pose-only commands to interrupt a fresh trajectory stream.
    return false;
  }
  pending_reference_ = reference;
  reference_pending_ = true;
  return true;
}

void CartesianRobustInvDynController::applyPendingReference(
  const rclcpp::Time & time)
{
  const auto now_ns = time.nanoseconds();
  const auto timeout_ns = static_cast<std::int64_t>(reference_timeout_s_ * 1.e9);
  {
    std::unique_lock<std::mutex> lock(reference_mutex_, std::try_to_lock);
    if (lock.owns_lock() && reference_pending_) {
      const auto & r = pending_reference_;
      reference_pending_ = false;
      // Recheck age on consumption: a delayed pair must not move the target.
      if (!r.trajectory || (r.stamp_ns <= now_ns + 50000000LL &&
          now_ns - r.stamp_ns <= timeout_ns))
      {
        x_des_eig_ = r.position;
        R_des_ = r.orientation;
        xdot_des_eig_ = r.velocity;
        omega_des_ = r.omega;
        xddot_des_eig_ = r.acceleration;
        omega_dot_des_ = r.angular_acceleration;
        trajectory_active_ = r.trajectory;
        applied_trajectory_stamp_ns_ = r.stamp_ns;
      }
    }
  }
  if (trajectory_active_ &&
      (now_ns - applied_trajectory_stamp_ns_ > timeout_ns ||
       applied_trajectory_stamp_ns_ > now_ns + 50000000LL))
  {
    // Freeze the last applied pose and remove all feedforward. Not an E-stop.
    xdot_des_eig_.setZero();
    omega_des_.setZero();
    xddot_des_eig_.setZero();
    omega_dot_des_.setZero();
    trajectory_active_ = false;
    RCLCPP_WARN(get_node()->get_logger(),
      "Cartesian trajectory stream expired; holding last reference pose.");
  }
}

void CartesianRobustInvDynController::publishAppliedReference(
  const rclcpp::Time & time)
{
  // Limit additional telemetry to 50 Hz of controller time.
  const auto ns = time.nanoseconds();
  if (last_reference_echo_ns_ >= 0 && ns >= last_reference_echo_ns_ &&
      ns - last_reference_echo_ns_ < 20000000LL)
  {
    return;
  }
  last_reference_echo_ns_ = ns;
  auto & m = reference_echo_msg_;
  m.header.stamp = time;
  auto & pt = m.points[0];
  auto put = [](auto & out, const Eigen::Vector3d & v) {
    out.x = v.x(); out.y = v.y(); out.z = v.z();
  };
  put(pt.transforms[0].translation, x_des_eig_);
  Eigen::Quaterniond orientation(R_des_);
  pt.transforms[0].rotation.x = orientation.x();
  pt.transforms[0].rotation.y = orientation.y();
  pt.transforms[0].rotation.z = orientation.z();
  pt.transforms[0].rotation.w = orientation.w();
  put(pt.velocities[0].linear, xdot_des_eig_);
  put(pt.velocities[0].angular, omega_des_);
  put(pt.accelerations[0].linear, xddot_des_eig_);
  put(pt.accelerations[0].angular, omega_dot_des_);
  reference_echo_pub_->publish(m);
}


bool CartesianRobustInvDynController::readStateInterfaces()
{
  const auto n = joint_names_.size();

  if (state_interfaces_.size() != 2 * n ||
      q_.size() != static_cast<Eigen::Index>(n) || qdot_.size() != q_.size()) {
    return false;
  }

  for (size_t i = 0; i < n; ++i) {
    const auto q_opt = state_interfaces_[i].get_optional();
    const auto qdot_opt = state_interfaces_[n + i].get_optional();

    if (!q_opt.has_value() || !qdot_opt.has_value() ||
        !std::isfinite(q_opt.value()) || !std::isfinite(qdot_opt.value()) ||
        std::abs(q_opt.value()) > std::numeric_limits<float>::max() ||
        std::abs(qdot_opt.value()) > std::numeric_limits<float>::max()) {
      RCLCPP_ERROR_THROTTLE(
        get_node()->get_logger(),
        *get_node()->get_clock(),
        1000,
        "Failed to read state interfaces for joint '%s'.",
        joint_names_[i].c_str());

      return false;
    }

    q_(static_cast<Eigen::Index>(i)) = q_opt.value();
    qdot_(static_cast<Eigen::Index>(i)) = qdot_opt.value();
  }

  return true;
}

bool CartesianRobustInvDynController::computeCartesianPoseKinematics()
{
  return kinematics_adapter_.computeTcpPoseKinematics(
    q_, qdot_, x_, R_, xdot_, omega_, Jop_) &&
    Jop_.rows() == 6 && Jop_.cols() == q_.size() &&
    Jop_.allFinite() && x_.allFinite() && R_.allFinite() &&
    xdot_.allFinite() && omega_.allFinite();
}

bool CartesianRobustInvDynController::computeSquareJacobianConditioning()
{
  if (
    Jx_.rows() == 0 ||
    Jx_.cols() == 0 ||
    Jx_.rows() != Jx_.cols() || !Jx_.allFinite())
  {
    jacobian_condition_ = 1.0e12;
    singular_values_.resize(0);
    return false;
  }

  Eigen::JacobiSVD<Eigen::MatrixXd> svd(Jx_);
  singular_values_ = svd.singularValues();

  if (singular_values_.size() == 0 || !singular_values_.allFinite()) {
    jacobian_condition_ = 1.0e12;
    return false;
  }

  const double sigma_max = singular_values_(0);
  const double sigma_min = singular_values_(singular_values_.size() - 1);

  if (sigma_min <= 1.0e-12) {
    jacobian_condition_ = std::numeric_limits<double>::infinity();
  } else {
    jacobian_condition_ = sigma_max / sigma_min;
  }

  return true;
}

bool CartesianRobustInvDynController::computeCartesianInvDynCommand()
{
  const auto n = joint_names_.size();

  if (n == 0) {
    RCLCPP_ERROR_THROTTLE(
      get_node()->get_logger(),
      *get_node()->get_clock(),
      1000,
      "No joints configured.");
    return false;
  }

  if (!dynamics_adapter_.computeNonredundantOperationalDynamics(
      q_,
      qdot_,
      Mx_,
      Cx_,
      Gx_,
      Jx_,
      dJx_))
  {
    RCLCPP_ERROR_THROTTLE(
      get_node()->get_logger(),
      *get_node()->get_clock(),
      1000,
      "Failed to compute nonredundant operational-space dynamics.");
    return false;
  }

  if (
    Mx_.rows() != static_cast<Eigen::Index>(n) ||
    Mx_.cols() != static_cast<Eigen::Index>(n) ||
    Cx_.size() != static_cast<Eigen::Index>(n) ||
    Gx_.size() != static_cast<Eigen::Index>(n) ||
    Jx_.rows() != static_cast<Eigen::Index>(n) ||
    Jx_.cols() != static_cast<Eigen::Index>(n) ||
    dJx_.rows() != static_cast<Eigen::Index>(n) ||
    dJx_.cols() != static_cast<Eigen::Index>(n) ||
    !Mx_.allFinite() || !Cx_.allFinite() || !Gx_.allFinite() ||
    !Jx_.allFinite() || !dJx_.allFinite())
  {
    RCLCPP_ERROR_THROTTLE(
      get_node()->get_logger(),
      *get_node()->get_clock(),
      1000,
      "Invalid operational dynamics dimensions.");
    return false;
  }

  if (!computeSquareJacobianConditioning()) {
    return false;
  }
  // Two independent adapter contexts must represent the same selected task.
  // Allow the float precision used by the shared core.
  const double j_scale = std::max(1.0, Jx_.cwiseAbs().maxCoeff());
  if ((Jx_ - Jop_.topRows(static_cast<Eigen::Index>(n))).cwiseAbs().maxCoeff() >
      1.0e-4 * j_scale) {
    RCLCPP_ERROR_THROTTLE(get_node()->get_logger(), *get_node()->get_clock(),
      1000, "RIDOSC kinematics/dynamics Jacobian mismatch.");
    return false;
  }
  computeJacobianColumnNorms();

  x_error_ = x_des_eig_ - x_;
  xdot_error_ = xdot_des_eig_ - xdot_;

  orientation_error_ = computeOrientationError(R_des_, R_);
  omega_error_ = omega_des_ - omega_;

  operational_error_.setZero();
  operational_velocity_error_.setZero();
  operational_acceleration_ref_.setZero();

  /*
   * Nonredundant task vector convention:
   *
   * DOF >= 1: x
   * DOF >= 2: y
   * DOF >= 3: z
   * DOF >= 4: orientation x
   * DOF >= 5: orientation y
   * DOF >= 6: orientation z
   *
   * This matches extactSquareOperationalJacobian(), which uses
   * Jop_full.topRows(dof).
   */

  if (n >= 1) {
    operational_error_(0) = x_error_(0);
    operational_velocity_error_(0) = xdot_error_(0);
  }

  if (n >= 2) {
    operational_error_(1) = x_error_(1);
    operational_velocity_error_(1) = xdot_error_(1);
  }

  if (n >= 3) {
    operational_error_(2) = x_error_(2);
    operational_velocity_error_(2) = xdot_error_(2);
  }

  if (n >= 4) {
    operational_error_(3) = orientation_error_(0);
    operational_velocity_error_(3) = omega_error_(0);
  }

  if (n >= 5) {
    operational_error_(4) = orientation_error_(1);
    operational_velocity_error_(4) = omega_error_(1);
  }

  if (n >= 6) {
    operational_error_(5) = orientation_error_(2);
    operational_velocity_error_(5) = omega_error_(2);
  }

  for (std::size_t i = 0; i < n; ++i) {
    double kp = 0.0;
    double kd = 0.0;

    if (i < 3) {
      kp = kp_position_[i];
      kd = kd_position_[i];
    } else {
      const std::size_t oi = i - 3;
      kp = kp_orientation_[oi];
      kd = kd_orientation_[oi];
    }

    const double ff_i = i < 3 ? xddot_des_eig_(i) : omega_dot_des_(i - 3);
    operational_acceleration_ref_(static_cast<Eigen::Index>(i)) =
      ff_i + task_acceleration_scale_ *
      (
        kp * operational_error_(static_cast<Eigen::Index>(i)) +
        kd * operational_velocity_error_(static_cast<Eigen::Index>(i))
      );
  }

  /*
   * Singularity protection:
   * keep position active, reduce orientation task near singularity.
   */
  if (orientation_condition_scaling_ && n > 3) {
    double orientation_scale = 1.0;

    if (jacobian_condition_ >= condition_hard_limit_) {
      orientation_scale = 0.0;
    } else if (jacobian_condition_ > condition_soft_limit_) {
      orientation_scale =
        (condition_hard_limit_ - jacobian_condition_) /
        (condition_hard_limit_ - condition_soft_limit_);
    }

    orientation_scale = std::clamp(orientation_scale, 0.0, 1.0);

    for (std::size_t i = 3; i < n; ++i) {
      operational_acceleration_ref_(static_cast<Eigen::Index>(i)) *=
        orientation_scale;
    }
  }

  /*
   * Cartesian robust inverse dynamics:
   *
   *    s = edot + lambda * e
   *    F_nominal = Mx * ar + Cx + Gx
   *    F_robust = K1 * s + K2 * tanh(kappa * s)
   *    F_total = F_nominal + F_robust
   *    tau = Jxᵀ * F_total
   * 
   */
    sliding_variable_ =
    operational_velocity_error_ +
    lambda_.cwiseProduct(operational_error_);

    nominal_wrench_ =
    Mx_ * operational_acceleration_ref_ + Cx_ + Gx_;

    robust_wrench_.resize(operational_wrench_.size());
    robust_wrench_.setZero();

    for (Eigen::Index i = 0; i < operational_wrench_.size(); ++i) {
    const double s_i = sliding_variable_(i);

    robust_wrench_(i) =
        k1_(i) * s_i +
        k2_(i) * std::tanh(tanh_kappa_ * s_i);
    }

    operational_wrench_ =
    nominal_wrench_ + robust_wrench_;

    if (!operational_wrench_.allFinite()) {
      return false;
    }
    wrench_cmd_ = operational_wrench_;
    tau_ = Jx_.transpose() * operational_wrench_;
    if (!tau_.allFinite()) {
      return false;
    }
    // Same telemetry definitions as RIDOSC*; neither is added again to tau_.
    tau_task_ = tau_;
    gravity_ = Jx_.transpose() * Gx_;
    if (!gravity_.allFinite() || joint_effort_limits_.size() != tau_.size() ||
        joint_velocity_limits_.size() != tau_.size()) {
      return false;
    }

    // Velocity limiter
    applyVelocityLimitTorqueFilter(qdot_, tau_);
    if (!tau_.allFinite()) {
      return false;
    }

    // Effort clamp: report only saturated joints.
    std::ostringstream clamp_oss;
    bool any_clamped = false;
    for (Eigen::Index i = 0; i < tau_.size(); ++i) {
      const double raw = tau_(i);
      const double limit_i =
        joint_effort_limits_.size() == tau_.size() ? joint_effort_limits_(i) : effort_limit_;
      tau_(i) = std::clamp(raw, -limit_i, limit_i);
      if (tau_(i) != raw) {
        any_clamped = true;
        clamp_oss << "[" << joint_names_[static_cast<std::size_t>(i)]
                  << " raw=" << raw << " clamped=" << tau_(i)
                  << " limit=" << limit_i << "] ";
      }
    }
    if (any_clamped) {
      RCLCPP_WARN_THROTTLE(get_node()->get_logger(), *get_node()->get_clock(),
        1000, "EFFORT CLAMP SUMMARY: %s", clamp_oss.str().c_str());
    }

  /*
   * Keep old force/moment debug topics compatible.
   */
  force_cmd_.setZero();
  moment_cmd_.setZero();

  const Eigen::Index force_size =
    std::min<Eigen::Index>(3, operational_wrench_.size());

  for (Eigen::Index i = 0; i < force_size; ++i) {
    force_cmd_(i) = operational_wrench_(i);
  }

  if (operational_wrench_.size() > 3) {
    const Eigen::Index moment_size =
      std::min<Eigen::Index>(3, operational_wrench_.size() - 3);

    for (Eigen::Index i = 0; i < moment_size; ++i) {
      moment_cmd_(i) = operational_wrench_(3 + i);
    }
  }

  q_error_debug_.setZero();
  qdot_error_debug_.setZero();

  return true;
}

void CartesianRobustInvDynController::computeJacobianConditioning()
{
  jacobian_condition_ = 0.0;
  singular_values_.setZero();

  if (Jop_.rows() != 6 || Jop_.cols() == 0) {
    return;
  }

  Eigen::JacobiSVD<Eigen::MatrixXd> svd(Jop_);
  const Eigen::VectorXd sigma = svd.singularValues();

  const Eigen::Index count =
    std::min<Eigen::Index>(sigma.size(), singular_values_.size());

  for (Eigen::Index i = 0; i < count; ++i) {
    singular_values_(i) = sigma(i);
  }

  if (sigma.size() == 0) {
    jacobian_condition_ = 0.0;
    return;
  }

  const double sigma_max = sigma(0);
  const double sigma_min = sigma(sigma.size() - 1);

  const double eps = 1e-8;

  if (std::abs(sigma_min) < eps) {
    jacobian_condition_ = 1.0e12;
  } else {
    jacobian_condition_ = sigma_max / sigma_min;
  }
}

void CartesianRobustInvDynController::computeJacobianColumnNorms()
{
  jacobian_column_norms_.setZero();

  if (Jop_.rows() != 6) {
    return;
  }

  const Eigen::Index n_cols = Jop_.cols();

  if (jacobian_column_norms_.size() != n_cols) {
    jacobian_column_norms_.resize(n_cols);
    jacobian_column_norms_.setZero();
  }

  for (Eigen::Index j = 0; j < n_cols; ++j) {
    jacobian_column_norms_(j) = Jop_.col(j).norm();
  }
}

void CartesianRobustInvDynController::publishDesiredCartesianState()
{
  if (!publish_desired_state_ || !desired_cartesian_pub_) {
    return;
  }

  fillPoseStamped(
    desired_cartesian_msg_,
    fixed_frame_,
    get_node()->now(),
    x_des_eig_,
    R_des_);

  desired_cartesian_pub_->publish(desired_cartesian_msg_);
}

void CartesianRobustInvDynController::publishCurrentCartesianState()
{
  if (!publish_current_state_ || !current_cartesian_pub_) {
    return;
  }

  fillPoseStamped(
    current_cartesian_msg_,
    fixed_frame_,
    get_node()->now(),
    x_,
    R_);

  current_cartesian_pub_->publish(current_cartesian_msg_);
}

void CartesianRobustInvDynController::publishCartesianErrorState()
{
  if (!publish_error_state_) {
    return;
  }

  const auto now = get_node()->now();

  if (position_error_pub_) {
    position_error_msg_.header.stamp = now;
    position_error_msg_.header.frame_id = fixed_frame_;

    position_error_msg_.vector.x = x_error_(0);
    position_error_msg_.vector.y = x_error_(1);
    position_error_msg_.vector.z = x_error_(2);

    position_error_pub_->publish(position_error_msg_);
  }

  if (orientation_error_pub_) {
    orientation_error_msg_.header.stamp = now;
    orientation_error_msg_.header.frame_id = fixed_frame_;

    orientation_error_msg_.vector.x = orientation_error_(0);
    orientation_error_msg_.vector.y = orientation_error_(1);
    orientation_error_msg_.vector.z = orientation_error_(2);

    orientation_error_pub_->publish(orientation_error_msg_);
  }
}

void CartesianRobustInvDynController::publishDebugState()
{
  if (!publish_error_state_) {
    return;
  }

  if (error_state_pub_) {
    fill_joint_error_state_msg(
      error_state_msg_,
      joint_names_,
      q_error_debug_,
      qdot_error_debug_,
      tau_);

    error_state_pub_->publish(error_state_msg_);
  }

  publish_scalar_error_topics(
    q_error_pubs_,
    q_error_msgs_,
    q_error_debug_);
}

void CartesianRobustInvDynController::publishFullDebugState()
{
  if (!publish_full_debug_state_) {
    return;
  }

  const auto now = get_node()->now();

  const auto publish_task_debug = [&](auto & pub, auto & msg, const Eigen::VectorXd & value) {
    if (!pub) return;
    msg.header.stamp = now;
    for (Eigen::Index i = 0; i < value.size(); ++i) {
      msg.effort[static_cast<std::size_t>(i)] = value(i);
    }
    pub->publish(msg);
  };
  publish_task_debug(sliding_variable_pub_, sliding_variable_msg_, sliding_variable_);
  publish_task_debug(nominal_wrench_pub_, nominal_wrench_msg_, nominal_wrench_);
  publish_task_debug(robust_wrench_pub_, robust_wrench_msg_, robust_wrench_);

  if (task_force_pub_) {
    task_force_msg_.header.stamp = now;
    task_force_msg_.header.frame_id = fixed_frame_;
    task_force_msg_.vector.x = force_cmd_(0);
    task_force_msg_.vector.y = force_cmd_(1);
    task_force_msg_.vector.z = force_cmd_(2);
    task_force_pub_->publish(task_force_msg_);
  }

  if (task_moment_pub_) {
    task_moment_msg_.header.stamp = now;
    task_moment_msg_.header.frame_id = fixed_frame_;
    task_moment_msg_.vector.x = moment_cmd_(0);
    task_moment_msg_.vector.y = moment_cmd_(1);
    task_moment_msg_.vector.z = moment_cmd_(2);
    task_moment_pub_->publish(task_moment_msg_);
  }

  const auto n = static_cast<Eigen::Index>(joint_names_.size());
  const Eigen::VectorXd zero_n = Eigen::VectorXd::Zero(n);

  if (task_torque_pub_) {
    fill_joint_state_msg(
      task_torque_msg_,
      joint_names_,
      zero_n,
      zero_n,
      tau_task_);

    task_torque_msg_.header.stamp = now;
    task_torque_pub_->publish(task_torque_msg_);
  }

  if (gravity_torque_pub_) {
    fill_joint_state_msg(
      gravity_torque_msg_,
      joint_names_,
      zero_n,
      zero_n,
      gravity_);

    gravity_torque_msg_.header.stamp = now;
    gravity_torque_pub_->publish(gravity_torque_msg_);
  }

  if (commanded_torque_pub_) {
    fill_joint_state_msg(
      commanded_torque_msg_,
      joint_names_,
      zero_n,
      zero_n,
      tau_);

    commanded_torque_msg_.header.stamp = now;
    commanded_torque_pub_->publish(commanded_torque_msg_);
  }

  if (jacobian_condition_pub_) {
    jacobian_condition_msg_.data = jacobian_condition_;
    jacobian_condition_pub_->publish(jacobian_condition_msg_);
  }

  if (jacobian_singular_values_pub_) {
    jacobian_singular_values_msg_.header.stamp = now;
    jacobian_singular_values_msg_.header.frame_id = fixed_frame_;

    jacobian_singular_values_msg_.position.resize(
      static_cast<size_t>(singular_values_.size()), 0.0);

    jacobian_singular_values_msg_.velocity.resize(
      static_cast<size_t>(singular_values_.size()), 0.0);

    jacobian_singular_values_msg_.effort.resize(
      static_cast<size_t>(singular_values_.size()), 0.0);

    for (Eigen::Index i = 0; i < singular_values_.size(); ++i) {
      jacobian_singular_values_msg_.position[static_cast<size_t>(i)] =
        singular_values_(i);
    }

    jacobian_singular_values_pub_->publish(jacobian_singular_values_msg_);
  }

  if (jacobian_column_norms_pub_) {
    fill_joint_state_msg(
      jacobian_column_norms_msg_,
      joint_names_,
      jacobian_column_norms_,
      zero_n,
      tau_task_);

    jacobian_column_norms_msg_.header.stamp = now;
    jacobian_column_norms_pub_->publish(jacobian_column_norms_msg_);
  }
}

bool CartesianRobustInvDynController::writeCommandInterfaces()
{
  if (command_interfaces_.size() != joint_names_.size() ||
      tau_.size() != static_cast<Eigen::Index>(joint_names_.size()) || !tau_.allFinite()) {
    return false;
  }
  // Names/order were checked during activation. Try all writes even when one fails.
  bool ok = true;
  for (std::size_t i = 0; i < joint_names_.size(); ++i) {
    if (!command_interfaces_[i].set_value(tau_(static_cast<Eigen::Index>(i)))) {
      ok = false;
      RCLCPP_ERROR_THROTTLE(get_node()->get_logger(), *get_node()->get_clock(),
        1000, "RIDOSC effort write failed for %s", joint_names_[i].c_str());
    }
  }
  return ok;
}

bool CartesianRobustInvDynController::expandVector3(
  const std::vector<double> & input,
  Eigen::Vector3d & output,
  const std::string & field_name)
{
  if (input.empty()) {
    output.setZero();
    return true;
  }

  if (input.size() != 3) {
    std::cerr << "[CartesianRobustInvDynController] Parameter '"
              << field_name
              << "' must be empty or size 3. Got "
              << input.size()
              << "\n";
    return false;
  }

  output(0) = input[0];
  output(1) = input[1];
  output(2) = input[2];

  return output.allFinite();
}

bool CartesianRobustInvDynController::quaternionVectorToRotation(
  const std::vector<double> & input,
  Eigen::Matrix3d & output,
  const std::string & field_name)
{
  if (input.empty()) {
    output.setIdentity();
    return true;
  }

  if (input.size() != 4) {
    std::cerr << "[CartesianRobustInvDynController] Parameter '"
              << field_name
              << "' must be empty or size 4 [x,y,z,w]. Got "
              << input.size()
              << "\n";
    return false;
  }

  Eigen::Quaterniond q(
    input[3],
    input[0],
    input[1],
    input[2]);

  if (!q.coeffs().allFinite() || !std::isfinite(q.norm()) || q.norm() < 1e-9) {
    std::cerr << "[CartesianRobustInvDynController] Parameter '"
              << field_name
              << "' has invalid near-zero quaternion.\n";
    return false;
  }

  q.normalize();
  output = q.toRotationMatrix();

  return true;
}

Eigen::Quaterniond CartesianRobustInvDynController::rotationToQuaternion(
  const Eigen::Matrix3d & R)
{
  Eigen::Quaterniond q(R);
  q.normalize();
  return q;
}

Eigen::Vector3d CartesianRobustInvDynController::computeOrientationError(
  const Eigen::Matrix3d & R_des,
  const Eigen::Matrix3d & R)
{
  const Eigen::Matrix3d skew_error =
    0.5 * (R_des * R.transpose() - R * R_des.transpose());

  Eigen::Vector3d e;
  e(0) = skew_error(2, 1);
  e(1) = skew_error(0, 2);
  e(2) = skew_error(1, 0);

  return e;
}

void CartesianRobustInvDynController::fillPoseStamped(
  geometry_msgs::msg::PoseStamped & msg,
  const std::string & frame_id,
  const rclcpp::Time & stamp,
  const Eigen::Vector3d & position,
  const Eigen::Matrix3d & orientation)
{
  msg.header.stamp = stamp;
  msg.header.frame_id = frame_id;

  msg.pose.position.x = position(0);
  msg.pose.position.y = position(1);
  msg.pose.position.z = position(2);

  const Eigen::Quaterniond q =
    rotationToQuaternion(orientation);

  msg.pose.orientation.x = q.x();
  msg.pose.orientation.y = q.y();
  msg.pose.orientation.z = q.z();
  msg.pose.orientation.w = q.w();
}

void CartesianRobustInvDynController::applyVelocityLimitTorqueFilter(
  const Eigen::VectorXd & qdot,
  Eigen::VectorXd & tau)
{
  if (!enforce_velocity_limits_) {
    return;
  }

  if (qdot.size() != tau.size() ||
      joint_velocity_limits_.size() != tau.size())
  {
    RCLCPP_WARN_THROTTLE(
      get_node()->get_logger(),
      *get_node()->get_clock(),
      1000,
      "Velocity-limit filter skipped because vector sizes are inconsistent.");
    return;
  }

  for (Eigen::Index i = 0; i < tau.size(); ++i) {
    const double v_limit = joint_velocity_limits_(i);

    if (v_limit <= 0.0) {
      continue;
    }

    const double margin =
      std::min(velocity_soft_margin_, 0.5 * v_limit);

    const double v_soft = v_limit - margin;
    const double v = qdot(i);
    const double abs_v = std::abs(v);

    if (abs_v <= v_soft) {
      continue;
    }

    const double direction = (v >= 0.0) ? 1.0 : -1.0;

    const double ratio =
      std::clamp((v_limit - abs_v) / margin, 0.0, 1.0);

    // If torque pushes further into the velocity limit, smoothly reduce it.
    if (tau(i) * direction > 0.0) {
      tau(i) *= ratio;
    }

    // Add braking torque once inside the soft-limit region.
    const double overspeed_soft = abs_v - v_soft;
    tau(i) -= velocity_brake_gain_ * overspeed_soft * direction;
  }
}

}  // namespace smm_controllers

PLUGINLIB_EXPORT_CLASS(
  smm_controllers::CartesianRobustInvDynController,
  controller_interface::ControllerInterface)
