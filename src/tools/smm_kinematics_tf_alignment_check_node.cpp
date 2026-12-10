#include <algorithm>
#include <cmath>
#include <memory>
#include <string>
#include <unordered_map>
#include <vector>

#include <Eigen/Dense>
#include <Eigen/Geometry>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>

#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <tf2/exceptions.h>

#include <yaml-cpp/yaml.h>

#include "smm_controllers/core/smm_kinematics_adapter.hpp"

/*
 * smm_kinematics_tf_alignment_check_node
 * -------------------------------------
 *
 * Purpose
 * -------
 * This diagnostic node verifies that the ROS TF tree produced by
 * robot_state_publisher is numerically aligned with the custom SMM
 * screw-theory kinematics used by the controllers.
 *
 * This check is required before using TF to transform external force-sensor
 * measurements into the controller spatial frame.
 *
 *
 * Background
 * ----------
 * The SMM controllers compute task-space quantities using the custom
 * kinematics/dynamics stack:
 *
 *   q -> custom forward kinematics -> T_custom(base/spatial -> tcp)
 *
 * The robot visualization and sensor frames are published by
 * robot_state_publisher from the generated URDF/Xacro:
 *
 *   /joint_states + robot_description -> TF tree
 *
 * For interaction control, the robust impedance controller expects the
 * external wrench input to be expressed in the same spatial frame used by
 * the operational Jacobian Jop:
 *
 *   W_ext_tcp_spatial
 *
 * In the current simulation, this spatial frame is the ROS TF frame "world".
 * This was verified experimentally by comparing:
 *
 *   custom kinematics:        world/custom spatial base -> tcp
 *   robot_state_publisher:    world -> tcp
 *
 * and also:
 *
 *   custom kinematics + fixed TF:  world/custom spatial base -> force_sensor_meas_frame
 *   robot_state_publisher TF:      world -> force_sensor_meas_frame
 *
 *
 * What this node compares
 * -----------------------
 * The node subscribes to /joint_states and computes:
 *
 *   1. T_custom_base_tcp
 *      using SmmKinematicsAdapter::computeTcpPoseKinematics().
 *
 *   2. T_tf_base_tcp
 *      using robot_state_publisher TF.
 *
 *   3. T_tf_tcp_sensor
 *      using robot_state_publisher TF for the fixed relation:
 *
 *          tcp -> force_sensor_meas_frame
 *
 *   4. T_custom_base_sensor
 *      by composition:
 *
 *          T_custom_base_sensor = T_custom_base_tcp * T_tf_tcp_sensor
 *
 *   5. T_tf_base_sensor
 *      directly from robot_state_publisher:
 *
 *          base/world -> force_sensor_meas_frame
 *
 * Then it prints:
 *
 *   - TCP position error
 *   - TCP orientation error
 *   - sensor-frame position error
 *   - sensor-frame orientation error
 *
 *
 * Acceptance criteria
 * -------------------
 * In simulation, expected errors are approximately zero if the generated
 * URDF/Xacro and the custom kinematic YAML description are consistent.
 *
 * Practical acceptance thresholds:
 *
 *   position error    < 1-2 mm
 *   orientation error < 0.005-0.010 rad
 *
 * During the current validation, both TCP and force_sensor_meas_frame
 * comparisons produced:
 *
 *   position error    = 0.000000 m
 *   orientation error = 0.000000 rad
 *
 * Therefore, for the current SMM model, robot_state_publisher TF and the
 * custom screw-theory spatial kinematics are aligned.
 *
 *
 * Consequence for force transformation
 * ------------------------------------
 * Since the custom kinematics and TF are aligned, the force-sensor transform
 * node may safely use robot_state_publisher TF to rotate the raw K3D40 force
 * vector from:
 *
 *   force_sensor_meas_frame
 *
 * to:
 *
 *   world
 *
 * and publish the controller-ready external wrench on:
 *
 *   /smm_cartesian_controller/external_wrench
 *
 * This is valid because the controller's operational Jacobian Jop uses the
 * same spatial/world orientation convention.
 *
 *
 * Important limitation
 * --------------------
 * This diagnostic verifies only software frame consistency:
 *
 *   custom kinematics frame == robot_state_publisher TF frame
 *
 * It does NOT verify the real physical K3D40 sensor electrical axis mapping.
 * For the real robot, the sensor must still be calibrated experimentally:
 *
 *   push along known +sensor X -> verify measured Fx sign
 *   push along known +sensor Y -> verify measured Fy sign
 *   push along known +sensor Z -> verify measured Fz sign
 *
 * If the real sensor axes are permuted or sign-flipped, the transform node
 * should include a calibration matrix:
 *
 *   F_sensor_corrected = C_sensor * F_raw
 *
 * For now, C_sensor is assumed to be identity, with an optional scalar
 * force_sign parameter for quick sign reversal.
 */

namespace smm_controllers
{

class SmmKinematicsTfAlignmentCheckNode : public rclcpp::Node
{
public:
  SmmKinematicsTfAlignmentCheckNode()
  : Node("smm_kinematics_tf_alignment_check_node"),
    tf_buffer_(this->get_clock()),
    tf_listener_(tf_buffer_)
  {
    yaml_base_dir_ = declare_parameter<std::string>(
      "yaml_base_dir",
      "/home/nikos/ros2_ws/src/smm_class_pkgs/smm_data/synthesis/yaml");

    joint_states_topic_ = declare_parameter<std::string>(
      "joint_states_topic",
      "/joint_states");

    base_frame_ = declare_parameter<std::string>(
      "base_frame",
      "world");

    tcp_frame_ = declare_parameter<std::string>(
      "tcp_frame",
      "tcp");

    sensor_frame_ = declare_parameter<std::string>(
      "sensor_frame",
      "force_sensor_meas_frame");

    print_period_ = declare_parameter<double>(
      "print_period",
      1.0);

    position_warn_threshold_ = declare_parameter<double>(
      "position_warn_threshold",
      0.002);  // 2 mm

    orientation_warn_threshold_ = declare_parameter<double>(
      "orientation_warn_threshold",
      0.01);  // rad, about 0.57 deg

    if (!kinematics_.initialize(yaml_base_dir_)) {
      throw std::runtime_error(
        "Failed to initialize SmmKinematicsAdapter from: " + yaml_base_dir_);
    }

    dof_ = static_cast<std::size_t>(kinematics_.dof());

    joint_names_ = loadActiveJointNames(yaml_base_dir_ + "/active_joint_names.yaml");

    if (joint_names_.size() != dof_) {
      throw std::runtime_error(
        "active_joint_names size does not match kinematics dof. names=" +
        std::to_string(joint_names_.size()) + ", dof=" + std::to_string(dof_));
    }

    q_.resize(static_cast<Eigen::Index>(dof_));
    qdot_.resize(static_cast<Eigen::Index>(dof_));
    q_.setZero();
    qdot_.setZero();

    joint_state_sub_ = create_subscription<sensor_msgs::msg::JointState>(
      joint_states_topic_,
      rclcpp::SystemDefaultsQoS(),
      std::bind(
        &SmmKinematicsTfAlignmentCheckNode::jointStateCallback,
        this,
        std::placeholders::_1));

    RCLCPP_INFO(get_logger(), "SMM kinematics / TF alignment checker started.");
    RCLCPP_INFO(get_logger(), "  yaml_base_dir:      %s", yaml_base_dir_.c_str());
    RCLCPP_INFO(get_logger(), "  joint_states_topic: %s", joint_states_topic_.c_str());
    RCLCPP_INFO(get_logger(), "  base_frame:         %s", base_frame_.c_str());
    RCLCPP_INFO(get_logger(), "  tcp_frame:          %s", tcp_frame_.c_str());
    RCLCPP_INFO(get_logger(), "  sensor_frame:       %s", sensor_frame_.c_str());
    RCLCPP_INFO(get_logger(), "  dof:                %zu", dof_);

    for (std::size_t i = 0; i < joint_names_.size(); ++i) {
      RCLCPP_INFO(
        get_logger(),
        "  joint[%zu]: %s",
        i,
        joint_names_[i].c_str());
    }
  }

private:
  static std::vector<std::string> loadActiveJointNames(const std::string & path)
  {
    YAML::Node root = YAML::LoadFile(path);

    YAML::Node names_node;

    if (root["active_joint_names"]) {
      names_node = root["active_joint_names"];
    } else if (root["joint_names"]) {
      names_node = root["joint_names"];
    } else if (root["names"]) {
      names_node = root["names"];
    } else if (root.IsSequence()) {
      names_node = root;
    } else {
      throw std::runtime_error(
        "Could not find active_joint_names, joint_names, names, or root sequence in " + path);
    }

    if (!names_node.IsSequence()) {
      throw std::runtime_error("Joint names YAML field is not a sequence in " + path);
    }

    std::vector<std::string> names;
    for (const auto & n : names_node) {
      names.push_back(n.as<std::string>());
    }

    return names;
  }

  static Eigen::Isometry3d transformMsgToEigen(
    const geometry_msgs::msg::TransformStamped & tf_msg)
  {
    Eigen::Isometry3d T = Eigen::Isometry3d::Identity();

    T.translation() << tf_msg.transform.translation.x,
                       tf_msg.transform.translation.y,
                       tf_msg.transform.translation.z;

    Eigen::Quaterniond q(
      tf_msg.transform.rotation.w,
      tf_msg.transform.rotation.x,
      tf_msg.transform.rotation.y,
      tf_msg.transform.rotation.z);

    q.normalize();
    T.linear() = q.toRotationMatrix();

    return T;
  }

  static double rotationErrorAngle(
    const Eigen::Matrix3d & R_ref,
    const Eigen::Matrix3d & R_test)
  {
    Eigen::Matrix3d R_err = R_ref.transpose() * R_test;
    Eigen::AngleAxisd aa(R_err);
    return std::abs(aa.angle());
  }

  bool getJointVectorFromMsg(const sensor_msgs::msg::JointState::SharedPtr msg)
  {
    std::unordered_map<std::string, std::size_t> index_by_name;
    index_by_name.reserve(msg->name.size());

    for (std::size_t i = 0; i < msg->name.size(); ++i) {
      index_by_name[msg->name[i]] = i;
    }

    for (std::size_t i = 0; i < joint_names_.size(); ++i) {
      const auto it = index_by_name.find(joint_names_[i]);
      if (it == index_by_name.end()) {
        RCLCPP_WARN_THROTTLE(
          get_logger(),
          *get_clock(),
          2000,
          "Joint '%s' not found in %s",
          joint_names_[i].c_str(),
          joint_states_topic_.c_str());
        return false;
      }

      const std::size_t msg_idx = it->second;

      if (msg_idx >= msg->position.size()) {
        return false;
      }

      q_(static_cast<Eigen::Index>(i)) = msg->position[msg_idx];

      if (msg_idx < msg->velocity.size()) {
        qdot_(static_cast<Eigen::Index>(i)) = msg->velocity[msg_idx];
      } else {
        qdot_(static_cast<Eigen::Index>(i)) = 0.0;
      }
    }

    return true;
  }

  void jointStateCallback(const sensor_msgs::msg::JointState::SharedPtr msg)
  {
    if (!getJointVectorFromMsg(msg)) {
      return;
    }

    const rclcpp::Time now = get_clock()->now();

    if ((now - last_print_time_).seconds() < print_period_) {
      return;
    }

    last_print_time_ = now;

    Eigen::Vector3d x_custom;
    Eigen::Matrix3d R_custom;
    Eigen::Vector3d xdot_custom;
    Eigen::Vector3d omega_custom;
    Eigen::MatrixXd Jop_custom;

    kinematics_.computeTcpPoseKinematics(
      q_,
      qdot_,
      x_custom,
      R_custom,
      xdot_custom,
      omega_custom,
      Jop_custom);

    Eigen::Isometry3d T_custom_base_tcp = Eigen::Isometry3d::Identity();
    T_custom_base_tcp.translation() = x_custom;
    T_custom_base_tcp.linear() = R_custom;

    Eigen::Isometry3d T_tf_base_tcp;
    Eigen::Isometry3d T_tf_base_sensor;
    Eigen::Isometry3d T_tf_tcp_sensor;

    try {
      T_tf_base_tcp = transformMsgToEigen(
        tf_buffer_.lookupTransform(base_frame_, tcp_frame_, tf2::TimePointZero));

      T_tf_base_sensor = transformMsgToEigen(
        tf_buffer_.lookupTransform(base_frame_, sensor_frame_, tf2::TimePointZero));

      T_tf_tcp_sensor = transformMsgToEigen(
        tf_buffer_.lookupTransform(tcp_frame_, sensor_frame_, tf2::TimePointZero));
    } catch (const tf2::TransformException & ex) {
      RCLCPP_WARN_THROTTLE(
        get_logger(),
        *get_clock(),
        2000,
        "TF lookup failed: %s",
        ex.what());
      return;
    }

    const Eigen::Isometry3d T_custom_base_sensor =
      T_custom_base_tcp * T_tf_tcp_sensor;

    const double tcp_pos_err =
      (T_custom_base_tcp.translation() - T_tf_base_tcp.translation()).norm();

    const double tcp_rot_err =
      rotationErrorAngle(T_tf_base_tcp.linear(), T_custom_base_tcp.linear());

    const double sensor_pos_err =
      (T_custom_base_sensor.translation() - T_tf_base_sensor.translation()).norm();

    const double sensor_rot_err =
      rotationErrorAngle(T_tf_base_sensor.linear(), T_custom_base_sensor.linear());

    const bool tcp_ok =
      tcp_pos_err < position_warn_threshold_ &&
      tcp_rot_err < orientation_warn_threshold_;

    const bool sensor_ok =
      sensor_pos_err < position_warn_threshold_ &&
      sensor_rot_err < orientation_warn_threshold_;

    RCLCPP_INFO(
      get_logger(),
      "\n[alignment_check]\n"
      "  base_frame:   %s\n"
      "  tcp_frame:    %s\n"
      "  sensor_frame: %s\n"
      "\n"
      "  TCP:\n"
      "    custom pos: [%.6f, %.6f, %.6f]\n"
      "    tf pos:     [%.6f, %.6f, %.6f]\n"
      "    pos error:  %.6f m\n"
      "    rot error:  %.6f rad\n"
      "    status:     %s\n"
      "\n"
      "  SENSOR FRAME:\n"
      "    custom pos: [%.6f, %.6f, %.6f]\n"
      "    tf pos:     [%.6f, %.6f, %.6f]\n"
      "    pos error:  %.6f m\n"
      "    rot error:  %.6f rad\n"
      "    status:     %s",
      base_frame_.c_str(),
      tcp_frame_.c_str(),
      sensor_frame_.c_str(),
      x_custom.x(), x_custom.y(), x_custom.z(),
      T_tf_base_tcp.translation().x(),
      T_tf_base_tcp.translation().y(),
      T_tf_base_tcp.translation().z(),
      tcp_pos_err,
      tcp_rot_err,
      tcp_ok ? "OK" : "MISMATCH",
      T_custom_base_sensor.translation().x(),
      T_custom_base_sensor.translation().y(),
      T_custom_base_sensor.translation().z(),
      T_tf_base_sensor.translation().x(),
      T_tf_base_sensor.translation().y(),
      T_tf_base_sensor.translation().z(),
      sensor_pos_err,
      sensor_rot_err,
      sensor_ok ? "OK" : "MISMATCH");
  }

private:
  std::string yaml_base_dir_;
  std::string joint_states_topic_;
  std::string base_frame_;
  std::string tcp_frame_;
  std::string sensor_frame_;

  double print_period_{1.0};
  double position_warn_threshold_{0.002};
  double orientation_warn_threshold_{0.01};

  std::size_t dof_{0};

  std::vector<std::string> joint_names_;

  Eigen::VectorXd q_;
  Eigen::VectorXd qdot_;

  SmmKinematicsAdapter kinematics_;

  tf2_ros::Buffer tf_buffer_;
  tf2_ros::TransformListener tf_listener_;

  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joint_state_sub_;

  rclcpp::Time last_print_time_{0, 0, RCL_ROS_TIME};
};

}  // namespace smm_controllers


int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);

  try {
    auto node =
      std::make_shared<smm_controllers::SmmKinematicsTfAlignmentCheckNode>();

    rclcpp::spin(node);
  } catch (const std::exception & ex) {
    fprintf(stderr, "smm_kinematics_tf_alignment_check_node failed: %s\n", ex.what());
  }

  rclcpp::shutdown();
  return 0;
}