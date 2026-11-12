#ifndef G1_LOCOMOTION__INFERENCE_HPP_
#define G1_LOCOMOTION__INFERENCE_HPP_

#include "rclcpp/rclcpp.hpp"

#include "geometry_msgs/msg/twist.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "std_msgs/msg/float64.hpp"

#include <onnxruntime_cxx_api.h>

#include <array>
#include <chrono>
#include <cstddef>
#include <memory>
#include <string>
#include <unordered_map>
#include <vector>

namespace g1_locomotion
{

class Inference : public rclcpp::Node
{
public:
    Inference();

private:
    // Configuración compartida obtenida de robot.yaml.
    struct RobotConfig
    {
        std::string default_policy;
        std::chrono::milliseconds sensor_timeout{200};

        std::unordered_map<std::string, float> default_positions;
        std::unordered_map<std::string, float> action_scales;
    };

    // Configuración obtenida del YAML de la política predeterminada.
    struct PolicyConfig
    {
        std::string name;
        std::string model_path;
        double frequency_hz{50.0};

        std::string input_name{"obs"};
        std::string output_name{"actions"};

        std::vector<std::string> controlled_joints;
        std::vector<std::string> observed_joints;
        std::vector<std::string> observation_order;

        std::size_t observation_size{0};
    };

    // Modelo y buffers de la única política ejecutada.
    struct PolicyRuntime
    {
        std::unique_ptr<Ort::Session> session;

        std::vector<float> observation;
        std::vector<float> previous_actions;
        std::vector<float> actions;

        std::vector<double> position_targets;
    };

    struct JointMeasurement
    {
        double position{0.0};
        double velocity{0.0};
        bool valid{false};

        std::chrono::steady_clock::time_point last_update{};
    };

    struct ImuMeasurement
    {
        std::array<float, 3> angular_velocity{};
        std::array<float, 3> projected_gravity{};

        bool angular_velocity_valid{false};
        bool projected_gravity_valid{false};

        std::chrono::steady_clock::time_point
            angular_velocity_updated_at{};

        std::chrono::steady_clock::time_point
            projected_gravity_updated_at{};
    };

    struct BaseVelocityMeasurement
    {
        std::array<float, 3> linear_velocity{};
        bool valid{false};

        std::chrono::steady_clock::time_point last_update{};
    };

    // Carga y validación de la configuración.
    void load_robot_config();

    PolicyConfig load_policy_config(const std::string& yaml_path);

    void load_default_policy();

    void validate_policy_joints(const PolicyConfig& policy) const;

    void validate_observation_order(const PolicyConfig& policy) const;

    std::size_t calculate_observation_size(
        const PolicyConfig& policy) const;

    void load_policy_model();

    // Preparación y ejecución de la inferencia.
    void create_joint_publishers();
    bool observations_ready() const;
    void build_observation();
    void compute_actions();
    void prepare_joint_targets();
    void publish_joint_targets();
    void inference_cycle();

    // Callbacks de los sensores y del comando de velocidad.
    void twist_callback(
        const geometry_msgs::msg::Twist::ConstSharedPtr msg);

    void imu_callback(
        const sensor_msgs::msg::Imu::ConstSharedPtr msg);

    void joint_state_callback(
        const sensor_msgs::msg::JointState::ConstSharedPtr msg);

    void odometry_callback(
        const nav_msgs::msg::Odometry::ConstSharedPtr msg);

    RobotConfig robot_config_;
    PolicyConfig policy_config_;

    std::unordered_map<std::string, JointMeasurement>
        joint_measurements_;

    ImuMeasurement imu_measurement_;
    BaseVelocityMeasurement base_velocity_measurement_;

    std::array<float, 3> velocity_command_{};

    // El entorno debe sobrevivir a la sesión ONNX.
    Ort::Env ort_env_{ORT_LOGGING_LEVEL_WARNING, "g1_locomotion"};
    Ort::SessionOptions session_options_;

    PolicyRuntime policy_runtime_;

    std::unordered_map<
        std::string,
        rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr>
        joint_publishers_;

    rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr
        twist_sub_;

    rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr
        imu_sub_;

    rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr
        joint_state_sub_;

    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr
        odometry_sub_;

    rclcpp::TimerBase::SharedPtr inference_timer_;
};

}  // namespace g1_locomotion

#endif  // G1_LOCOMOTION__INFERENCE_HPP_