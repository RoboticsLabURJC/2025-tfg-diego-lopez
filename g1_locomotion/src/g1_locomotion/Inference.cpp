#include "g1_locomotion/Inference.hpp"

#include <yaml-cpp/yaml.h>

#include "ament_index_cpp/get_package_share_directory.hpp"

// Allow to use it bowth in jazzy and lyrical
#if __has_include(<tf2/LinearMath/Quaternion.hpp>)
#include <tf2/LinearMath/Quaternion.hpp>
#include <tf2/LinearMath/Matrix3x3.hpp>
#include <tf2/LinearMath/Vector3.hpp>
#else
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2/LinearMath/Vector3.h>
#endif

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <functional>
#include <limits>
#include <stdexcept>
#include <unordered_set>
#include <utility>

namespace g1_locomotion
{

namespace
{

// Comprobar que un valor puede utilizarse como float32.
bool is_float32(double value)
{
    return std::isfinite(value) &&
           std::abs(value) <= std::numeric_limits<float>::max();
}

}  // namespace

// -----------------------------------------------------------------------------
// Constructor
// -----------------------------------------------------------------------------

Inference::Inference()
    : Node("inference")
{
    load_robot_config();
    load_default_policy();
    load_policy_model();

    for (const auto& entry : robot_config_.default_positions) {
        joint_measurements_.try_emplace(entry.first);
    }

    create_joint_publishers();

    using std::placeholders::_1;

    const auto sensor_qos = rclcpp::QoS(1).best_effort();

    joint_state_sub_ =
        create_subscription<sensor_msgs::msg::JointState>(
            "/g1/joint_states",
            sensor_qos,
            std::bind(&Inference::joint_state_callback, this, _1));

    imu_sub_ =
        create_subscription<sensor_msgs::msg::Imu>(
            "/g1/imu/pelvis",
            sensor_qos,
            std::bind(&Inference::imu_callback, this, _1));

    odometry_sub_ =
        create_subscription<nav_msgs::msg::Odometry>(
            "/g1/pelvis/odometry",
            sensor_qos,
            std::bind(&Inference::odometry_callback, this, _1));

    twist_sub_ =
        create_subscription<geometry_msgs::msg::Twist>(
            "/cmd_vel",
            rclcpp::QoS(1).reliable().durability_volatile(),
            std::bind(&Inference::twist_callback, this, _1));

    const auto period = std::chrono::duration<double>(
        1.0 / policy_config_.frequency_hz);

    if (!std::isfinite(period.count()) ||
        period < std::chrono::nanoseconds(1) ||
        period >= std::chrono::nanoseconds::max())
    {
        throw std::runtime_error(
            "Policy frequency produces an unsupported timer period");
    }

    inference_timer_ = create_wall_timer(
        period,
        std::bind(&Inference::inference_cycle, this));

    RCLCPP_INFO(
        get_logger(),
        "Fixed policy '%s' initialized at %.2f Hz",
        policy_config_.name.c_str(),
        policy_config_.frequency_hz);
}

// -----------------------------------------------------------------------------
// Configuración del robot
// -----------------------------------------------------------------------------

void Inference::load_robot_config()
{
    namespace fs = std::filesystem;

    const fs::path config_path =
        fs::path(
            ament_index_cpp::get_package_share_directory("g1_locomotion"))
        / "config" / "robot.yaml";

    const YAML::Node config = YAML::LoadFile(config_path.string());

    if (!config.IsMap()) {
        throw std::runtime_error(
            "Robot configuration must be a map: " + config_path.string());
    }

    const YAML::Node robot = config["robot"];

    if (!robot.IsMap()) {
        throw std::runtime_error(
            "Missing or invalid 'robot' section: " + config_path.string());
    }

    RobotConfig loaded_config;

    loaded_config.default_policy =
        robot["default_policy"].as<std::string>();

    if (loaded_config.default_policy.empty()) {
        throw std::runtime_error(
            "Default policy name must not be empty");
    }

    if (robot["sensor_timeout_ms"].IsDefined()) {
        const int timeout_ms = robot["sensor_timeout_ms"].as<int>();

        if (timeout_ms <= 0) {
            throw std::runtime_error(
                "sensor_timeout_ms must be a positive integer");
        }

        loaded_config.sensor_timeout =
            std::chrono::milliseconds(timeout_ms);
    }

    const auto read_joint_map =
        [](const YAML::Node& section,
           const std::string& section_name,
           std::unordered_map<std::string, float>& destination)
        {
            if (!section.IsMap() || section.size() == 0) {
                throw std::runtime_error(
                    "Expected a non-empty map: " + section_name);
            }

            for (const auto& entry : section) {
                const std::string joint =
                    entry.first.as<std::string>();

                const float value = entry.second.as<float>();

                if (joint.empty() || !std::isfinite(value)) {
                    throw std::runtime_error(
                        "Invalid joint or value in " + section_name);
                }

                if (!destination.emplace(joint, value).second) {
                    throw std::runtime_error(
                        "Duplicate joint in " + section_name + ": " + joint);
                }
            }
        };

    read_joint_map(
        robot["default_positions"],
        "default_positions",
        loaded_config.default_positions);

    read_joint_map(
        robot["action_scales"],
        "action_scales",
        loaded_config.action_scales);

    if (loaded_config.default_positions.size() !=
        loaded_config.action_scales.size())
    {
        throw std::runtime_error(
            "Default positions and action scales must cover the same joints");
    }

    for (const auto& entry : loaded_config.default_positions) {
        if (loaded_config.action_scales.find(entry.first) ==
            loaded_config.action_scales.end())
        {
            throw std::runtime_error(
                "Missing action scale for joint: " + entry.first);
        }
    }

    robot_config_ = std::move(loaded_config);

    RCLCPP_INFO(
        get_logger(),
        "Loaded robot configuration for %zu joints",
        robot_config_.default_positions.size());
}

// -----------------------------------------------------------------------------
// Configuración de la política
// -----------------------------------------------------------------------------

Inference::PolicyConfig Inference::load_policy_config(
    const std::string& yaml_path)
{
    const YAML::Node config = YAML::LoadFile(yaml_path);

    if (!config.IsMap()) {
        throw std::runtime_error(
            "Policy configuration must be a map: " + yaml_path);
    }

    PolicyConfig policy;

    policy.name = config["name"].as<std::string>();
    policy.model_path = config["model"].as<std::string>();

    policy.controlled_joints =
        config["controlled_joints"].as<std::vector<std::string>>();

    policy.observation_order =
        config["observation_order"].as<std::vector<std::string>>();

    if (config["frequency_hz"].IsDefined()) {
        policy.frequency_hz = config["frequency_hz"].as<double>();
    }

    if (config["input_name"].IsDefined()) {
        policy.input_name = config["input_name"].as<std::string>();
    }

    if (config["output_name"].IsDefined()) {
        policy.output_name = config["output_name"].as<std::string>();
    }

    if (config["observed_joints"].IsDefined()) {
        policy.observed_joints =
            config["observed_joints"].as<std::vector<std::string>>();
    } else {
        policy.observed_joints = policy.controlled_joints;
    }

    if (policy.name.empty() ||
        policy.model_path.empty() ||
        policy.input_name.empty() ||
        policy.output_name.empty() ||
        policy.controlled_joints.empty() ||
        policy.observed_joints.empty() ||
        policy.observation_order.empty())
    {
        throw std::runtime_error(
            "Policy configuration contains empty fields: " + yaml_path);
    }

    if (!std::isfinite(policy.frequency_hz) ||
        policy.frequency_hz <= 0.0)
    {
        throw std::runtime_error(
            "Policy frequency must be finite and positive: " + yaml_path);
    }

    return policy;
}

void Inference::load_default_policy()
{
    namespace fs = std::filesystem;

    const fs::path package_path =
        ament_index_cpp::get_package_share_directory("g1_locomotion");

    const fs::path config_directory = package_path / "config";

    if (!fs::is_directory(config_directory)) {
        throw std::runtime_error(
            "Policy configuration directory not found: " +
            config_directory.string());
    }

    std::vector<fs::path> yaml_files;

    for (const auto& entry : fs::directory_iterator(config_directory)) {
        if (!entry.is_regular_file()) {
            continue;
        }

        const fs::path path = entry.path();
        const std::string extension = path.extension().string();

        if ((extension == ".yaml" || extension == ".yml") &&
            path.filename() != "robot.yaml")
        {
            yaml_files.push_back(path);
        }
    }

    std::sort(yaml_files.begin(), yaml_files.end());

    fs::path selected_path;

    // Localizar el YAML por su campo "name", no por el nombre del archivo.
    for (const auto& yaml_path : yaml_files) {
        const YAML::Node config =
            YAML::LoadFile(yaml_path.string());

        if (!config.IsMap()) {
            throw std::runtime_error(
                "Policy configuration must be a map: " +
                yaml_path.string());
        }

        const std::string name = config["name"].as<std::string>();

        if (name != robot_config_.default_policy) {
            continue;
        }

        if (!selected_path.empty()) {
            throw std::runtime_error(
                "Duplicate default policy name: " +
                robot_config_.default_policy);
        }

        selected_path = yaml_path;
    }

    if (selected_path.empty()) {
        throw std::runtime_error(
            "Default policy configuration not found: " +
            robot_config_.default_policy);
    }

    PolicyConfig policy = load_policy_config(selected_path.string());

    validate_policy_joints(policy);
    validate_observation_order(policy);

    policy.observation_size = calculate_observation_size(policy);

    // Resolver las rutas relativas desde el directorio share del paquete.
    fs::path model_path(policy.model_path);

    if (model_path.is_relative()) {
        model_path = package_path / model_path;
    }

    if (!fs::is_regular_file(model_path)) {
        throw std::runtime_error(
            "Policy model file not found: " + model_path.string());
    }

    policy.model_path = model_path.string();
    policy_config_ = std::move(policy);

    RCLCPP_INFO(
        get_logger(),
        "Loaded default policy configuration: '%s'",
        policy_config_.name.c_str());
}

void Inference::validate_policy_joints(
    const PolicyConfig& policy) const
{
    const auto validate_list =
        [this, &policy](
            const std::vector<std::string>& joints,
            const std::string& list_name,
            bool requires_action_scale)
        {
            std::unordered_set<std::string> seen;

            for (const auto& joint : joints) {
                if (!seen.insert(joint).second) {
                    throw std::runtime_error(
                        "Policy '" + policy.name +
                        "': duplicate joint in " + list_name + ": " + joint);
                }

                if (robot_config_.default_positions.find(joint) ==
                    robot_config_.default_positions.end())
                {
                    throw std::runtime_error(
                        "Policy '" + policy.name +
                        "': missing default position for joint: " + joint);
                }

                if (requires_action_scale &&
                    robot_config_.action_scales.find(joint) ==
                    robot_config_.action_scales.end())
                {
                    throw std::runtime_error(
                        "Policy '" + policy.name +
                        "': missing action scale for joint: " + joint);
                }
            }
        };

    validate_list(policy.observed_joints, "observed_joints", false);
    validate_list(policy.controlled_joints, "controlled_joints", true);
}

void Inference::validate_observation_order(
    const PolicyConfig& policy) const
{
    static const std::unordered_set<std::string> supported_blocks{
        "base_linear_velocity",
        "base_angular_velocity",
        "projected_gravity",
        "relative_joint_positions",
        "joint_velocities",
        "previous_actions",
        "velocity_command"
    };

    std::unordered_set<std::string> seen;

    for (const auto& block : policy.observation_order) {
        if (supported_blocks.find(block) == supported_blocks.end()) {
            throw std::runtime_error(
                "Policy '" + policy.name +
                "': unsupported observation block: " + block);
        }

        if (!seen.insert(block).second) {
            throw std::runtime_error(
                "Policy '" + policy.name +
                "': duplicate observation block: " + block);
        }
    }
}

std::size_t Inference::calculate_observation_size(
    const PolicyConfig& policy) const
{
    std::size_t size = 0;

    for (const auto& block : policy.observation_order) {
        if (block == "relative_joint_positions" ||
            block == "joint_velocities")
        {
            size += policy.observed_joints.size();
        }
        else if (block == "previous_actions") {
            size += policy.controlled_joints.size();
        }
        else if (block == "base_linear_velocity" ||
                 block == "base_angular_velocity" ||
                 block == "projected_gravity" ||
                 block == "velocity_command")
        {
            size += 3;
        }
        else {
            throw std::runtime_error(
                "Cannot calculate size for observation block: " + block);
        }
    }

    return size;
}

// -----------------------------------------------------------------------------
// Modelo ONNX y buffers
// -----------------------------------------------------------------------------

void Inference::load_policy_model()
{
    const auto& policy = policy_config_;

    session_options_.SetIntraOpNumThreads(1);

    session_options_.SetGraphOptimizationLevel(
        GraphOptimizationLevel::ORT_ENABLE_ALL);

    PolicyRuntime runtime;

    runtime.session = std::make_unique<Ort::Session>(
        ort_env_,
        policy.model_path.c_str(),
        session_options_);

    auto& session = *runtime.session;

    if (session.GetInputCount() != 1 ||
        session.GetOutputCount() != 1)
    {
        throw std::runtime_error(
            "Expected exactly one ONNX input and one output");
    }

    Ort::AllocatorWithDefaultOptions allocator;

    const auto input_name =
        session.GetInputNameAllocated(0, allocator);

    const auto output_name =
        session.GetOutputNameAllocated(0, allocator);

    if (policy.input_name != input_name.get() ||
        policy.output_name != output_name.get())
    {
        throw std::runtime_error(
            "ONNX input/output names do not match the YAML configuration");
    }

    const auto validate_tensor =
        [](const Ort::TypeInfo& type_info,
           std::size_t expected_size,
           const std::string& label)
        {
            if (type_info.GetONNXType() != ONNX_TYPE_TENSOR) {
                throw std::runtime_error(label + " must be a tensor");
            }

            const auto tensor_info =
                type_info.GetTensorTypeAndShapeInfo();

            if (tensor_info.GetElementType() !=
                ONNX_TENSOR_ELEMENT_DATA_TYPE_FLOAT)
            {
                throw std::runtime_error(label + " must use float32");
            }

            const auto shape = tensor_info.GetShape();

            if (shape.size() != 2) {
                throw std::runtime_error(
                    label + " must have shape [batch, size]");
            }

            if ((shape[0] != 1 && shape[0] != -1) ||
                shape[1] != static_cast<std::int64_t>(expected_size))
            {
                throw std::runtime_error(
                    label + " dimensions do not match the policy");
            }
        };

    validate_tensor(
        session.GetInputTypeInfo(0),
        policy.observation_size,
        "Input");

    validate_tensor(
        session.GetOutputTypeInfo(0),
        policy.controlled_joints.size(),
        "Output");

    const auto action_count = policy.controlled_joints.size();

    runtime.previous_actions.assign(action_count, 0.0f);
    runtime.actions.assign(action_count, 0.0f);
    runtime.position_targets.assign(action_count, 0.0);
    runtime.observation.assign(policy.observation_size, 0.0f);

    policy_runtime_ = std::move(runtime);

    RCLCPP_INFO(
        get_logger(),
        "Loaded ONNX model: '%s'",
        policy.model_path.c_str());
}

// -----------------------------------------------------------------------------
// Publicadores
// -----------------------------------------------------------------------------

void Inference::create_joint_publishers()
{
    for (const auto& joint : policy_config_.controlled_joints) {
        const std::string topic = "/g1/cmd_pos/" + joint;

        auto publisher = create_publisher<std_msgs::msg::Float64>(
            topic,
            rclcpp::QoS(1).reliable().durability_volatile());

        joint_publishers_.emplace(joint, std::move(publisher));
    }
}

// -----------------------------------------------------------------------------
// Callbacks
// -----------------------------------------------------------------------------

void Inference::twist_callback(
    const geometry_msgs::msg::Twist::ConstSharedPtr msg)
{
    const std::array<double, 3> command{
        msg->linear.x,
        msg->linear.y,
        msg->angular.z
    };

    if (!std::all_of(command.begin(), command.end(), is_float32)) {
        RCLCPP_WARN_THROTTLE(
            get_logger(), *get_clock(), 2000,
            "Invalid velocity command; keeping the previous command");
        return;
    }

    for (std::size_t i = 0; i < command.size(); ++i) {
        velocity_command_[i] = static_cast<float>(command[i]);
    }
}

void Inference::imu_callback(
    const sensor_msgs::msg::Imu::ConstSharedPtr msg)
{
    const auto received_at = std::chrono::steady_clock::now();

    imu_measurement_.angular_velocity_valid = false;
    imu_measurement_.projected_gravity_valid = false;

    const std::array<double, 3> angular_velocity{
        msg->angular_velocity.x,
        msg->angular_velocity.y,
        msg->angular_velocity.z
    };

    if (msg->angular_velocity_covariance[0] != -1.0 &&
        std::all_of(
            angular_velocity.begin(),
            angular_velocity.end(),
            is_float32))
    {
        for (std::size_t i = 0; i < angular_velocity.size(); ++i) {
            imu_measurement_.angular_velocity[i] =
                static_cast<float>(angular_velocity[i]);
        }

        imu_measurement_.angular_velocity_updated_at = received_at;
        imu_measurement_.angular_velocity_valid = true;
    }

    const auto& orientation = msg->orientation;

    const double norm = std::hypot(
        std::hypot(orientation.x, orientation.y),
        std::hypot(orientation.z, orientation.w));

    if (msg->orientation_covariance[0] != -1.0 &&
        std::isfinite(norm) && norm > 1e-12)
    {
        const tf2::Quaternion quaternion(
            orientation.x / norm,
            orientation.y / norm,
            orientation.z / norm,
            orientation.w / norm);

        const tf2::Matrix3x3 rotation(quaternion);
        const tf2::Vector3 gravity_world(0.0, 0.0, -1.0);

        const tf2::Vector3 gravity_base =
            rotation.transpose() * gravity_world;

        imu_measurement_.projected_gravity = {
            static_cast<float>(gravity_base.x()),
            static_cast<float>(gravity_base.y()),
            static_cast<float>(gravity_base.z())
        };

        imu_measurement_.projected_gravity_updated_at = received_at;
        imu_measurement_.projected_gravity_valid = true;
    }

    if (!imu_measurement_.angular_velocity_valid ||
        !imu_measurement_.projected_gravity_valid)
    {
        RCLCPP_WARN_THROTTLE(
            get_logger(), *get_clock(), 2000,
            "IMU observation unavailable: angular_velocity_valid=%d, "
            "projected_gravity_valid=%d",
            static_cast<int>(imu_measurement_.angular_velocity_valid),
            static_cast<int>(imu_measurement_.projected_gravity_valid));
    }
}

void Inference::odometry_callback(
    const nav_msgs::msg::Odometry::ConstSharedPtr msg)
{
    base_velocity_measurement_.valid = false;

    const auto& linear = msg->twist.twist.linear;

    const std::array<double, 3> velocity{
        linear.x,
        linear.y,
        linear.z
    };

    if (!std::all_of(velocity.begin(), velocity.end(), is_float32)) {
        RCLCPP_WARN_THROTTLE(
            get_logger(), *get_clock(), 2000,
            "Odometry contains invalid base linear velocity");
        return;
    }

    for (std::size_t i = 0; i < velocity.size(); ++i) {
        base_velocity_measurement_.linear_velocity[i] =
            static_cast<float>(velocity[i]);
    }

    base_velocity_measurement_.last_update =
        std::chrono::steady_clock::now();

    base_velocity_measurement_.valid = true;
}

void Inference::joint_state_callback(
    const sensor_msgs::msg::JointState::ConstSharedPtr msg)
{
    const auto invalidate_measurements = [this]()
    {
        for (auto& entry : joint_measurements_) {
            entry.second.valid = false;
        }
    };

    if (msg->position.size() != msg->name.size() ||
        msg->velocity.size() != msg->name.size())
    {
        invalidate_measurements();

        RCLCPP_WARN_THROTTLE(
            get_logger(), *get_clock(), 2000,
            "JointState must provide position and velocity for every name");
        return;
    }

    std::unordered_set<std::string> seen;

    for (const auto& name : msg->name) {
        if (!seen.insert(name).second) {
            invalidate_measurements();

            RCLCPP_WARN_THROTTLE(
                get_logger(), *get_clock(), 2000,
                "JointState contains duplicate joint names");
            return;
        }
    }

    const auto received_at = std::chrono::steady_clock::now();

    for (std::size_t i = 0; i < msg->name.size(); ++i) {
        auto it = joint_measurements_.find(msg->name[i]);

        if (it == joint_measurements_.end()) {
            continue;
        }

        auto& measurement = it->second;

        if (!std::isfinite(msg->position[i]) ||
            !std::isfinite(msg->velocity[i]))
        {
            measurement.valid = false;

            RCLCPP_WARN_THROTTLE(
                get_logger(), *get_clock(), 2000,
                "Non-finite measurement for joint '%s'",
                msg->name[i].c_str());
            continue;
        }

        measurement.position = msg->position[i];
        measurement.velocity = msg->velocity[i];
        measurement.last_update = received_at;
        measurement.valid = true;
    }
}

// -----------------------------------------------------------------------------
// Disponibilidad de las observaciones
// -----------------------------------------------------------------------------

bool Inference::observations_ready() const
{
    using Clock = std::chrono::steady_clock;

    const auto now = Clock::now();
    const auto max_age = robot_config_.sensor_timeout;

    const auto is_recent =
        [now, max_age](bool valid, Clock::time_point updated_at)
        {
            return valid &&
                   updated_at <= now &&
                   now - updated_at <= max_age;
        };

    for (const auto& block : policy_config_.observation_order) {
        if (block == "base_linear_velocity") {
            if (!is_recent(
                    base_velocity_measurement_.valid,
                    base_velocity_measurement_.last_update))
            {
                return false;
            }
        }
        else if (block == "base_angular_velocity") {
            if (!is_recent(
                    imu_measurement_.angular_velocity_valid,
                    imu_measurement_.angular_velocity_updated_at))
            {
                return false;
            }
        }
        else if (block == "projected_gravity") {
            if (!is_recent(
                    imu_measurement_.projected_gravity_valid,
                    imu_measurement_.projected_gravity_updated_at))
            {
                return false;
            }
        }
        else if (block == "relative_joint_positions" ||
                 block == "joint_velocities")
        {
            for (const auto& joint : policy_config_.observed_joints) {
                const auto& measurement = joint_measurements_.at(joint);

                if (!is_recent(
                        measurement.valid,
                        measurement.last_update))
                {
                    return false;
                }
            }
        }
        else if (block == "previous_actions" ||
                 block == "velocity_command")
        {
            continue;
        }
        else {
            return false;
        }
    }

    return true;
}

// -----------------------------------------------------------------------------
// Construcción de la observación
// -----------------------------------------------------------------------------

void Inference::build_observation()
{
    const auto& policy = policy_config_;
    auto& runtime = policy_runtime_;
    auto& observation = runtime.observation;

    observation.clear();

    const auto append_value =
        [&observation](double value)
        {
            if (!is_float32(value)) {
                throw std::runtime_error(
                    "Observation contains a value not representable as float32");
            }

            observation.push_back(static_cast<float>(value));
        };

    const auto append_values =
        [&append_value](const auto& values)
        {
            for (const auto value : values) {
                append_value(value);
            }
        };

    for (const auto& block : policy.observation_order) {
        if (block == "base_linear_velocity") {
            append_values(base_velocity_measurement_.linear_velocity);
        }
        else if (block == "base_angular_velocity") {
            append_values(imu_measurement_.angular_velocity);
        }
        else if (block == "projected_gravity") {
            append_values(imu_measurement_.projected_gravity);
        }
        else if (block == "relative_joint_positions") {
            for (const auto& joint : policy.observed_joints) {
                const double relative_position =
                    joint_measurements_.at(joint).position -
                    robot_config_.default_positions.at(joint);

                append_value(relative_position);
            }
        }
        else if (block == "joint_velocities") {
            for (const auto& joint : policy.observed_joints) {
                append_value(joint_measurements_.at(joint).velocity);
            }
        }
        else if (block == "previous_actions") {
            if (runtime.previous_actions.size() !=
                policy.controlled_joints.size())
            {
                throw std::runtime_error(
                    "Previous action buffer size mismatch");
            }

            append_values(runtime.previous_actions);
        }
        else if (block == "velocity_command") {
            append_values(velocity_command_);
        }
        else {
            throw std::runtime_error(
                "Unsupported observation block: " + block);
        }
    }

    if (observation.size() != policy.observation_size) {
        throw std::runtime_error("Observation size mismatch");
    }
}

// -----------------------------------------------------------------------------
// Inferencia ONNX
// -----------------------------------------------------------------------------

void Inference::compute_actions()
{
    const auto& policy = policy_config_;
    auto& runtime = policy_runtime_;

    if (!runtime.session) {
        throw std::runtime_error("Missing ONNX session");
    }

    build_observation();

    const std::array<std::int64_t, 2> input_shape{
        1,
        static_cast<std::int64_t>(runtime.observation.size())
    };

    const auto memory_info = Ort::MemoryInfo::CreateCpu(
        OrtArenaAllocator,
        OrtMemTypeDefault);

    auto input_tensor = Ort::Value::CreateTensor<float>(
        memory_info,
        runtime.observation.data(),
        runtime.observation.size(),
        input_shape.data(),
        input_shape.size());

    const char* input_names[]{policy.input_name.c_str()};
    const char* output_names[]{policy.output_name.c_str()};

    auto outputs = runtime.session->Run(
        Ort::RunOptions{nullptr},
        input_names,
        &input_tensor,
        1,
        output_names,
        1);

    if (outputs.size() != 1 || !outputs[0].IsTensor()) {
        throw std::runtime_error("Expected one output tensor");
    }

    const auto output_info = outputs[0].GetTensorTypeAndShapeInfo();

    if (output_info.GetElementType() !=
        ONNX_TENSOR_ELEMENT_DATA_TYPE_FLOAT)
    {
        throw std::runtime_error("Expected float32 actions");
    }

    const auto output_shape = output_info.GetShape();
    const auto action_count = policy.controlled_joints.size();

    if (output_shape.size() != 2 ||
        output_shape[0] != 1 ||
        output_shape[1] != static_cast<std::int64_t>(action_count))
    {
        throw std::runtime_error("Unexpected action tensor shape");
    }

    const float* actions = outputs[0].GetTensorData<float>();

    // Validar todas las acciones antes de actualizar los buffers.
    for (std::size_t i = 0; i < action_count; ++i) {
        if (!std::isfinite(actions[i])) {
            throw std::runtime_error("Non-finite action returned by policy");
        }
    }

    if (runtime.actions.size() != action_count ||
        runtime.previous_actions.size() != action_count)
    {
        throw std::runtime_error("Action buffer size mismatch");
    }

    std::copy(
        actions,
        actions + action_count,
        runtime.actions.begin());
}

// -----------------------------------------------------------------------------
// Conversión de acciones a posiciones
// -----------------------------------------------------------------------------

void Inference::prepare_joint_targets()
{
    const auto& policy = policy_config_;
    auto& runtime = policy_runtime_;

    const auto joint_count = policy.controlled_joints.size();

    if (runtime.actions.size() != joint_count ||
        runtime.position_targets.size() != joint_count)
    {
        throw std::runtime_error("Command buffer size mismatch");
    }

    // Preparar y validar todas las posiciones antes de publicar.
    for (std::size_t i = 0; i < joint_count; ++i) {
        const auto& joint = policy.controlled_joints[i];

        const double reference =
            robot_config_.default_positions.at(joint);

        const double scale =
            robot_config_.action_scales.at(joint);

        const double target =
            reference + static_cast<double>(runtime.actions[i]) * scale;

        if (!std::isfinite(target)) {
            throw std::runtime_error(
                "Non-finite position target for joint: " + joint);
        }

        const auto publisher = joint_publishers_.find(joint);

        if (publisher == joint_publishers_.end() || !publisher->second) {
            throw std::runtime_error(
                "Missing position publisher for joint: " + joint);
        }

        runtime.position_targets[i] = target;
    }
}

void Inference::publish_joint_targets()
{
    for (std::size_t i = 0;
         i < policy_config_.controlled_joints.size();
         ++i)
    {
        const auto& joint = policy_config_.controlled_joints[i];

        std_msgs::msg::Float64 msg;
        msg.data = policy_runtime_.position_targets.at(i);

        joint_publishers_.at(joint)->publish(msg);
    }
}

// -----------------------------------------------------------------------------
// Ciclo de control
// -----------------------------------------------------------------------------

void Inference::inference_cycle()
{
    try {
        if (!observations_ready()) {
            RCLCPP_WARN_THROTTLE(
                get_logger(), *get_clock(), 2000,
                "Waiting for valid and recent sensor observations");
            return;
        }

        compute_actions();
        prepare_joint_targets();
        publish_joint_targets();

        // Guardar la acción sin escalar para la siguiente observación.
        std::copy(
            policy_runtime_.actions.begin(),
            policy_runtime_.actions.end(),
            policy_runtime_.previous_actions.begin());
    }
    catch (const std::exception& error) {
        RCLCPP_ERROR_THROTTLE(
            get_logger(), *get_clock(), 2000,
            "Inference cycle failed for policy '%s': %s",
            policy_config_.name.c_str(),
            error.what());
    }
}

}  // namespace g1_locomotion