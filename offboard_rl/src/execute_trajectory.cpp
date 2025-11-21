#include <iostream>
#include <vector>
#include <thread>
#include <cmath>
#include <rclcpp/rclcpp.hpp>
#include <px4_msgs/msg/vehicle_local_position.hpp>
#include <px4_msgs/msg/vehicle_attitude.hpp>
#include <px4_msgs/msg/offboard_control_mode.hpp>
#include <px4_msgs/msg/vehicle_command.hpp>
#include <px4_msgs/msg/trajectory_setpoint.hpp>
#include <Eigen/Dense>

using namespace std::chrono_literals;
using namespace px4_msgs::msg;
using Eigen::Vector4d;
using Eigen::VectorXd;

struct Waypoint {
    Vector4d position; // x, y, z, yaw
    Vector4d velocity; // vx, vy, vz, yaw_rate
    double time;       // tempo cumulativo per raggiungere il waypoint
};

class MultiWaypointPlanner : public rclcpp::Node {
public:
    MultiWaypointPlanner() : Node("multi_waypoint_planner"), 
                           current_time_(0.0), start_time_(0.0), 
                           waypoint_index_(0), trajectory_started_(false) {
        // QoS compatible with PX4 (BEST_EFFORT reliability)
        auto qos = rclcpp::QoS(rclcpp::KeepLast(5))
                       .reliability(rclcpp::ReliabilityPolicy::BestEffort)
                       .durability(rclcpp::DurabilityPolicy::TransientLocal)
                       .history(rclcpp::HistoryPolicy::KeepLast);
        
        // Subscriptions
        local_position_sub_ = this->create_subscription<VehicleLocalPosition>(
            "/fmu/out/vehicle_local_position", qos,
            std::bind(&MultiWaypointPlanner::local_position_callback, this, std::placeholders::_1));
        attitude_sub_ = this->create_subscription<VehicleAttitude>(
            "/fmu/out/vehicle_attitude", qos,
            std::bind(&MultiWaypointPlanner::attitude_callback, this, std::placeholders::_1));

        // Publishers
        offboard_pub_ = this->create_publisher<OffboardControlMode>("/fmu/in/offboard_control_mode", 10);
        vehicle_cmd_pub_ = this->create_publisher<VehicleCommand>("/fmu/in/vehicle_command", 10);
        traj_pub_ = this->create_publisher<TrajectorySetpoint>("/fmu/in/trajectory_setpoint", 10);

        // Timers
        timer_offboard_ = this->create_wall_timer(100ms, std::bind(&MultiWaypointPlanner::activate_offboard, this));
        timer_traj_ = this->create_wall_timer(20ms, std::bind(&MultiWaypointPlanner::publish_trajectory, this));

        // Initialize predefined trajectory with 7 waypoints
        setup_predefined_trajectory();
        
        RCLCPP_INFO(this->get_logger(), "Multi-waypoint trajectory planner initialized with 7 waypoints");
        RCLCPP_INFO(this->get_logger(), "Press Enter to start the trajectory execution...");
        
        keyboard_thread_ = std::thread(&MultiWaypointPlanner::keyboard_listener, this);
    }

    ~MultiWaypointPlanner() {
        if (keyboard_thread_.joinable()) {
            keyboard_thread_.join();
        }
    }

private:
    // Subscriptions
    rclcpp::Subscription<VehicleLocalPosition>::SharedPtr local_position_sub_;
    rclcpp::Subscription<VehicleAttitude>::SharedPtr attitude_sub_;
    
    // Publishers
    rclcpp::Publisher<OffboardControlMode>::SharedPtr offboard_pub_;
    rclcpp::Publisher<VehicleCommand>::SharedPtr vehicle_cmd_pub_;
    rclcpp::Publisher<TrajectorySetpoint>::SharedPtr traj_pub_;
    
    // Timers
    rclcpp::TimerBase::SharedPtr timer_offboard_;
    rclcpp::TimerBase::SharedPtr timer_traj_;
    
    // Thread
    std::thread keyboard_thread_;

    // State variables
    VehicleLocalPosition current_position_;
    VehicleAttitude current_attitude_;
    
    bool setpoints_received_{false};
    bool offboard_active_{false};
    size_t offboard_counter_{0};
    
    double current_time_;
    double start_time_;
    size_t waypoint_index_;
    bool trajectory_started_;

    // Trajectory data
    std::vector<Waypoint> waypoints_;

    // Callback functions
    void local_position_callback(const VehicleLocalPosition::SharedPtr msg) {
        current_position_ = *msg;
    }

    void attitude_callback(const VehicleAttitude::SharedPtr msg) {
        current_attitude_ = *msg;
    }

    void setup_predefined_trajectory() {
        // Traiettoria semplice con 7 waypoints
        waypoints_.clear();
        
        // Waypoint 1: Posizione iniziale (0, 0, -3) - 3 metri di altezza
        Waypoint wp1;
        wp1.position = Vector4d(0.0, 0.0, -3.0, 0.0);  // x, y, z (NED), yaw
        wp1.velocity = Vector4d(1.0, 0.0, 0.0, 0.0);   // Velocità verso x
        wp1.time = 0.0;
        waypoints_.push_back(wp1);
        
        // Waypoint 2: Avanti (4, 0, -3)
        Waypoint wp2;
        wp2.position = Vector4d(4.0, 0.0, -3.0, 0.0);
        wp2.velocity = Vector4d(0.0, 0.0, 1.0, 0.0);   // Velocità verso l'alto
        wp2.time = 4.0;
        waypoints_.push_back(wp2);
        
        // Waypoint 3: Salita (4, 0, 0) - livello del suolo
        Waypoint wp3;
        wp3.position = Vector4d(4.0, 0.0, 0.0, 0.0);
        wp3.velocity = Vector4d(0.0, 1.0, 0.0, 0.0);   // Velocità verso y
        wp3.time = 7.0;
        waypoints_.push_back(wp3);
        
        // Waypoint 4: Destra (4, 4, 0)
        Waypoint wp4;
        wp4.position = Vector4d(4.0, 4.0, 0.0, M_PI/2);  // Ruota verso Est
        wp4.velocity = Vector4d(-1.0, 0.0, 0.0, 0.0);  // Velocità verso -x
        wp4.time = 11.0;
        waypoints_.push_back(wp4);
        
        // Waypoint 5: Indietro (0, 4, 0)
        Waypoint wp5;
        wp5.position = Vector4d(0.0, 4.0, 0.0, M_PI);    // Ruota verso Ovest
        wp5.velocity = Vector4d(0.0, -1.0, 0.0, 0.0);  // Velocità verso -y
        wp5.time = 15.0;
        waypoints_.push_back(wp5);
        
        // Waypoint 6: Sinistra (0, 0, 0)
        Waypoint wp6;
        wp6.position = Vector4d(0.0, 0.0, 0.0, -M_PI/2);  // Ruota verso Nord
        wp6.velocity = Vector4d(0.0, 0.0, -0.5, 0.0);  // Velocità verso il basso
        wp6.time = 19.0;
        waypoints_.push_back(wp6);
        
        // Waypoint 7: Atterraggio (0, 0, -2) - velocità zero alla fine
        Waypoint wp7;
        wp7.position = Vector4d(0.0, 0.0, -2.0, 0.0);    // Torna all'orientamento iniziale
        wp7.velocity = Vector4d(0.0, 0.0, 0.0, 0.0);    // Zero velocity only at the end
        wp7.time = 23.0;
        waypoints_.push_back(wp7);
        
        setpoints_received_ = true;
        RCLCPP_INFO(this->get_logger(), "Predefined 7-waypoint trajectory loaded:");
        for (size_t i = 0; i < waypoints_.size(); ++i) {
            RCLCPP_INFO(this->get_logger(), 
                "WP%zu: pos(%.1f, %.1f, %.1f, %.2f), vel(%.1f, %.1f, %.1f, %.2f), t=%.1fs", 
                i+1,
                waypoints_[i].position[0], waypoints_[i].position[1], 
                waypoints_[i].position[2], waypoints_[i].position[3],
                waypoints_[i].velocity[0], waypoints_[i].velocity[1], 
                waypoints_[i].velocity[2], waypoints_[i].velocity[3],
                waypoints_[i].time);
        }
    }

    void keyboard_listener() {
        std::string input;
        std::cout << "\nPress Enter to start trajectory execution..." << std::endl;
        std::getline(std::cin, input);
        trajectory_started_ = true;
        start_time_ = this->get_clock()->now().seconds();
        RCLCPP_INFO(this->get_logger(), "Trajectory execution started!");
    }

    void activate_offboard() {
        if (!setpoints_received_ || !trajectory_started_) return;
        
        // Publish offboard control mode
        OffboardControlMode msg{};
        msg.position = true;
        msg.velocity = true;
        msg.acceleration = false;
        msg.attitude = false;
        msg.body_rate = false;
        msg.timestamp = this->get_clock()->now().nanoseconds() / 1000;
        offboard_pub_->publish(msg);

        // After 1 second (10 iterations @ 100ms), activate offboard mode and arm
        if (offboard_counter_ == 10) {
            // Set offboard mode
            VehicleCommand cmd{};
            cmd.param1 = 1;  // MAV_MODE_FLAG_CUSTOM_MODE_ENABLED
            cmd.param2 = 6;  // PX4_CUSTOM_MAIN_MODE_OFFBOARD
            cmd.command = VehicleCommand::VEHICLE_CMD_DO_SET_MODE;
            cmd.target_system = 1;
            cmd.target_component = 1;
            cmd.from_external = true;
            cmd.timestamp = this->get_clock()->now().nanoseconds() / 1000;
            vehicle_cmd_pub_->publish(cmd);

            // Arm the vehicle
            cmd.param1 = 1.0;  // Arm
            cmd.param2 = 0.0;
            cmd.command = VehicleCommand::VEHICLE_CMD_COMPONENT_ARM_DISARM;
            vehicle_cmd_pub_->publish(cmd);

            offboard_active_ = true;
            RCLCPP_INFO(this->get_logger(), "Offboard mode activated and vehicle armed!");
        }
        if (offboard_counter_ < 11) offboard_counter_++;
    }

    TrajectorySetpoint interpolate_trajectory(double current_time) {
        TrajectorySetpoint msg{};
        
        // Find current segment
        size_t seg_idx = 0;
        while (seg_idx < waypoints_.size() - 1 && current_time > waypoints_[seg_idx + 1].time) {
            seg_idx++;
        }
        
        // If beyond last waypoint, hold last position with zero velocity
        if (seg_idx >= waypoints_.size() - 1) {
            const auto& last_wp = waypoints_.back();
            msg.position[0] = last_wp.position[0];
            msg.position[1] = last_wp.position[1];
            msg.position[2] = last_wp.position[2];
            msg.velocity[0] = 0.0;
            msg.velocity[1] = 0.0;
            msg.velocity[2] = 0.0;
            msg.acceleration[0] = 0.0;
            msg.acceleration[1] = 0.0;
            msg.acceleration[2] = 0.0;
            msg.yaw = last_wp.position[3];
            msg.yawspeed = 0.0;
            msg.timestamp = this->get_clock()->now().nanoseconds() / 1000;
            return msg;
        }
        
        // Interpolate between current segment waypoints
        const auto& wp0 = waypoints_[seg_idx];
        const auto& wp1 = waypoints_[seg_idx + 1];
        
        double t0 = wp0.time;
        double t1 = wp1.time;
        double dt = t1 - t0;
        double t_norm = (current_time - t0) / dt;  // normalized time [0, 1]
        
        // Clamp t_norm
        t_norm = std::max(0.0, std::min(1.0, t_norm));
        
        // Use cubic interpolation for smooth trajectory
        // Hermite interpolation with position and velocity constraints
        double h1 = 2*t_norm*t_norm*t_norm - 3*t_norm*t_norm + 1;
        double h2 = -2*t_norm*t_norm*t_norm + 3*t_norm*t_norm;
        double h3 = t_norm*t_norm*t_norm - 2*t_norm*t_norm + t_norm;
        double h4 = t_norm*t_norm*t_norm - t_norm*t_norm;
        
        // Position interpolation
        for (int i = 0; i < 3; i++) {
            msg.position[i] = h1 * wp0.position[i] + h2 * wp1.position[i] + 
                             h3 * wp0.velocity[i] * dt + h4 * wp1.velocity[i] * dt;
        }
        
        // Velocity interpolation (derivative of position)
        double dh1 = 6*t_norm*t_norm - 6*t_norm;
        double dh2 = -6*t_norm*t_norm + 6*t_norm;
        double dh3 = 3*t_norm*t_norm - 4*t_norm + 1;
        double dh4 = 3*t_norm*t_norm - 2*t_norm;
        
        for (int i = 0; i < 3; i++) {
            msg.velocity[i] = (dh1 * wp0.position[i] + dh2 * wp1.position[i] + 
                              dh3 * wp0.velocity[i] * dt + dh4 * wp1.velocity[i] * dt) / dt;
        }
        
        // Simple acceleration (derivative of velocity - simplified)
        msg.acceleration[0] = 0.0;
        msg.acceleration[1] = 0.0;
        msg.acceleration[2] = 0.0;
        
        // Yaw interpolation
        msg.yaw = wp0.position[3] + t_norm * (wp1.position[3] - wp0.position[3]);
        msg.yawspeed = (wp1.position[3] - wp0.position[3]) / dt;
        
        msg.timestamp = this->get_clock()->now().nanoseconds() / 1000;
        return msg;
    }

    void publish_trajectory() {
        if (!offboard_active_ || !setpoints_received_ || !trajectory_started_) return;
        
        current_time_ = this->get_clock()->now().seconds() - start_time_;
        
        // Check if trajectory is completed
        if (current_time_ > waypoints_.back().time + 2.0) {
            RCLCPP_INFO(this->get_logger(), "Trajectory completed!");
            return;
        }
        
        TrajectorySetpoint msg = interpolate_trajectory(current_time_);
        traj_pub_->publish(msg);
        
        // Log current status every 2 seconds
        static double last_log_time = 0.0;
        if (current_time_ - last_log_time > 2.0) {
            RCLCPP_INFO(this->get_logger(), 
                "t=%.1fs: pos(%.2f,%.2f,%.2f) vel(%.2f,%.2f,%.2f) yaw=%.2f", 
                current_time_, msg.position[0], msg.position[1], msg.position[2],
                msg.velocity[0], msg.velocity[1], msg.velocity[2], msg.yaw);
            last_log_time = current_time_;
        }
    }
};

int main(int argc, char* argv[]) {
    rclcpp::init(argc, argv);
    
    RCLCPP_INFO(rclcpp::get_logger("main"), "Starting Multi-Waypoint Trajectory Planner");
    RCLCPP_INFO(rclcpp::get_logger("main"), "This trajectory planner includes:");
    RCLCPP_INFO(rclcpp::get_logger("main"), "- 7 predefined waypoints in simple rectangular pattern");
    RCLCPP_INFO(rclcpp::get_logger("main"), "- Path: (0,0,-3)->(4,0,-3)->(4,0,0)->(4,4,0)->(0,4,0)->(0,0,0)->(0,0,-2)");
    RCLCPP_INFO(rclcpp::get_logger("main"), "- Continuous motion (no stops at intermediate waypoints)");
    RCLCPP_INFO(rclcpp::get_logger("main"), "- Zero velocity only at final waypoint");
    RCLCPP_INFO(rclcpp::get_logger("main"), "- Smooth cubic Hermite interpolation with attitude control");
    
    auto node = std::make_shared<MultiWaypointPlanner>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
