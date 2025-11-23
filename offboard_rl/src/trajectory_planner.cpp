#include <iostream>
#include <rclcpp/rclcpp.hpp>
#include <cmath>
#include <vector>
#include <px4_msgs/msg/vehicle_local_position.hpp>
#include <px4_msgs/msg/vehicle_attitude.hpp>
#include <px4_msgs/msg/offboard_control_mode.hpp>
#include <px4_msgs/msg/vehicle_command.hpp>
#include <px4_msgs/msg/trajectory_setpoint.hpp>
#include <offboard_rl/utils.h>
#include <Eigen/Dense>

using namespace std::chrono_literals;
using namespace px4_msgs::msg;
using namespace Eigen;

struct Waypoint {
    Vector3d position;  // x, y, z
    double yaw;         // yaw angle
    double time;        // time to reach this waypoint
    
    Waypoint(double x, double y, double z, double yaw_deg, double t) 
        : position(x, y, z), yaw(yaw_deg * M_PI / 180.0), time(t) {}
};

class TrajectoryPlanner : public rclcpp::Node
{
public:
    TrajectoryPlanner() : Node("trajectory_planner")
    {
        // Initialize QoS profile
        rmw_qos_profile_t qos_profile = rmw_qos_profile_sensor_data;
        auto qos = rclcpp::QoS(rclcpp::QoSInitialization(qos_profile.history, 5), qos_profile);

        // Subscribers
        local_position_subscription_ = this->create_subscription<px4_msgs::msg::VehicleLocalPosition>(
            "/fmu/out/vehicle_local_position", qos, 
            std::bind(&TrajectoryPlanner::vehicle_local_position_callback, this, std::placeholders::_1));
        
        attitude_subscription_ = this->create_subscription<px4_msgs::msg::VehicleAttitude>(
            "/fmu/out/vehicle_attitude", qos,
            std::bind(&TrajectoryPlanner::vehicle_attitude_callback, this, std::placeholders::_1));

        // Publishers
        offboard_control_mode_publisher_ = this->create_publisher<px4_msgs::msg::OffboardControlMode>(
            "/fmu/in/offboard_control_mode", 10);
        trajectory_setpoint_publisher_ = this->create_publisher<px4_msgs::msg::TrajectorySetpoint>(
            "/fmu/in/trajectory_setpoint", 10);
        vehicle_command_publisher_ = this->create_publisher<px4_msgs::msg::VehicleCommand>(
            "/fmu/in/vehicle_command", 10);

        // Timers
        timer_offboard_ = this->create_wall_timer(100ms, std::bind(&TrajectoryPlanner::activate_offboard, this));
        timer_trajectory_publish_ = this->create_wall_timer(20ms, std::bind(&TrajectoryPlanner::publish_trajectory_setpoint, this));

        // Initialize trajectory with 7 waypoints
        initialize_trajectory();
        
        RCLCPP_INFO(this->get_logger(), "Trajectory Planner initialized with %zu waypoints", waypoints_.size());
        print_trajectory_info();
    }

private:
    // ROS2 interfaces
    rclcpp::Subscription<px4_msgs::msg::VehicleLocalPosition>::SharedPtr local_position_subscription_;
    rclcpp::Subscription<px4_msgs::msg::VehicleAttitude>::SharedPtr attitude_subscription_;
    rclcpp::Publisher<px4_msgs::msg::OffboardControlMode>::SharedPtr offboard_control_mode_publisher_;
    rclcpp::Publisher<px4_msgs::msg::VehicleCommand>::SharedPtr vehicle_command_publisher_;
    rclcpp::Publisher<px4_msgs::msg::TrajectorySetpoint>::SharedPtr trajectory_setpoint_publisher_;
    
    rclcpp::TimerBase::SharedPtr timer_offboard_;
    rclcpp::TimerBase::SharedPtr timer_trajectory_publish_;

    // State variables
    bool offboard_active_{false};
    bool trajectory_started_{false};
    double offboard_counter_{0};
    double trajectory_time_{0.0};
    int current_segment_{0};
    bool initial_yaw_set_{false};
    
    // Current vehicle state
    VehicleLocalPosition current_position_{};
    VehicleAttitude current_attitude_{};
    
    // Trajectory data
    std::vector<Waypoint> waypoints_;
    std::vector<VectorXd> segment_coefficients_;  // Polynomial coefficients for each segment
    std::vector<double> segment_durations_;
    double total_trajectory_time_{0.0};
    
    // Timing
    const double dt_ = 0.02; // 20ms = 50Hz

    double final_velocity = 0.0;
    Vector4d v0;

    void initialize_trajectory()
    {
        // Define 7 waypoints: simple up and down movement (max 5m height)
        waypoints_.clear();
        
        // Starting point (will be set to current position)
        waypoints_.emplace_back(0.0, 0.0, 0.0, 0.0, 0.0);       // Start at ground level
        
        // Waypoint 1: Climb up
        waypoints_.emplace_back(0.0, 0.0, -5.0, 0.0, 8.0);
        
        // Waypoint 2: Stay up  
        waypoints_.emplace_back(5.0, 2.0, -5.0, 0.0, 16.0);
        
        // Waypoint 3: Go down
        waypoints_.emplace_back(0.0, 6.0, -5.0, 0.0, 24.0);
        
        // Waypoint 4: Stay down
        waypoints_.emplace_back(-5.0, 2.0, -5.0, 0.0, 32.0);
        
        // Waypoint 5: Go up again
        waypoints_.emplace_back(-3.0, -4.0, -5.0, 0.0, 40.0);
        
        // Waypoint 6: Stay up
        waypoints_.emplace_back(3.0, -4.0, -5.0, 0.0, 48.0);
        
        // Waypoint 7: Final descent and land
        waypoints_.emplace_back(5.0, 2.0, -5.0, 0.0, 56.0);
        
        // Calculate segment durations
        segment_durations_.clear();
        for (size_t i = 1; i < waypoints_.size(); i++) {
            double duration = waypoints_[i].time - waypoints_[i-1].time;
            segment_durations_.push_back(duration);
        }
        
        total_trajectory_time_ = waypoints_.back().time;
        
        RCLCPP_INFO(this->get_logger(), "Trajectory initialized with total duration: %.1f seconds", total_trajectory_time_);
    }

    void print_trajectory_info()
    {
        RCLCPP_INFO(this->get_logger(), "=== TRAJECTORY PLAN ===");
        for (size_t i = 0; i < waypoints_.size(); ++i) {
            const auto& wp = waypoints_[i];
            RCLCPP_INFO(this->get_logger(), 
                "WP%zu: [%.1f, %.1f, %.1f] yaw=%.1f° t=%.1fs", 
                i, wp.position.x(), wp.position.y(), -wp.position.z(), 
                wp.yaw * 180.0/M_PI, wp.time);
        }
        RCLCPP_INFO(this->get_logger(), "=====================");
    }

    void vehicle_local_position_callback(const px4_msgs::msg::VehicleLocalPosition::SharedPtr msg)
    {
        current_position_ = *msg;
        
        // Set initial position for the first waypoint when we get the first position reading
        if (!trajectory_started_ && waypoints_.size() > 0) {
            waypoints_[0].position.x() = current_position_.x;
            waypoints_[0].position.y() = current_position_.y;
            waypoints_[0].position.z() = current_position_.z;
        }
        RCLCPP_INFO(this->get_logger(), 
                "[position callback] Current x = %fm; y = %fm; z = %fm", current_position_.x, current_position_.y, current_position_.z);
    }

    void vehicle_attitude_callback(const px4_msgs::msg::VehicleAttitude::SharedPtr msg)
    {
        current_attitude_ = *msg;
        auto rpy = utilities::quatToRpy(Vector4d(
            current_attitude_.q[0], current_attitude_.q[1], 
            current_attitude_.q[2], current_attitude_.q[3]));
        
        // MODIFICATO: Set initial yaw for the first waypoint e segnala quando è pronto
        if (!initial_yaw_set_ && waypoints_.size() > 0) {        
            waypoints_[0].yaw = rpy[2];
            
            // // AGGIORNA tutti gli altri waypoint relativamente all'angolo iniziale
            waypoints_[1].yaw = 0.0;                    // Mantieni stesso angolo
            waypoints_[2].yaw = waypoints_[1].yaw + 21.8 * M_PI / 180.0;   
            waypoints_[3].yaw = waypoints_[2].yaw + 72.0 * M_PI / 180.0;  
            waypoints_[4].yaw = waypoints_[3].yaw + 72.0 * M_PI / 180.0;  
            waypoints_[5].yaw = waypoints_[4].yaw + 72.0 * M_PI / 180.0;  
            waypoints_[6].yaw = waypoints_[3].yaw + 72.0 * M_PI / 180.0;
            waypoints_[7].yaw = waypoints_[3].yaw + 72.0 * M_PI / 180.0;

            initial_yaw_set_ = true;
            
            RCLCPP_INFO(this->get_logger(), 
                "[attitude callback] Initial yaw set to: %.1f°", waypoints_[0].yaw * 180.0 / M_PI);
        }
        
        // auto rpy = utilities::quatToRpy(Vector4d(
        //         current_attitude_.q[0], current_attitude_.q[1], 
        //         current_attitude_.q[2], current_attitude_.q[3]));
        
        // // Set initial yaw for the first waypoint
        // if (!trajectory_started_ && waypoints_.size() > 0) {
        //         waypoints_[0].yaw = rpy[2];
        // }

        RCLCPP_INFO(this->get_logger(), 
                "[attitude callback] Current yaw = %f°", rpy[2] * 180.0 / M_PI);
    }

    void activate_offboard()
    {
        if (offboard_counter_ == 10) {
            // Switch to Offboard mode
            VehicleCommand msg{};
            msg.param1 = 1;
            msg.param2 = 6;
            msg.command = VehicleCommand::VEHICLE_CMD_DO_SET_MODE;
            msg.target_system = 1;
            msg.target_component = 1;
            msg.source_system = 1;
            msg.source_component = 1;
            msg.from_external = true;
            msg.timestamp = this->get_clock()->now().nanoseconds() / 1000;
            vehicle_command_publisher_->publish(msg);

            // Arm the vehicle
            msg.param1 = 1.0;
            msg.param2 = 0.0;
            msg.command = VehicleCommand::VEHICLE_CMD_COMPONENT_ARM_DISARM;
            msg.target_system = 1;
            msg.target_component = 1;
            msg.source_system = 1;
            msg.source_component = 1;
            msg.from_external = true;
            msg.timestamp = this->get_clock()->now().nanoseconds() / 1000;
            vehicle_command_publisher_->publish(msg);

            offboard_active_ = true;
            trajectory_started_ = true;
            
            // Compute all trajectory segments
            compute_trajectory_segments();
            
            RCLCPP_INFO(this->get_logger(), "Offboard mode activated. Starting trajectory execution...");
        }

        // Publish offboard control mode
        OffboardControlMode msg{};
        msg.position = true;
        msg.velocity = true;
        msg.acceleration = true;
        msg.attitude = true;
        msg.body_rate = false;
        msg.timestamp = this->get_clock()->now().nanoseconds() / 1000;
        offboard_control_mode_publisher_->publish(msg);

        if (offboard_counter_ < 11) offboard_counter_++;
    }

    void compute_trajectory_segments()
    {
        segment_coefficients_.clear();
        
        for (size_t i = 0; i < waypoints_.size()-1; i++) {
            VectorXd coeffs = compute_segment_coefficients(i, i + 1);
            segment_coefficients_.push_back(coeffs);
        }
        
        RCLCPP_INFO(this->get_logger(), "Computed %zu trajectory segments", segment_coefficients_.size());
    }

    VectorXd compute_segment_coefficients(int start_idx, int end_idx)
    {
        const auto& wp_start = waypoints_[start_idx];
        const auto& wp_end = waypoints_[end_idx];
        double T = segment_durations_[start_idx];
        
        // Calculate the direction vector and distance
        Vector4d pos_i(wp_start.position.x(), wp_start.position.y(), wp_start.position.z(), wp_start.yaw);
        Vector4d pos_f(wp_end.position.x(), wp_end.position.y(), wp_end.position.z(), wp_end.yaw);
        
        // Handle yaw wraparound
        pos_f(3) = pos_i(3) + utilities::angleError(wp_end.yaw, wp_start.yaw);
        
        Vector4d e = pos_f - pos_i;

        // initial sdot
        double initial_velocity = this->final_velocity;
        // update s_f
        double s_f = e.norm();
        
        // Setup boundary conditions for smooth trajectory
        // Position: start at 0, end at s_f
        // Velocity: start at 0, end at 0 (except for intermediate waypoints)
        // Acceleration: start at 0, end at 0
        
        VectorXd b(6);
        Matrix<double, 6, 6> A;
        
        // For smooth continuous motion, we want non-zero velocity at intermediate points
        this->final_velocity = (end_idx < static_cast<int>(waypoints_.size()) - 1) ? s_f * 0.1 : 0.0;

        // std::cout << "v0 = " << initial_velocity << std::endl;
        // std::cout << "vf = " << this->final_velocity << std::endl;
        
        b << 0.0, initial_velocity, 0.0, s_f, this->final_velocity, 0.0;

        // std::cout << "b = " << b << std::endl;
        
        A << 0, 0, 0, 0, 0, 1,
             0, 0, 0, 0, 1, 0,
             0, 0, 0, 1, 0, 0,
             pow(T,5), pow(T,4), pow(T,3), pow(T,2), T, 1,
             5*pow(T,4), 4*pow(T,3), 3*pow(T,2), 2*T, 1, 0,
             20*pow(T,3), 12*pow(T,2), 6*T, 1, 0, 0;
        
        VectorXd x = A.inverse() * b;
        
        // Store additional information needed for trajectory computation
        VectorXd result(10); // 6 coefficients + 4 values for direction and scaling
        result.head(6) = x;
        result(6) = pos_i(0); result(7) = pos_i(1); result(8) = pos_i(2); result(9) = pos_i(3);
        // We'll store e and s_f separately or compute them on-the-fly
        
        return result;
    }

    void publish_trajectory_setpoint()
    {
        if (!offboard_active_ || !trajectory_started_) {
            return;
        }

        // Check if trajectory is complete
        if (trajectory_time_ > total_trajectory_time_) {
            RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 1000, 
                "Trajectory completed. Holding final position.");
            
            // Hold at final waypoint
            TrajectorySetpoint msg{};
            const auto& final_wp = waypoints_.back();
            msg.position = {static_cast<float>(final_wp.position.x()), 
                           static_cast<float>(final_wp.position.y()), 
                           static_cast<float>(final_wp.position.z())};
            msg.velocity = {0.0f, 0.0f, 0.0f};
            msg.acceleration = {0.0f, 0.0f, 0.0f};
            msg.yaw = static_cast<float>(final_wp.yaw);
            msg.timestamp = this->get_clock()->now().nanoseconds() / 1000;
            trajectory_setpoint_publisher_->publish(msg);
            return;
        }

        // Find current segment
        double segment_time = trajectory_time_;
        int segment_idx = 0;
        for (size_t i = 0; i < segment_durations_.size(); i++) {
            if (segment_time <= segment_durations_[i]) {
                segment_idx = i;
                break;
            }
            segment_time -= segment_durations_[i];
        }

        // Compute and publish trajectory setpoint for current segment
        if (segment_idx < static_cast<int>(segment_coefficients_.size())) {
            TrajectorySetpoint msg = compute_trajectory_setpoint(segment_idx, segment_time);
            trajectory_setpoint_publisher_->publish(msg);
            
            // Log progress
            if (current_segment_ != segment_idx) {
                current_segment_ = segment_idx;
                RCLCPP_INFO(this->get_logger(), "[publish trajectory setpoint] Moving to waypoint %d", segment_idx + 1);
            }
        }

        trajectory_time_ += dt_;
    }

    TrajectorySetpoint compute_trajectory_setpoint(int segment_idx, double t)
    {
        const VectorXd& coeffs = segment_coefficients_[segment_idx];
        
        // Extract polynomial coefficients
        VectorXd x = coeffs.head(6);
        
        // Get waypoint information for this segment
        const auto& wp_start = waypoints_[segment_idx];
        const auto& wp_end = waypoints_[segment_idx + 1];
        
        Vector4d pos_i(wp_start.position.x(), wp_start.position.y(), wp_start.position.z(), wp_start.yaw);
        Vector4d pos_f(wp_end.position.x(), wp_end.position.y(), wp_end.position.z(), wp_end.yaw);
        
        // Handle yaw wraparound
        pos_f(3) = pos_i(3) + utilities::angleError(wp_end.yaw, wp_start.yaw);
        
        Vector4d e = pos_f - pos_i;
        double s_f = e.norm();
        
        // Compute trajectory values using polynomial
        double s    = x(0) * std::pow(t, 5.0) 
                    + x(1) * std::pow(t, 4.0) 
                    + x(2) * std::pow(t, 3.0) 
                    + x(3) * std::pow(t, 2.0) 
                    + x(4) * t 
                    + x(5);
        
        double s_d  = 5.0 * x(0) * std::pow(t, 4.0) 
                    + 4.0 * x(1) * std::pow(t, 3.0) 
                    + 3.0 * x(2) * std::pow(t, 2.0) 
                    + 2.0 * x(3) * t 
                    + x(4);
        
        double s_dd = 20.0 * x(0) * std::pow(t, 3.0) 
                    + 12.0 * x(1) * std::pow(t, 2.0) 
                    + 6.0 * x(2) * t 
                    + x(3);
        
        // Convert to Cartesian coordinates
        Vector4d ref_pos = pos_i + s * e / s_f;
        Vector4d ref_vel = s_d * e / s_f;
        Vector4d ref_acc = s_dd * e / s_f;

        // if(t >= (segment_durations_[segment_idx]-dt_) && segment_idx<segment_durations_.size()){
        //     // store vf
        //     v0 = ref_vel;
        // }
        // else{
        //     v0 = {0,0,0,0};
        // }

        RCLCPP_INFO(this->get_logger(), 
                "[compute trajectory setpoint] Sending yaw_ref = %f°", ref_pos(3) * 180 / M_PI);
        RCLCPP_INFO(this->get_logger(), 
                "[compute trajectory setpoint] Sending yaw_speed = %frad/s", ref_vel(3));

        // // yaw interpolation
        // double yaw_i = wp_start.yaw;
        // double yaw_f = yaw_i + utilities::angleError(wp_end.yaw, wp_start.yaw);
        // double yaw_ref = yaw_i + (s / s_f) * (yaw_f - yaw_i);
        // RCLCPP_INFO(this->get_logger(), 
        //         "[compute trajectory setpoint] Sending yaw_ref = %f°", yaw_ref * 180 / M_PI);

        // Create trajectory setpoint message
        TrajectorySetpoint msg{};

        // msg.position = { (float)ref_pos_xyz.x(),
        //                 (float)ref_pos_xyz.y(),
        //                 (float)ref_pos_xyz.z() };

        // msg.yaw = (float)yaw_ref;
        msg.position = {static_cast<float>(ref_pos(0)), static_cast<float>(ref_pos(1)), static_cast<float>(ref_pos(2))};
        msg.velocity = {static_cast<float>(ref_vel(0)), static_cast<float>(ref_vel(1)), static_cast<float>(ref_vel(2))};
        msg.acceleration = {static_cast<float>(ref_acc(0)), static_cast<float>(ref_acc(1)), static_cast<float>(ref_acc(2))};
        msg.yaw = static_cast<float>(ref_pos(3));
        msg.yawspeed = static_cast<float>(ref_vel(3));  // specifica anche la vel
        msg.timestamp = this->get_clock()->now().nanoseconds() / 1000;
        
        return msg;
    }
};

int main(int argc, char *argv[])
{
    std::cout << "Starting Trajectory Planner node..." << std::endl;
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<TrajectoryPlanner>());
    rclcpp::shutdown();
    return 0;
}