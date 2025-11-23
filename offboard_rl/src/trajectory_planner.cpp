// file: trajectory_planner_yaw_fix.cpp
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

struct SegmentCoefficients {
    VectorXd x_coeffs;   // Coefficients for x(t)
    VectorXd y_coeffs;   // Coefficients for y(t)
    VectorXd z_coeffs;   // Coefficients for z(t)
    VectorXd yaw_coeffs; // Coefficients for yaw(t)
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
        timer_offboard_ = this->create_wall_timer(20ms, std::bind(&TrajectoryPlanner::activate_offboard, this));
        timer_trajectory_publish_ = this->create_wall_timer(20ms, std::bind(&TrajectoryPlanner::publish_trajectory_setpoint, this));

        // Initialize trajectory with waypoints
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
    std::vector<SegmentCoefficients> segment_coefficients_;
    std::vector<double> segment_durations_;
    double total_trajectory_time_{0.0};
    
    // Timing
    const double dt_ = 0.02; // 20ms = 50Hz
    
    // Velocity smoothing factor (adjust between 0.0 - 1.0)
    const double velocity_smoothing_ = 0.1;

    void initialize_trajectory()
    {
        waypoints_.clear();
        
        // Starting point (will be set to current position)
        waypoints_.emplace_back(0.0, 0.0, 0.0, 0.0, 0.0);
        
        // Waypoint 1: Climb up
        waypoints_.emplace_back(0.0, 0.0, -5.0, 0.0, 8.0);
        
        // Waypoint 3: Move right
        waypoints_.emplace_back(0.0, 6.0, -5.0, 0.0, 16.0);
        
        // Waypoint 4: Move back
        waypoints_.emplace_back(-6.0, 8.0, -5.0, 0.0, 24.0);
        
        // Waypoint 5: Move diagonal
        waypoints_.emplace_back(-11.0, 3.0, -5.0, 0.0, 32.0);
        
        // Waypoint 6: Move right
        waypoints_.emplace_back(-6.0, -2.0, -5.0, 0.0, 40.0);
        
        // Waypoint 7: Return
        waypoints_.emplace_back(0.0, 0.0, -5.0, 0.0, 48.0);

        // Waypoint 3: Move right
        waypoints_.emplace_back(0.0, 0.0, -10.0, 0.0, 56.0);
        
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
        
        // Set initial position for the first waypoint
        if (!trajectory_started_ && waypoints_.size() > 0) {
            waypoints_[0].position.x() = current_position_.x;
            waypoints_[0].position.y() = current_position_.y;
            waypoints_[0].position.z() = current_position_.z;
        }
        
        RCLCPP_INFO(this->get_logger(), 
                "[position callback] Current x = %fm; y = %fm; z = %fm", 
                current_position_.x, current_position_.y, current_position_.z);
    }

    void vehicle_attitude_callback(const px4_msgs::msg::VehicleAttitude::SharedPtr msg)
    {
        current_attitude_ = *msg;
        auto rpy = utilities::quatToRpy(Vector4d(
            current_attitude_.q[0], current_attitude_.q[1], 
            current_attitude_.q[2], current_attitude_.q[3]));
        
        // Set initial yaw for the first waypoint and update all waypoints relatively
        if (!initial_yaw_set_ && waypoints_.size() > 0) {        
            waypoints_[0].yaw = rpy[2];
            
            // Update all other waypoints relative to initial angle
            waypoints_[1].yaw = waypoints_[0].yaw;
            waypoints_[2].yaw = waypoints_[1].yaw + 121.8 * M_PI / 180.0;   
            waypoints_[3].yaw = waypoints_[2].yaw + 72.0 * M_PI / 180.0;  
            waypoints_[4].yaw = waypoints_[3].yaw + 72.0 * M_PI / 180.0;  
            waypoints_[5].yaw = waypoints_[4].yaw + 72.0 * M_PI / 180.0;  
            waypoints_[6].yaw = waypoints_[5].yaw + 72.0 * M_PI / 180.0;
            waypoints_[7].yaw = waypoints_[6].yaw + 72.0 * M_PI / 180.0;

            initial_yaw_set_ = true;
            
            RCLCPP_INFO(this->get_logger(), 
                "[attitude callback] Initial yaw set to: %.1f°", waypoints_[0].yaw * 180.0 / M_PI);
        }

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
        // We want PX4 to accept yaw coming from trajectory_setpoint, so DO NOT set attitude = true.
        // Set attitude = false so that yaw field in trajectory_setpoint is used by PX4.
        msg.position = true;
        msg.velocity = true;
        msg.acceleration = false; // optional: false is fine, position+velocity is sufficient
        msg.attitude = false;     // <-- IMPORTANT: must be false to allow trajectory_setpoint.yaw to be used
        msg.body_rate = false;
        msg.timestamp = this->get_clock()->now().nanoseconds() / 1000;
        offboard_control_mode_publisher_->publish(msg);

        if (offboard_counter_ < 11) offboard_counter_++;
    }

    void compute_trajectory_segments()
    {
        segment_coefficients_.clear();
        
        for (size_t i = 0; i < waypoints_.size()-1; i++) {
            SegmentCoefficients coeffs = compute_segment_coefficients_cartesian(i, i + 1);
            segment_coefficients_.push_back(coeffs);
        }
        
        RCLCPP_INFO(this->get_logger(), "Computed %zu trajectory segments with continuous velocities", 
                    segment_coefficients_.size());
    }

    SegmentCoefficients compute_segment_coefficients_cartesian(int start_idx, int end_idx)
    {
        const auto& wp_start = waypoints_[start_idx];
        const auto& wp_end = waypoints_[end_idx];
        double T = segment_durations_[start_idx];
        
        SegmentCoefficients result;
        
        // Compute velocities at waypoints for smooth transitions
        Vector3d vel_start(0, 0, 0);
        Vector3d vel_end(0, 0, 0);
        double yaw_vel_start = 0.0;
        double yaw_vel_end = 0.0;
        
        // Calculate velocity at start waypoint based on adjacent segments
        if (start_idx > 0) {
            Vector3d e_prev = wp_start.position - waypoints_[start_idx-1].position;
            double T_prev = segment_durations_[start_idx-1];
            Vector3d vel_from_prev = e_prev / T_prev * velocity_smoothing_;
            
            // Limita la velocità basandoti sulla direzione del segmento corrente
            Vector3d e_curr = wp_end.position - wp_start.position;
            Vector3d dir_curr = e_curr.normalized();
            Vector3d dir_prev = e_prev.normalized();
            
            // Proietta la velocità precedente sulla direzione corrente
            double alignment = dir_prev.dot(dir_curr);
            vel_start = vel_from_prev * std::max(0.0, alignment);
            
            double yaw_prev = waypoints_[start_idx-1].yaw;
            double yaw_curr = wp_start.yaw;
            double yaw_diff = utilities::angleError(yaw_curr, yaw_prev);
            yaw_vel_start = yaw_diff / T_prev * velocity_smoothing_;
        }
        
        // Calculate velocity at end waypoint based on adjacent segments
        if (end_idx < static_cast<int>(waypoints_.size()) - 1) {
            Vector3d e_next = waypoints_[end_idx+1].position - wp_end.position;
            double T_next = segment_durations_[end_idx];
            Vector3d vel_from_next = e_next / T_next * velocity_smoothing_;
            
            // Limita la velocità basandoti sulla direzione del segmento corrente
            Vector3d e_curr = wp_end.position - wp_start.position;
            Vector3d dir_curr = e_curr.normalized();
            Vector3d dir_next = e_next.normalized();
            
            // Proietta la velocità successiva sulla direzione corrente
            double alignment = dir_curr.dot(dir_next);
            vel_end = vel_from_next * std::max(0.0, alignment);
            
            double yaw_curr = wp_end.yaw;
            double yaw_next = waypoints_[end_idx+1].yaw;
            double yaw_diff = utilities::angleError(yaw_next, yaw_curr);
            yaw_vel_end = yaw_diff / T_next * velocity_smoothing_;
        }
        
        // Limita le velocità a un valore massimo ragionevole
        double max_velocity = 3.0; // m/s - REGOLA QUESTO VALORE
        if (vel_start.norm() > max_velocity) {
            vel_start = vel_start.normalized() * max_velocity;
        }
        if (vel_end.norm() > max_velocity) {
            vel_end = vel_end.normalized() * max_velocity;
        }
        
        // Compute quintic polynomial for each coordinate (guarantees C2 continuity)
        result.x_coeffs = compute_quintic_polynomial(
            wp_start.position.x(), vel_start.x(), 0.0,
            wp_end.position.x(), vel_end.x(), 0.0, T);
        
        result.y_coeffs = compute_quintic_polynomial(
            wp_start.position.y(), vel_start.y(), 0.0,
            wp_end.position.y(), vel_end.y(), 0.0, T);
        
        result.z_coeffs = compute_quintic_polynomial(
            wp_start.position.z(), vel_start.z(), 0.0,
            wp_end.position.z(), vel_end.z(), 0.0, T);
        
        // Handle yaw with wraparound
        double yaw_start = wp_start.yaw;
        double yaw_end = yaw_start + utilities::angleError(wp_end.yaw, wp_start.yaw);
        
        double yaw_vel_curr = (yaw_end - yaw_start) / T * velocity_smoothing_;
        if (start_idx > 0) {
            yaw_vel_start = (yaw_vel_start + yaw_vel_curr) * 0.5;
        }
        if (end_idx < static_cast<int>(waypoints_.size()) - 1) {
            yaw_vel_end = (yaw_vel_end + yaw_vel_curr) * 0.5;
        }
        
        result.yaw_coeffs = compute_quintic_polynomial(
            yaw_start, yaw_vel_start, 0.0,
            yaw_end, yaw_vel_end, 0.0, T);
        
        return result;
    }

    VectorXd compute_quintic_polynomial(
        double p0, double v0, double a0,
        double pf, double vf, double af,
        double T)
    {
        // Quintic polynomial: p(t) = c0*t^5 + c1*t^4 + c2*t^3 + c3*t^2 + c4*t + c5
        // Boundary conditions:
        //   p(0) = p0,  v(0) = v0,  a(0) = a0
        //   p(T) = pf,  v(T) = vf,  a(T) = af
        
        VectorXd b(6);
        Matrix<double, 6, 6> A;
        
        b << p0, v0, a0, pf, vf, af;
        
        A << 0, 0, 0, 0, 0, 1,
             0, 0, 0, 0, 1, 0,
             0, 0, 0, 2, 0, 0,
             pow(T,5), pow(T,4), pow(T,3), pow(T,2), T, 1,
             5*pow(T,4), 4*pow(T,3), 3*pow(T,2), 2*T, 1, 0,
             20*pow(T,3), 12*pow(T,2), 6*T, 2, 0, 0;
        
        return A.inverse() * b;
    }

    void publish_trajectory_setpoint()
    {
        // Always publish a trajectory_setpoint at the publish rate to avoid PX4 failsafe.
        // If trajectory not started yet, publish a hold setpoint (current pos + current yaw).
        uint64_t now = this->get_clock()->now().nanoseconds() / 1000;

        if (!offboard_active_ || !trajectory_started_) {
            // publish hold setpoint so PX4 receives setpoints before switching to Offboard
            TrajectorySetpoint hold{};
            hold.position = {static_cast<float>(current_position_.x),
                             static_cast<float>(current_position_.y),
                             static_cast<float>(current_position_.z)};
            // compute current yaw from attitude quaternion (safe fallback to 0 if not available)
            float yaw = 0.0f;
            if (current_attitude_.q[0] != 0.0f || current_attitude_.q[1] != 0.0f ||
                current_attitude_.q[2] != 0.0f || current_attitude_.q[3] != 0.0f) {
                auto rpy = utilities::quatToRpy(Vector4d(
                    current_attitude_.q[0], current_attitude_.q[1],
                    current_attitude_.q[2], current_attitude_.q[3]));
                yaw = static_cast<float>(rpy[2]);
            }
            hold.yaw = yaw;
            hold.yawspeed = 0.0f;
            hold.timestamp = now;
            trajectory_setpoint_publisher_->publish(hold);
            return;
        }

        // From here: trajectory has started and we compute real setpoints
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
            msg.yawspeed = 0.0f; // ensure zero yaw speed when holding
            msg.timestamp = now;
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
                RCLCPP_INFO(this->get_logger(), "[publish trajectory setpoint] Moving to waypoint %d", 
                           segment_idx + 1);
            }
        }

        trajectory_time_ += dt_;
    }

    TrajectorySetpoint compute_trajectory_setpoint(int segment_idx, double t)
    {
        const auto& coeffs = segment_coefficients_[segment_idx];
        
        // Lambda function to evaluate polynomial and its derivatives
        auto eval_poly = [](const VectorXd& c, double t, int derivative) -> double {
            if (derivative == 0) {
                // Position: p(t) = c0*t^5 + c1*t^4 + c2*t^3 + c3*t^2 + c4*t + c5
                return c(0)*pow(t,5) + c(1)*pow(t,4) + c(2)*pow(t,3) + 
                       c(3)*pow(t,2) + c(4)*t + c(5);
            } else if (derivative == 1) {
                // Velocity: v(t) = 5*c0*t^4 + 4*c1*t^3 + 3*c2*t^2 + 2*c3*t + c4
                return 5*c(0)*pow(t,4) + 4*c(1)*pow(t,3) + 3*c(2)*pow(t,2) + 
                       2*c(3)*t + c(4);
            } else {  // derivative == 2
                // Acceleration: a(t) = 20*c0*t^3 + 12*c1*t^2 + 6*c2*t + 2*c3
                return 20*c(0)*pow(t,3) + 12*c(1)*pow(t,2) + 6*c(2)*t + 2*c(3);
            }
        };
        
        TrajectorySetpoint msg{};
        
        // Evaluate position for each coordinate
        msg.position[0] = static_cast<float>(eval_poly(coeffs.x_coeffs, t, 0));
        msg.position[1] = static_cast<float>(eval_poly(coeffs.y_coeffs, t, 0));
        msg.position[2] = static_cast<float>(eval_poly(coeffs.z_coeffs, t, 0));
        
        // Evaluate velocity for each coordinate
        msg.velocity[0] = static_cast<float>(eval_poly(coeffs.x_coeffs, t, 1));
        msg.velocity[1] = static_cast<float>(eval_poly(coeffs.y_coeffs, t, 1));
        msg.velocity[2] = static_cast<float>(eval_poly(coeffs.z_coeffs, t, 1));
        
        // Evaluate acceleration for each coordinate
        msg.acceleration[0] = static_cast<float>(eval_poly(coeffs.x_coeffs, t, 2));
        msg.acceleration[1] = static_cast<float>(eval_poly(coeffs.y_coeffs, t, 2));
        msg.acceleration[2] = static_cast<float>(eval_poly(coeffs.z_coeffs, t, 2));
        
        // Evaluate yaw
        msg.yaw = static_cast<float>(eval_poly(coeffs.yaw_coeffs, t, 0));
        msg.yawspeed = static_cast<float>(eval_poly(coeffs.yaw_coeffs, t, 1));
        
        msg.timestamp = this->get_clock()->now().nanoseconds() / 1000;
        
        RCLCPP_INFO(this->get_logger(), 
                "[compute trajectory setpoint] yaw=%.1f° yaw_speed=%.2frad/s", 
                msg.yaw * 180.0 / M_PI, msg.yawspeed);
        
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
