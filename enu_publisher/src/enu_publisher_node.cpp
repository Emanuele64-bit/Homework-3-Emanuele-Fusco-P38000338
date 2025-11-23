#include <chrono>
#include <functional>
#include <memory>
#include <string>

#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/float32.hpp"
#include <px4_msgs/msg/vehicle_local_position.hpp>

using namespace std::chrono_literals;

class ENU_publisher : public rclcpp::Node
{
public:
  ENU_publisher()
  : Node("enu_publisher_node")
  {
    publisher_ = this->create_publisher<std_msgs::msg::Float32>("ENU_z", 10);


    rmw_qos_profile_t qos_profile = rmw_qos_profile_sensor_data;
		auto qos = rclcpp::QoS(rclcpp::QoSInitialization(qos_profile.history, 5), qos_profile);
    subscription_ = this->create_subscription<px4_msgs::msg::VehicleLocalPosition>("/fmu/out/vehicle_local_position", 
      qos, std::bind(&ENU_publisher::topic_callback, this, std::placeholders::_1));

  }

private:
  void topic_callback(const px4_msgs::msg::VehicleLocalPosition & msg)
  {
    RCLCPP_INFO(this->get_logger(), "Received NED z coordinate: %f", msg.z);
    this->ENU_z.data = - msg.z;
    RCLCPP_INFO(this->get_logger(), "Publishing ENU z coordinate: %f", ENU_z.data);
    publisher_->publish(this->ENU_z);
  }


  rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr publisher_;
  rclcpp::Subscription<px4_msgs::msg::VehicleLocalPosition>::SharedPtr subscription_;
  std_msgs::msg::Float32 ENU_z;
};

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<ENU_publisher>());
  rclcpp::shutdown();
  return 0;
}
