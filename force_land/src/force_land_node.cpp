#include <iostream>
#include <rclcpp/rclcpp.hpp>
#include <px4_msgs/msg/vehicle_local_position.hpp>
#include <px4_msgs/msg/vehicle_command.hpp>
#include <px4_msgs/msg/vehicle_land_detected.hpp>
#include <px4_msgs/msg/vehicle_status.hpp>

using namespace std::chrono_literals;

class ForceLand : public rclcpp::Node
{
	public:
	ForceLand() : Node("force_land"), need_land(false), land_already_triggered(false), is_landed(false), command_recently_sent(false), rtl_mode_active(false), current_nav_state(0), rtl_command_failed(false)
	{
		rmw_qos_profile_t qos_profile = rmw_qos_profile_sensor_data;
		auto qos = rclcpp::QoS(rclcpp::QoSInitialization(qos_profile.history, 5), qos_profile);

		// Subscriber per posizione (altezza)
		position_subscription_ = this->create_subscription<px4_msgs::msg::VehicleLocalPosition>("/fmu/out/vehicle_local_position",
		qos, std::bind(&ForceLand::height_callback, this, std::placeholders::_1));
		
		// Subscriber per land detection
		land_subscription_ = this->create_subscription<px4_msgs::msg::VehicleLandDetected>("/fmu/out/vehicle_land_detected",
		qos, std::bind(&ForceLand::land_detected_callback, this, std::placeholders::_1));
		
		// Subscriber per vehicle status (modalità di volo)
		status_subscription_ = this->create_subscription<px4_msgs::msg::VehicleStatus>("/fmu/out/vehicle_status",
		qos, std::bind(&ForceLand::status_callback, this, std::placeholders::_1));
		
		// Publisher per comandi
		publisher_ = this->create_publisher<px4_msgs::msg::VehicleCommand>("/fmu/in/vehicle_command", 10);

		timer_ = this->create_wall_timer(10ms, std::bind(&ForceLand::activate_switch, this));
		
		std::cout << "ForceLand node initialized with one-shot landing protection" << std::endl;
	}

	private:
	rclcpp::Subscription<px4_msgs::msg::VehicleLocalPosition>::SharedPtr position_subscription_;
	rclcpp::Subscription<px4_msgs::msg::VehicleLandDetected>::SharedPtr land_subscription_;
	rclcpp::Subscription<px4_msgs::msg::VehicleStatus>::SharedPtr status_subscription_;
	rclcpp::Publisher<px4_msgs::msg::VehicleCommand>::SharedPtr publisher_;

	rclcpp::TimerBase::SharedPtr timer_;

	bool need_land;
	bool land_already_triggered;  // Flag per impedire retriggering
	bool is_landed;              // Stato di atterraggio dal sensore
	std::chrono::steady_clock::time_point command_sent_time;  // Timestamp del comando inviato
	bool command_recently_sent;   // Flag per dare tempo al comando di essere eseguito
	bool rtl_mode_active;        // Flag per monitorare se siamo in modalità RTL/Land
	uint8_t current_nav_state;   // Stato di navigazione corrente
	bool rtl_command_failed;     // Flag per tracciare se il comando RTL è fallito

	void send_land_command()
	{
		std::cout << "🚨 Trying direct LAND command as backup..." << std::endl;
		
		auto command = px4_msgs::msg::VehicleCommand();
		command.timestamp = std::chrono::duration_cast<std::chrono::microseconds>(
			std::chrono::steady_clock::now().time_since_epoch()).count();
		command.command = px4_msgs::msg::VehicleCommand::VEHICLE_CMD_NAV_LAND;
		command.target_system = 1;
		command.target_component = 1;
		command.source_system = 1;
		command.source_component = 1;
		command.confirmation = 0;
		command.from_external = true;
		
		// Parametri per LAND command
		command.param1 = 0.0;    // Abort Alt (not used)
		command.param2 = 0.0;    // Land mode (0 = normal landing)
		command.param3 = 0.0;    // Reserved
		command.param4 = 0.0;    // Target yaw angle (not used)
		command.param5 = 0.0;    // Latitude (use current)
		command.param6 = 0.0;    // Longitude (use current) 
		command.param7 = 0.0;    // Altitude (use current)
		
		this->publisher_->publish(command);
		std::cout << "✅ Direct LAND Command sent as backup (ID: " << (int)command.command << ")" << std::endl;
	}

	void height_callback(const px4_msgs::msg::VehicleLocalPosition::UniquePtr msg) 
	{
		float z_ = -msg->z;
		std::cout << "Current drone height: " << z_ << " meters" <<  std::endl;
		
		// Controllo altezza con logica one-shot migliorata
		std::cout << "DEBUG: z_=" << z_ << ", land_already_triggered=" << (land_already_triggered ? "TRUE" : "FALSE") 
				  << ", command_recently_sent=" << (command_recently_sent ? "TRUE" : "FALSE") << std::endl;
		
		if(z_ > 20.0f && !land_already_triggered && !command_recently_sent)
		{
			std::cout << "*** HEIGHT THRESHOLD 20m EXCEEDED (" << z_ << "m) - TRIGGERING EMERGENCY RTL! ***" << std::endl;
			need_land = true;
		}
		else if(z_ > 20.0f && land_already_triggered)
		{
			// One-shot protection attiva: nessun comando di atterraggio verrà inviato
			std::cout << "🔒 ONE-SHOT PROTECTION ACTIVE: Height " << z_ << "m > 20m threshold, but emergency landing already triggered and overridden." << std::endl;
			std::cout << "    Emergency landing system DISABLED until vehicle lands completely." << std::endl;
		}
		else if(z_ > 20.0f && command_recently_sent)
		{
			// Comando recentemente inviato, monitoraggio in corso
			auto now = std::chrono::steady_clock::now();
			auto elapsed = std::chrono::duration_cast<std::chrono::seconds>(now - command_sent_time).count();
			
			if(elapsed >= 10)  // Timeout più lungo
			{
				std::cout << "RTL command timeout (10s). Either PX4 ignored command or landing in progress." << std::endl;
				if(!rtl_mode_active && !is_landed)
				{
					if(!rtl_command_failed)
					{
						std::cout << "RTL command failed. Trying direct LAND command..." << std::endl;
						send_land_command();
						rtl_command_failed = true;
						command_sent_time = std::chrono::steady_clock::now(); // Reset timer for LAND command
					}
					else
					{
						std::cout << "Both RTL and LAND commands failed. Activating one-shot protection." << std::endl;
						land_already_triggered = true;
						command_recently_sent = false;
					}
				}
				else
				{
					command_recently_sent = false;
				}
			}
			else if(rtl_mode_active)
			{
				std::cout << "RTL active - drone is landing automatically (elapsed: " << elapsed << "s)" << std::endl;
			}
			else
			{
				std::cout << "RTL command sent " << elapsed << "s ago. Monitoring for manual override..." << std::endl;
			}
		}

		return;
	}

	void land_detected_callback(const px4_msgs::msg::VehicleLandDetected::UniquePtr msg)
	{
		bool was_landed = is_landed;
		is_landed = msg->landed;
		
		// Reset del flag quando il drone è completamente atterrato
		if(is_landed && !was_landed)
		{
			std::cout << "*** VEHICLE LANDED DETECTED - Resetting all emergency triggers ***" << std::endl;
			std::cout << "🔓 ONE-SHOT PROTECTION RESET: Emergency landing system re-enabled for next flight" << std::endl;
			land_already_triggered = false;  // Reset: ora il sistema può retriggering
			command_recently_sent = false;   // Reset anche il flag di comando recente
			rtl_command_failed = false;      // Reset del flag RTL fallito
		}
		else if(!is_landed && was_landed)
		{
			std::cout << "*** VEHICLE TAKEOFF DETECTED ***" << std::endl;
		}
		
		std::cout << "Land status: landed=" << (msg->landed ? "true" : "false") 
				  << ", ground_contact=" << (msg->ground_contact ? "true" : "false") 
				  << ", maybe_landed=" << (msg->maybe_landed ? "true" : "false") << std::endl;
	}

	void status_callback(const px4_msgs::msg::VehicleStatus::UniquePtr msg)
	{
		uint8_t new_nav_state = msg->nav_state;
		
		// Debug: mostra stato corrente del veicolo
		std::cout << "Vehicle status - nav_state: " << (int)new_nav_state 
				  << ", arming_state: " << (int)msg->arming_state 
				  << ", system_type: " << (int)msg->system_type << std::endl;
		
		// Verifica se siamo in modalità Land automatico
		bool was_rtl_active = rtl_mode_active;
		rtl_mode_active = (new_nav_state == px4_msgs::msg::VehicleStatus::NAVIGATION_STATE_AUTO_LAND ||
						  new_nav_state == px4_msgs::msg::VehicleStatus::NAVIGATION_STATE_AUTO_RTL);
		
		// Se avevamo inviato un comando LAND e ora NON siamo più in LAND mode...
		if(command_recently_sent && was_rtl_active && !rtl_mode_active && !is_landed)
		{
			std::cout << "🔒 MANUAL OVERRIDE DETECTED! Pilot retook control during LAND. Activating one-shot protection." << std::endl;
			std::cout << "⚠️  EMERGENCY LANDING DISABLED until vehicle lands completely!" << std::endl;
			land_already_triggered = true;  // ORA attivamo la protezione one-shot
			command_recently_sent = false;
		}
		// Se siamo entrati in modalità LAND dopo il nostro comando
		else if(command_recently_sent && !was_rtl_active && rtl_mode_active)
		{
			std::cout << "✅ LAND mode activated successfully. Command accepted by PX4." << std::endl;
		}
		
		// Debug: mostra cambio di stato
		if(new_nav_state != current_nav_state)
		{
			std::cout << "Navigation state changed: " << (int)current_nav_state << " -> " << (int)new_nav_state 
					  << " (RTL active: " << (rtl_mode_active ? "true" : "false") << ")" << std::endl;
			current_nav_state = new_nav_state;
		}
	}

	void activate_switch()
	{
		if(need_land)
		{
			std::cout << "🚨🚨🚨 EMERGENCY RTL MODE ACTIVATION 🚨🚨🚨" << std::endl;
			
			auto command = px4_msgs::msg::VehicleCommand();
			command.timestamp = std::chrono::duration_cast<std::chrono::microseconds>(
				std::chrono::steady_clock::now().time_since_epoch()).count();
			command.command = px4_msgs::msg::VehicleCommand::VEHICLE_CMD_NAV_RETURN_TO_LAUNCH;
			command.target_system = 1;
			command.target_component = 1;
			command.source_system = 1;
			command.source_component = 1;
			command.confirmation = 0;
			command.from_external = true;
			
			// Parametri per RTL (Return to Launch)
			command.param1 = 0.0;    // Reserved
			command.param2 = 0.0;    // Reserved  
			command.param3 = 0.0;    // Reserved
			command.param4 = 0.0;    // Reserved
			command.param5 = 0.0;    // Reserved
			command.param6 = 0.0;    // Reserved
			command.param7 = 0.0;    // Reserved
			
			this->publisher_->publish(command);
			
			std::cout << "✅ RTL Command published with timestamp: " << command.timestamp << std::endl;
			std::cout << "Command ID: " << (int)command.command << " (VEHICLE_CMD_NAV_RETURN_TO_LAUNCH)" << std::endl;
			
			need_land = false;
			command_recently_sent = true;  // Diamo tempo per l'esecuzione
			command_sent_time = std::chrono::steady_clock::now();
			
			std::cout << "⏱️  RTL command sent. Monitoring for PX4 response and manual override..." << std::endl;
		}
	}
};

int main(int argc, char *argv[])
{
	std::cout << "=== STARTING ENHANCED FORCE LAND NODE ===" << std::endl;
	std::cout << "Features: One-shot emergency landing with manual override protection" << std::endl;
	std::cout << "Threshold: 20 meters altitude" << std::endl;
	std::cout << "Reset condition: Complete vehicle landing detected" << std::endl;
	
	rclcpp::init(argc, argv);
	
	auto node = std::make_shared<ForceLand>();
	
	try {
		rclcpp::spin(node);
	} catch (const std::exception& e) {
		std::cerr << "Exception in force_land node: " << e.what() << std::endl;
	}
	
	rclcpp::shutdown();
	std::cout << "Force land node terminated." << std::endl;
	return 0;
}