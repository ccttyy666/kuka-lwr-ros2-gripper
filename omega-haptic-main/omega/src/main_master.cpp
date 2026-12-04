#include <sstream>
#include "../include/omega/omega_device.hpp"
#include <vector>

void CheckAvailableDevices(int &devs);

int main (int argc, char** argv) {
    rclcpp::init(argc, argv);
    auto n = std::make_shared<rclcpp::Node>("omega");

    int devs = 0;
    CheckAvailableDevices(devs);

    // Declare device pointers

    std::vector<OmegaDevice*> omega(devs);

    // Run devces
    for (int i = 0; i < devs; i++) {
        std::stringstream dev_names;
        dev_names << "omega" << i;
        omega[i] = new OmegaDevice(n, dev_names.str());
    }
    rclcpp::spin(n);
    RCLCPP_INFO(rclcpp::get_logger("Omega"), "Shutting down ...");
    rclcpp::shutdown();

    for (int i = 0; i < devs; i++) {
        if (dhdClose((char)i) < 0) {
            RCLCPP_ERROR(rclcpp::get_logger("Omega"),"%s\n", dhdErrorGetLastStr());
        } else {
            RCLCPP_INFO(rclcpp::get_logger("Omega"), "Device %i closed.", i);
        }
        delete omega[i];
    }
    
    return 0;
}

// This function checks for available devices
void CheckAvailableDevices(int &devs) {

    while (rclcpp::ok() && devs == 0) {
        for (int i = 0; i < 2; i++) {
            if (drdOpenID((char)i) > -1)
                devs = i + 1;
        }
        rclcpp::Rate r(0.5);
        r.sleep();
        RCLCPP_INFO(rclcpp::get_logger("Sigma"), "Looking for devices ...");
    }
    RCLCPP_INFO(rclcpp::get_logger("Sigma"), "Found %i device(s)", devs);
}