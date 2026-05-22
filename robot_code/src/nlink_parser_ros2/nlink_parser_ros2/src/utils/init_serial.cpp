#include "init_serial.h"
#include <yaml-cpp/yaml.h>
#include <yaml-cpp/exceptions.h>
#include "rclcpp/rclcpp.hpp"
#include <iostream>
#include <fstream>
#include <string>
#include <vector>
/*
void enumerate_ports() {
  auto devices_found = serial::list_ports();
  auto iter = devices_found.begin();
  while (iter != devices_found.end()) {
    serial::PortInfo device = *iter++;

    printf("(%s, %s, %s)\n", device.port.c_str(), device.description.c_str(),
           device.hardware_id.c_str());
  }
  std::string test;
  test.clear();
}
*/

bool initSerial(serial::Serial *serial, char *param_file_path)
{
  try
  {
    YAML::Node port_config = YAML::LoadFile(param_file_path)["port_config"];
    YAML::const_iterator it = port_config.begin();
    std::map<std::string, std::string> port_config_dict;
    for (; it != port_config.end(); ++it)
    {
        auto key = it->first.as<std::string>();
        port_config_dict[key] = it->second.as<std::string>();
    }

    std::string baudrate;
    auto search = port_config_dict.find("baudrate");
    if(search==port_config_dict.end()){
      baudrate = "921600";
    } else {
      baudrate = search->second;    
    }

    // List of ports to try (in order of preference)
    std::vector<std::string> ports_to_try = {
      "/dev/ttyCH343USB0",  // CH343 driver (RTK)
      "/dev/ttyUSB0",       // Standard USB-Serial
      "/dev/ttyUSB1",
      "/dev/RTK"
      "/dev/stm32_1"
    };

    // If a specific port is configured, try it first
    search = port_config_dict.find("port_name");
    if(search != port_config_dict.end() && !search->second.empty()){
      // Insert configured port at the beginning
      ports_to_try.insert(ports_to_try.begin(), search->second);
    }

    serial->setBaudrate(static_cast<uint32_t>(std::stoi(baudrate)));
    auto timeout = serial::Timeout::simpleTimeout(10);
    serial->setTimeout(timeout);

    // Try each port until one works
    for (const auto& port_name : ports_to_try) {
      try {
        std::cout << "Trying to open serial port: " << port_name << " baud rate: " << baudrate << std::endl;
        serial->setPort(port_name);
        serial->open();

        if (serial->isOpen()) {
          std::cout << "Serial port " << port_name << " opened successfully." << std::endl;
          return true;
        }
      } catch (const std::exception &e) {
        std::cout << "Could not open " << port_name << ": " << e.what() << std::endl;
        // Continue to next port
      }
    }

    // If we get here, no port worked
    std::cout << "Failed to open any serial port. Tried: ";
    for (const auto& p : ports_to_try) std::cout << p << " ";
    std::cout << std::endl;
    exit(EXIT_FAILURE);
  }
  catch (const YAML::BadFile &e){
    std::cout<< "Exception raised: parameter file ["<< param_file_path <<"] missing"<<std::endl;  
    exit(EXIT_FAILURE);
  }
  catch (const std::exception &e)
  {
    std::cout<< "Exception raised : "<<e.what()<<std::endl;
    exit(EXIT_FAILURE);
  }
}
