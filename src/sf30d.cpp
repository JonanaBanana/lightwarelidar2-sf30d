//----------------------------------------------------------------------------------------------------------------------------------
// LightWare SF30/D ROS2 driver.
// Reads ASCII distance output from the sensor over USB and publishes as LaserScan.
// The sensor must be pre-configured (via LightWare Studio) with USB ASCII output enabled.
//----------------------------------------------------------------------------------------------------------------------------------
#include "common.h"
#include "lwNx.h"

#include <deque>
#include <numeric>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"

std::shared_ptr<rclcpp::Node> node;

// Reads one ASCII distance value (metres) terminated by '\n'.
// Returns -1.0 on failure after exhausting retries.
static float readDistanceAscii(lwSerialPort* port) {
	char line[64];
	int lineSize = 0;
	int tries = 0;

	while (tries < 40) {
		char c;
		if (port->readData((uint8_t*)&c, 1) == 1) {
			if (c == '\n') {
				line[lineSize] = 0;
				return static_cast<float>(atof(line));
			} else if (isdigit(c) || c == '.') {
				if (lineSize < static_cast<int>(sizeof(line)) - 1)
					line[lineSize++] = c;
				else
					lineSize = 0;
			}
		} else {
			++tries;
		}
	}
	return -1.0f;
}

int main(int argc, char** argv) {
	rclcpp::init(argc, argv);
	node = rclcpp::Node::make_shared("sf30d");

	std::string portName   = node->declare_parameter<std::string>("port", "/dev/ttyACM0");
	std::string frameId    = node->declare_parameter<std::string>("frame_id", "sf30d");
	int         windowSize = node->declare_parameter<int>("smoothing_window", 5);

	auto scanPub         = node->create_publisher<sensor_msgs::msg::LaserScan>("alt_raw", 10);
	auto scanSmoothedPub = node->create_publisher<sensor_msgs::msg::LaserScan>("alt_smoothed", 10);

	platformInit();
	lwSerialPort* serial = platformCreateSerialPort();
	// Baud rate is ignored for USB connections but required by the API.
	const int32_t baudRate = 115200;

	if (!serial->connect(portName.c_str(), baudRate)) {
		RCLCPP_ERROR(node->get_logger(), "Failed to connect on %s", portName.c_str());
		return 1;
	}

	RCLCPP_INFO(node->get_logger(), "Connected to SF30/D on %s (smoothing window: %d)", portName.c_str(), windowSize);

	// Pre-fill the fields that never change between measurements.
	sensor_msgs::msg::LaserScan scanMsg;
	scanMsg.header.frame_id = frameId;
	scanMsg.angle_min       = 0.0f;
	scanMsg.angle_max       = 0.0f;
	scanMsg.angle_increment = 0.0f;
	scanMsg.time_increment  = 0.0f;
	scanMsg.scan_time       = 0.0f;
	scanMsg.range_min       = 0.1f;
	scanMsg.range_max       = 200.0f;
	scanMsg.ranges.resize(1);

	std::deque<float> window;

	uint32_t readingCount  = 0;
	auto     lastStatusTime = node->now();

	while (rclcpp::ok()) {
		float distance = readDistanceAscii(serial);
		if (distance > 0.0f) {
			auto stamp = node->now();

			// Raw scan
			scanMsg.header.stamp = stamp;
			scanMsg.ranges[0]    = distance;
			scanPub->publish(scanMsg);

			// Smoothed scan via moving average over the window
			window.push_back(distance);
			if (static_cast<int>(window.size()) > windowSize)
				window.pop_front();

			float smoothed = std::accumulate(window.begin(), window.end(), 0.0f) / window.size();

			sensor_msgs::msg::LaserScan smoothedMsg = scanMsg;
			smoothedMsg.ranges[0] = smoothed;
			scanSmoothedPub->publish(smoothedMsg);

			++readingCount;

			double elapsed = (stamp - lastStatusTime).seconds();
			if (elapsed >= 2.0) {
				RCLCPP_INFO(node->get_logger(),
					"AGL  raw: %.2f m  smoothed: %.2f m  rate: %.1f Hz",
					distance, smoothed, readingCount / elapsed);
				readingCount   = 0;
				lastStatusTime = stamp;
			}
		}
		rclcpp::spin_some(node);
	}

	rclcpp::shutdown();
	return 0;
}
