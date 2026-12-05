// Re-stamps every incoming Image with the ROS time it arrived, republishes it, and republishes
// the latest CameraInfo with the same header, so that:
//  - consumers using exact-time sync (image_transport CameraSubscriber, e.g. apriltag_ros) get
//    matching pairs even when the simulator stamps the two topics differently;
//  - detections are on the same clock as PX4 (the uXRCE-DDS bridge converts PX4 timestamps to
//    ROS time). Isaac Sim stamps images with sim time, which runs slower than wall time.
// The delay between exposure and arrival is calibrated separately (camera_delay_us,
// scripts/check_time_sync.py).

#include <memory>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>

using sensor_msgs::msg::CameraInfo;
using sensor_msgs::msg::Image;

class CameraInfoSync : public rclcpp::Node
{
public:
	CameraInfoSync() : Node("camera_info_sync")
	{
		const auto qos = rclcpp::SensorDataQoS();
		info_pub_ = create_publisher<CameraInfo>("camera_info_out", qos);
		image_pub_ = create_publisher<Image>("image_out", qos);

		info_sub_ = create_subscription<CameraInfo>(
			"camera_info_in", qos,
			[this](CameraInfo::ConstSharedPtr msg) { latest_info_ = msg; });

		image_sub_ = create_subscription<Image>(
			"image", qos,
			[this](Image::UniquePtr img) {
				const auto arrival = now();  // take the time first, before any copying
				if (!latest_info_) {
					RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
						"Got image but no camera_info yet");
					return;
				}
				img->header.stamp = arrival;

				auto info = std::make_unique<CameraInfo>(*latest_info_);
				info->header = img->header;
				info_pub_->publish(std::move(info));
				image_pub_->publish(std::move(img));
			});
	}

private:
	rclcpp::Publisher<CameraInfo>::SharedPtr info_pub_;
	rclcpp::Publisher<Image>::SharedPtr image_pub_;
	rclcpp::Subscription<CameraInfo>::SharedPtr info_sub_;
	rclcpp::Subscription<Image>::SharedPtr image_sub_;
	CameraInfo::ConstSharedPtr latest_info_;
};

int main(int argc, char * argv[])
{
	rclcpp::init(argc, argv);
	rclcpp::spin(std::make_shared<CameraInfoSync>());
	rclcpp::shutdown();
	return 0;
}
