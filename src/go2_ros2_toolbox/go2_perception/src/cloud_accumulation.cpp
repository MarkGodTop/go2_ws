#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <deque>
#include <functional>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "sensor_msgs/msg/point_field.hpp"

namespace
{

struct FilteredFrame
{
  std::vector<uint8_t> data;
  uint32_t width{0};
  uint32_t point_step{0};
};

bool findZOffset(const sensor_msgs::msg::PointCloud2 & msg, uint32_t & z_offset)
{
  for (const auto & field : msg.fields) {
    if (field.name == "z" &&
      field.datatype == sensor_msgs::msg::PointField::FLOAT32 &&
      field.offset + sizeof(float) <= msg.point_step)
    {
      z_offset = field.offset;
      return true;
    }
  }
  return false;
}

}  // namespace

class CloudAccumulationNode : public rclcpp::Node
{
public:
  CloudAccumulationNode()
  : Node("cloud_accumulations")
  {
    max_clouds_ = this->declare_parameter<int>("max_clouds", 3);
    min_z_ = this->declare_parameter<double>("min_z", 0.2);
    max_z_ = this->declare_parameter<double>("max_z", 1.0);

    if (max_clouds_ < 1) {
      RCLCPP_WARN(this->get_logger(), "max_clouds=%d invalid; clamping to 1.", max_clouds_);
      max_clouds_ = 1;
    }
    if (min_z_ > max_z_) {
      RCLCPP_WARN(this->get_logger(), "min_z (%.2f) > max_z (%.2f); swapping.", min_z_, max_z_);
      std::swap(min_z_, max_z_);
    }

    rclcpp::QoS pub_qos = rclcpp::SensorDataQoS();
    pub_qos.reliable();
    pub_ = this->create_publisher<sensor_msgs::msg::PointCloud2>("cloud", pub_qos);

    sub_ = this->create_subscription<sensor_msgs::msg::PointCloud2>(
      "/utlidar/cloud_deskewed",
      rclcpp::SensorDataQoS(),
      std::bind(&CloudAccumulationNode::cloudCallback, this, std::placeholders::_1));

    RCLCPP_INFO(
      this->get_logger(),
      "cloud_accumulation ready (event-driven): max_clouds=%d, z=[%.2f, %.2f]",
      max_clouds_, min_z_, max_z_);
  }

private:
  void cloudCallback(const sensor_msgs::msg::PointCloud2::ConstSharedPtr cloud_msg)
  {
    if (!cloud_msg || cloud_msg->point_step == 0) {
      return;
    }

    uint32_t z_offset = 0;
    if (!findZOffset(*cloud_msg, z_offset)) {
      RCLCPP_WARN_THROTTLE(
        this->get_logger(), *this->get_clock(), 5000,
        "Incoming PointCloud2 missing FLOAT32 'z' field; skipping frame.");
      return;
    }

    const uint32_t point_step = cloud_msg->point_step;
    const size_t declared_points =
      static_cast<size_t>(cloud_msg->width) * static_cast<size_t>(cloud_msg->height);
    const size_t available_points = cloud_msg->data.size() / point_step;
    const size_t total_points = std::min(declared_points, available_points);

    FilteredFrame frame;
    frame.point_step = point_step;
    frame.data.reserve(total_points * point_step);

    const uint8_t * raw = cloud_msg->data.data();
    for (size_t i = 0; i < total_points; ++i) {
      const uint8_t * pt = raw + i * point_step;
      float z = 0.0f;
      std::memcpy(&z, pt + z_offset, sizeof(float));
      if (std::isfinite(z) && z >= min_z_ && z <= max_z_) {
        frame.data.insert(frame.data.end(), pt, pt + point_step);
        frame.width++;
      }
    }

    if (!window_.empty() && window_.back().point_step != point_step) {
      window_.clear();
    }
    window_.push_back(std::move(frame));
    while (window_.size() > static_cast<size_t>(max_clouds_)) {
      window_.pop_front();
    }

    uint32_t total_width = 0;
    size_t total_bytes = 0;
    for (const auto & f : window_) {
      total_width += f.width;
      total_bytes += f.data.size();
    }

    sensor_msgs::msg::PointCloud2 out;
    out.header.frame_id = cloud_msg->header.frame_id.empty() ? "odom" : cloud_msg->header.frame_id;
    // Stamp with host clock because /utlidar/cloud_deskewed lags Jetson system time (~1307 s).
    out.header.stamp = this->get_clock()->now();
    out.height = 1;
    out.width = total_width;
    out.is_dense = false;
    out.is_bigendian = cloud_msg->is_bigendian;
    out.fields = cloud_msg->fields;
    out.point_step = point_step;
    out.row_step = static_cast<uint32_t>(total_bytes);
    out.data.reserve(total_bytes);
    for (const auto & f : window_) {
      out.data.insert(out.data.end(), f.data.begin(), f.data.end());
    }

    pub_->publish(out);
  }

  int max_clouds_{3};
  double min_z_{0.2};
  double max_z_{1.0};
  std::deque<FilteredFrame> window_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr sub_;
};

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<CloudAccumulationNode>());
  rclcpp::shutdown();
  return 0;
}
