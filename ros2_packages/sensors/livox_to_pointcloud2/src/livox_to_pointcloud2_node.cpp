// Converts Livox CustomMsg (/livox/lidar) to sensor_msgs/PointCloud2
// (/livox/points) for visualization (RViz) only. The driver keeps publishing
// CustomMsg, which is what FAST-LIO consumes and what should be recorded.
//
// Output fields (point_step = 24 bytes):
//   x, y, z (float32), intensity (float32, = reflectivity),
//   tag (uint8), line (uint8), offset_time (uint32, ns from header stamp)

#include <cstring>
#include <memory>
#include <string>
#include <vector>

#include "livox_ros_driver2/msg/custom_msg.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "sensor_msgs/msg/point_field.hpp"

namespace
{
constexpr uint32_t kPointStep = 24;

sensor_msgs::msg::PointField field(const std::string & name, uint32_t offset, uint8_t datatype)
{
  sensor_msgs::msg::PointField f;
  f.name = name;
  f.offset = offset;
  f.datatype = datatype;
  f.count = 1;
  return f;
}
}  // namespace

class LivoxToPointCloud2 : public rclcpp::Node
{
public:
  explicit LivoxToPointCloud2(const rclcpp::NodeOptions & options = rclcpp::NodeOptions())
  : Node("livox_to_pointcloud2", options)
  {
    const auto input_topic = declare_parameter<std::string>("input_topic", "/livox/lidar");
    const auto output_topic = declare_parameter<std::string>("output_topic", "/livox/points");
    // Empty keeps the driver's frame_id (livox_frame).
    frame_id_ = declare_parameter<std::string>("frame_id", "");
    // Skip conversion when nobody is listening (saves CPU during collection).
    lazy_ = declare_parameter<bool>("lazy", true);

    using sensor_msgs::msg::PointField;
    fields_ = {
      field("x", 0, PointField::FLOAT32),
      field("y", 4, PointField::FLOAT32),
      field("z", 8, PointField::FLOAT32),
      field("intensity", 12, PointField::FLOAT32),
      field("tag", 16, PointField::UINT8),
      field("line", 17, PointField::UINT8),
      field("offset_time", 20, PointField::UINT32),
    };

    // Reliable output: RViz's PointCloud2 display subscribes Reliable by
    // default and would not connect to a best-effort publisher.
    pub_ = create_publisher<sensor_msgs::msg::PointCloud2>(output_topic, rclcpp::QoS(5).reliable());
    // Best-effort input is compatible with both reliable and best-effort drivers.
    sub_ = create_subscription<livox_ros_driver2::msg::CustomMsg>(
      input_topic, rclcpp::SensorDataQoS(),
      [this](livox_ros_driver2::msg::CustomMsg::ConstSharedPtr msg) {convert(*msg);});

    RCLCPP_INFO(
      get_logger(), "Converting %s (CustomMsg) -> %s (PointCloud2)%s",
      input_topic.c_str(), output_topic.c_str(), lazy_ ? " [lazy]" : "");
  }

private:
  void convert(const livox_ros_driver2::msg::CustomMsg & in)
  {
    if (lazy_ && pub_->get_subscription_count() == 0 &&
      pub_->get_intra_process_subscription_count() == 0)
    {
      return;
    }

    auto out = std::make_unique<sensor_msgs::msg::PointCloud2>();
    out->header = in.header;
    if (!frame_id_.empty()) {
      out->header.frame_id = frame_id_;
    }
    // Trust points.size(), not point_num, to never read past the array.
    const size_t n = in.points.size();
    out->height = 1;
    out->width = static_cast<uint32_t>(n);
    out->fields = fields_;
    out->is_bigendian = false;
    out->point_step = kPointStep;
    out->row_step = kPointStep * out->width;
    out->is_dense = true;
    out->data.resize(static_cast<size_t>(out->row_step), 0);

    uint8_t * dst = out->data.data();
    for (size_t i = 0; i < n; ++i, dst += kPointStep) {
      const auto & p = in.points[i];
      const float intensity = static_cast<float>(p.reflectivity);
      std::memcpy(dst + 0, &p.x, 4);
      std::memcpy(dst + 4, &p.y, 4);
      std::memcpy(dst + 8, &p.z, 4);
      std::memcpy(dst + 12, &intensity, 4);
      dst[16] = p.tag;
      dst[17] = p.line;
      std::memcpy(dst + 20, &p.offset_time, 4);
    }
    pub_->publish(std::move(out));
  }

  std::string frame_id_;
  bool lazy_{true};
  std::vector<sensor_msgs::msg::PointField> fields_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_;
  rclcpp::Subscription<livox_ros_driver2::msg::CustomMsg>::SharedPtr sub_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<LivoxToPointCloud2>());
  rclcpp::shutdown();
  return 0;
}
