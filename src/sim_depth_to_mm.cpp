// Copyright 2026 Team SOBITS. BSD-3-Clause, see LICENSE.
//
// sim_depth_to_mm: a simulator's 32FC1 depth (metres) republished as the real drivers publish
// it, 16UC1 millimetres with 0 where the camera gives no reading (outside its range
// [min_m, max_m]). The simulators cannot clip depth per camera without clipping colour too
// (MuJoCo has one near/far for all cameras, Isaac one per camera prim for colour and depth
// alike), so the range is applied here, after rendering.
//
//   depth_float  (sub) sensor_msgs/Image 32FC1; best effort, which matches reliable and
//                best-effort publishers alike
//   depth        (pub) 16UC1 through image_transport (compressedDepth etc. on depth/<transport>);
//                best effort, depth 1
//   min_m, max_m the camera's depth range; outside it, non-finite and > 65.535 m -> 0

#include <memory>
#include <string>
#include <utility>

#include <image_transport/image_transport.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_components/register_node_macro.hpp>
#include <sensor_msgs/image_encodings.hpp>
#include <sensor_msgs/msg/image.hpp>

#include "sobits_sim_worlds/depth_to_mm.hpp"

namespace sobits_sim_worlds
{

class SimDepthToMm : public rclcpp::Node
{
public:
  explicit SimDepthToMm(const rclcpp::NodeOptions & options)
  : Node("sim_depth_to_mm", options),
    min_m_(declare_parameter<double>("min_m", 0.0)),
    max_m_(declare_parameter<double>("max_m", 65.535))
  {
    rmw_qos_profile_t pub_qos = rmw_qos_profile_sensor_data;
    pub_qos.depth = 1;
    // Resolved (remapped) name, so the transport topics follow a remapped "depth"
    const std::string topic = get_node_base_interface()->resolve_topic_or_service_name("depth",
        false);
    pub_ = image_transport::create_publisher(this, topic, pub_qos);
    sub_ = create_subscription<sensor_msgs::msg::Image>(
      "depth_float", rclcpp::SensorDataQoS(),
      [this](sensor_msgs::msg::Image::ConstSharedPtr msg) {convert(*msg);});
    RCLCPP_INFO(
      get_logger(), "%s (32FC1 m) -> %s (16UC1 mm), range [%.3f, %.3f] m",
      sub_->get_topic_name(), topic.c_str(), min_m_, max_m_);
  }

private:
  void convert(const sensor_msgs::msg::Image & in)
  {
    if (pub_.getNumSubscribers() == 0) {
      return;
    }
    namespace enc = sensor_msgs::image_encodings;
    if (in.encoding != enc::TYPE_32FC1) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 5000, "expected 32FC1 depth, got %s: dropped",
          in.encoding.c_str());
      return;
    }
    if (in.step < in.width * sizeof(float) || in.step % sizeof(float) != 0 ||
      in.data.size() < static_cast<size_t>(in.height) * in.step)
    {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 5000, "malformed %ux%u image (step %u, %zu bytes): dropped",
        in.width, in.height, in.step, in.data.size());
      return;
    }
    auto out = std::make_unique<sensor_msgs::msg::Image>();
    out->header = in.header;
    out->height = in.height;
    out->width = in.width;
    out->encoding = enc::TYPE_16UC1;
    out->is_bigendian = in.is_bigendian;
    out->step = in.width * sizeof(uint16_t);
    out->data.resize(static_cast<size_t>(out->height) * out->step);
    for (uint32_t row = 0; row < in.height; ++row) {
      depth_m_to_mm(
        reinterpret_cast<const float *>(&in.data[row * in.step]),
        reinterpret_cast<uint16_t *>(&out->data[row * out->step]), in.width, min_m_, max_m_);
    }
    pub_.publish(std::move(out));
  }

  const double min_m_;
  const double max_m_;
  image_transport::Publisher pub_;
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr sub_;
};

}  // namespace sobits_sim_worlds

RCLCPP_COMPONENTS_REGISTER_NODE(sobits_sim_worlds::SimDepthToMm)
