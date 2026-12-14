// Read-only bounded sampling of explicitly free octree cells.
#include <cmath>
#include <functional>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>
#include <array>

#include <octomap/OcTree.h>
#include <octomap/ColorOcTree.h>
#include <octomap_msgs/conversions.h>
#include <octomap_msgs/msg/octomap.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>

class FreeVoxelExporter : public rclcpp::Node {
 public:
  FreeVoxelExporter() : Node("free_voxel_exporter") {
    resolution_ = declare_parameter<double>("resolution_m", 0.1);
    lower_ = declare_parameter<std::vector<int64_t>>("lower_cell", {-30, -30, -20});
    upper_ = declare_parameter<std::vector<int64_t>>("upper_cell", {30, 30, 20});
    frame_ = declare_parameter<std::string>("map_frame", "slam_map");
    if (!std::isfinite(resolution_) || resolution_ < 0.02 || resolution_ > 1.0 ||
        lower_.size() != 3 || upper_.size() != 3 || frame_.empty()) {
      throw std::invalid_argument("Invalid sampling configuration");
    }
    int64_t total = 1;
    for (size_t i = 0; i < 3; ++i) {
      if (lower_[i] < -1000 || upper_[i] > 1000 || lower_[i] >= upper_[i]) {
        throw std::invalid_argument("Invalid sampling bounds");
      }
      total *= upper_[i] - lower_[i];
      if (total > 250000) throw std::invalid_argument("Sampling region too large");
    }
    publisher_ = create_publisher<sensor_msgs::msg::PointCloud2>(
      "/uav/mapping/known_free", rclcpp::QoS(1).reliable());
    subscription_ = create_subscription<octomap_msgs::msg::Octomap>(
      "/uav/slam/octomap_full", rclcpp::QoS(1).reliable(),
      std::bind(&FreeVoxelExporter::receive, this, std::placeholders::_1));
  }

 private:
  template<class Tree>
  std::vector<std::array<float, 3>> sample(const Tree & tree) const {
    std::vector<std::array<float, 3>> points;
    for (int64_t x = lower_[0]; x < upper_[0]; ++x) {
      for (int64_t y = lower_[1]; y < upper_[1]; ++y) {
        for (int64_t z = lower_[2]; z < upper_[2]; ++z) {
          const octomap::point3d p((x + 0.5) * resolution_,
                                  (y + 0.5) * resolution_,
                                  (z + 0.5) * resolution_);
          const auto * node = tree.search(p);
          // Missing nodes are unknown, not free.
          if (node && !tree.isNodeOccupied(node)) {
            points.push_back({p.x(), p.y(), p.z()});
          }
        }
      }
    }
    return points;
  }

  void receive(const octomap_msgs::msg::Octomap::SharedPtr msg) {
    std::vector<std::array<float, 3>> points;
    // Reject nonmatching maps and publish an empty snapshot rather than retain old data.
    if (!msg->binary && msg->header.frame_id == frame_ &&
        std::isfinite(msg->resolution) &&
        std::abs(msg->resolution - resolution_) < 1e-8 &&
        !msg->data.empty() && msg->data.size() <= 20000000 &&
        (msg->id == "ColorOcTree" || msg->id == "OcTree")) {
      std::unique_ptr<octomap::AbstractOcTree> tree(octomap_msgs::fullMsgToMap(*msg));
      if (auto * color = dynamic_cast<octomap::ColorOcTree *>(tree.get())) {
        points = sample(*color);
      } else if (auto * plain = dynamic_cast<octomap::OcTree *>(tree.get())) {
        points = sample(*plain);
      }
    } else {
      RCLCPP_WARN(get_logger(), "Map rejected: expected matching full octomap frame/resolution");
    }
    sensor_msgs::msg::PointCloud2 cloud;
    cloud.header = msg->header;
    cloud.header.frame_id = frame_;
    sensor_msgs::PointCloud2Modifier modifier(cloud);
    modifier.setPointCloud2FieldsByString(1, "xyz");
    modifier.resize(points.size());
    if (!points.empty()) {
      sensor_msgs::PointCloud2Iterator<float> x(cloud, "x"), y(cloud, "y"), z(cloud, "z");
      for (const auto & p : points) {
        *x = p[0]; *y = p[1]; *z = p[2];
        ++x; ++y; ++z;
      }
    }
    cloud.is_dense = true;
    publisher_->publish(cloud);
  }

  double resolution_;
  std::vector<int64_t> lower_, upper_;
  std::string frame_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr publisher_;
  rclcpp::Subscription<octomap_msgs::msg::Octomap>::SharedPtr subscription_;
};

int main(int argc, char ** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<FreeVoxelExporter>());
  rclcpp::shutdown();
  return 0;
}
