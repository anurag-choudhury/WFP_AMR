#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <pcl_conversions/pcl_conversions.h>

#include <pcl/point_types.h>
#include <pcl/filters/passthrough.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/filters/statistical_outlier_removal.h>
#include <pcl/filters/filter.h>            // removeNaNFromPointCloud
#include <algorithm>                       // std::max

class CloudFilterNode : public rclcpp::Node {
public:
  CloudFilterNode()
  : Node("cloud_filter_node"),
    min_dt_(rclcpp::Duration::from_seconds(0.0)),
    have_last_(false)
  {
    // Parameters (with safe defaults)
    input_topic_  = declare_parameter<std::string>("input", "/camera/points");
    output_topic_ = declare_parameter<std::string>("output", "/points_filtered");
    frame_id_     = declare_parameter<std::string>("frame_id", "camera_link");

    // ROI
    enable_crop_x_ = declare_parameter<bool>("crop_x/enable", false);
    min_x_ = declare_parameter<double>("crop_x/min", -1.0);
    max_x_ = declare_parameter<double>("crop_x/max",  1.0);

    enable_crop_y_ = declare_parameter<bool>("crop_y/enable", false);
    min_y_ = declare_parameter<double>("crop_y/min", -1.0);
    max_y_ = declare_parameter<double>("crop_y/max",  1.0);

    // IMPORTANT: in RealSense optical frame, z = forward distance (meters)
    enable_crop_z_ = declare_parameter<bool>("crop_z/enable", true);
    min_z_ = declare_parameter<double>("crop_z/min", 0.10);
    max_z_ = declare_parameter<double>("crop_z/max", 3.00);

    // Downsample
    enable_voxel_ = declare_parameter<bool>("voxel/enable", true);
    leaf_size_ = declare_parameter<double>("voxel/leaf_size", 0.05);

    // Denoise
    enable_sor_ = declare_parameter<bool>("sor/enable", false);  // start disabled; enable later
    sor_mean_k_ = declare_parameter<int>("sor/mean_k", 24);
    sor_stddev_mul_ = declare_parameter<double>("sor/stddev_mul", 0.8);

    // Throttle (Hz)
    target_hz_ = declare_parameter<double>("target_hz", 12.0);
    min_dt_ = rclcpp::Duration::from_seconds(1.0 / std::max(1.0, target_hz_));

    // Sub/Pub with SensorData QoS (Best Effort, matches RealSense)
    sub_ = create_subscription<sensor_msgs::msg::PointCloud2>(
      input_topic_, rclcpp::SensorDataQoS(),
      std::bind(&CloudFilterNode::cbCloud, this, std::placeholders::_1));

    pub_ = create_publisher<sensor_msgs::msg::PointCloud2>(
      output_topic_, rclcpp::SensorDataQoS());

    RCLCPP_INFO(get_logger(), "cloud_filter_node up: input=%s -> output=%s",
                input_topic_.c_str(), output_topic_.c_str());
  }

private:
  void cbCloud(const sensor_msgs::msg::PointCloud2::SharedPtr msg) {
    const auto now = this->get_clock()->now();
    if (have_last_ && (now - last_pub_time_) < min_dt_) {
      return; // throttle
    }
    last_pub_time_ = now;
    have_last_ = true;

    // Convert to PCL
    pcl::PointCloud<pcl::PointXYZ>::Ptr raw(new pcl::PointCloud<pcl::PointXYZ>());
    pcl::fromROSMsg(*msg, *raw);
    if (raw->empty()) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 3000, "raw cloud empty");
      return;
    }

    // 1) Remove NaNs
    std::vector<int> idx;
    pcl::PointCloud<pcl::PointXYZ>::Ptr work(new pcl::PointCloud<pcl::PointXYZ>());
    pcl::removeNaNFromPointCloud(*raw, *work, idx);
    if (work->empty()) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 3000, "all points NaN after removal");
      return;
    }

    auto tmp = pcl::PointCloud<pcl::PointXYZ>::Ptr(new pcl::PointCloud<pcl::PointXYZ>());

    // 2) Depth crop (z = forward distance)
    if (enable_crop_z_) {
      pcl::PassThrough<pcl::PointXYZ> pass;
      pass.setInputCloud(work);
      pass.setFilterFieldName("z");
      pass.setFilterLimits(static_cast<float>(min_z_), static_cast<float>(max_z_));
      pass.filter(*tmp);
      work.swap(tmp); tmp->clear();
      if (work->empty()) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 3000,
          "empty after z crop [%.2f, %.2f] m", min_z_, max_z_);
        return;
      }
    }

    // 3) Optional X crop
    if (enable_crop_x_) {
      pcl::PassThrough<pcl::PointXYZ> pass;
      pass.setInputCloud(work);
      pass.setFilterFieldName("x");
      pass.setFilterLimits(static_cast<float>(min_x_), static_cast<float>(max_x_));
      pass.filter(*tmp);
      work.swap(tmp); tmp->clear();
      if (work->empty()) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 3000, "empty after x crop");
        return;
      }
    }

    // 4) Optional Y crop (optical frame: +y is down)
    if (enable_crop_y_) {
      pcl::PassThrough<pcl::PointXYZ> pass;
      pass.setInputCloud(work);
      pass.setFilterFieldName("y");
      pass.setFilterLimits(static_cast<float>(min_y_), static_cast<float>(max_y_));
      pass.filter(*tmp);
      work.swap(tmp); tmp->clear();
      if (work->empty()) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 3000, "empty after y crop");
        return;
      }
    }

    // 5) VoxelGrid downsample
    if (enable_voxel_) {
      pcl::VoxelGrid<pcl::PointXYZ> vg;
      vg.setInputCloud(work);
      vg.setLeafSize(static_cast<float>(leaf_size_), static_cast<float>(leaf_size_), static_cast<float>(leaf_size_));
      vg.filter(*tmp);
      work.swap(tmp); tmp->clear();
      if (work->size() < 10) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 3000,
          "too few points after VoxelGrid (leaf=%.3f)", leaf_size_);
        return;
      }
    }

    // 6) SOR (only if enough points left)
    if (enable_sor_ && work->size() >= static_cast<size_t>(std::max(50, sor_mean_k_ * 2))) {
      pcl::StatisticalOutlierRemoval<pcl::PointXYZ> sor;
      sor.setInputCloud(work);
      sor.setMeanK(sor_mean_k_);
      sor.setStddevMulThresh(sor_stddev_mul_);
      sor.filter(*tmp);
      work.swap(tmp); tmp->clear();
      if (work->empty()) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 3000,
          "empty after SOR; try lower mean_k or higher stddev_mul");
        return;
      }
    }

    // Debug sizes (throttled)
    // RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 2000,
    //   "sizes: raw=%zu, out=%zu", raw->size(), work->size());

    // Publish
    sensor_msgs::msg::PointCloud2 out;
    pcl::toROSMsg(*work, out);
    out.header.stamp = msg->header.stamp;
    out.header.frame_id = msg->header.frame_id.empty() ? frame_id_ : msg->header.frame_id;
    pub_->publish(out);
  }

  // Params
  std::string input_topic_, output_topic_, frame_id_;
  bool enable_crop_x_, enable_crop_y_, enable_crop_z_, enable_voxel_, enable_sor_;
  double min_x_, max_x_, min_y_, max_y_, min_z_, max_z_, leaf_size_, sor_stddev_mul_, target_hz_;
  int sor_mean_k_;

  // Throttle state
  rclcpp::Duration min_dt_;
  rclcpp::Time last_pub_time_;
  bool have_last_;

  // ROS
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr sub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_;
};

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<CloudFilterNode>());
  rclcpp::shutdown();
  return 0;
}
