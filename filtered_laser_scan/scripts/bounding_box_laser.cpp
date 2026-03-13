#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <cmath>
#include <limits>
#include <vector>
#include <algorithm>
#include <string>

class BoxAndInlineFilters : public rclcpp::Node {
public:
  BoxAndInlineFilters()
  : rclcpp::Node(
      "box_and_inline_filters",
      rclcpp::NodeOptions()
        .automatically_declare_parameters_from_overrides(true)
        .allow_undeclared_parameters(true))   // accept dotted param names
  {
    // ---- read params (YAML overrides win; else defaults) --------------------
    get_parameter_or("mask.pos_min_deg",  pos_min_deg_,  69.0);
    get_parameter_or("mask.pos_max_deg",  pos_max_deg_,  91.5);
    get_parameter_or("mask.neg_min_deg",  neg_min_deg_, -105.0);
    get_parameter_or("mask.neg_max_deg",  neg_max_deg_,  -62.0);
    get_parameter_or("mask.enable",       mask_enable_,   true);

    get_parameter_or("box.x_min", box_x_min_, -0.5);
    get_parameter_or("box.x_max", box_x_max_,  0.2);
    get_parameter_or("box.y_min", box_y_min_, -0.23);
    get_parameter_or("box.y_max", box_y_max_,  0.23);
    get_parameter_or("box.margin", margin_,     0.02);
    get_parameter_or("box.enable", box_enable_, true);

    get_parameter_or("range.use_message_limits", use_msg_limits_, true);
    get_parameter_or("range.min", range_min_, 0.15);
    get_parameter_or("range.max", range_max_, 4.0);

    get_parameter_or("shadow.enable", shadow_enable_, true);
    get_parameter_or("shadow.neighbors", shadow_neighbors_, 8);
    get_parameter_or("shadow.window", shadow_window_, 2);
    get_parameter_or("shadow.min_angle_deg", shadow_min_angle_deg_, 8.0);
    get_parameter_or("shadow.max_angle_deg", shadow_max_angle_deg_, 180.0);
    get_parameter_or("shadow.range_jump_ratio", shadow_range_jump_ratio_, 0.20);

    get_parameter_or("speckle.enable", speckle_enable_, true);
    get_parameter_or("speckle.radius", speckle_radius_, 0.10);
    get_parameter_or("speckle.min_neighbors", speckle_min_neighbors_, 1);
    int speckle_window_{8};  // beams to each side to inspect
    get_parameter_or("speckle.window", speckle_window_, 8);


    get_parameter_or("median.enable", median_enable_, true);
    get_parameter_or("median.window", median_window_, 5);
    // spike
    get_parameter_or("spike.enable",          spike_enable_,          true);
    get_parameter_or("spike.hops",            spike_hops_,            10);
    get_parameter_or("spike.rel_thresh",      spike_rel_thresh_,      0.12);
    get_parameter_or("spike.abs_thresh_m",    spike_abs_thresh_m_,    0.08);
    get_parameter_or("spike.drop_one_side",   spike_drop_one_side_,   true);

    std::string in_topic{"/scan"}, out_topic{"/scan_filtered"};
    get_parameter_or("input_scan",  in_topic,  in_topic);
    get_parameter_or("output_scan", out_topic, out_topic);
    get_parameter_or("edge_mask.enable", edge_mask_enable_, true);
    get_parameter_or("edge_mask.start_deg", edge_start_deg_, 2.0); // first N degrees
    get_parameter_or("edge_mask.end_deg",   edge_end_deg_,   2.0); // last N degrees


    // ---- ROS I/O after params are known ------------------------------------
    sub_ = create_subscription<sensor_msgs::msg::LaserScan>(
      in_topic, rclcpp::SensorDataQoS(),
      std::bind(&BoxAndInlineFilters::cb, this, std::placeholders::_1));

    pub_ = create_publisher<sensor_msgs::msg::LaserScan>(out_topic, 10);

    // RCLCPP_INFO(get_logger(), "box_and_inline_filters started | in: %s | out: %s",
    //             in_topic.c_str(), out_topic.c_str());
  }

private:
  static inline bool finite(float v) { return std::isfinite(v) && v > 0.0f; }

  void cb(const sensor_msgs::msg::LaserScan::SharedPtr msg) {
    sensor_msgs::msg::LaserScan out = *msg;
    auto &r = out.ranges;
    const int N = static_cast<int>(r.size());

    // 1.1) Edge mask: clear scan ends (relative to angle_min/angle_max)
    if (edge_mask_enable_) {
      const float d2r = float(M_PI / 180.0);
      const float start_rad = float(edge_start_deg_) * d2r;
      const float end_rad   = float(edge_end_deg_)   * d2r;

      const float a_min = msg->angle_min;
      const float a_max = msg->angle_min + (N - 1) * msg->angle_increment; // or msg->angle_max if trusted

      for (int i = 0; i < N; ++i) {
        const float ang = a_min + i * msg->angle_increment;

        // near beginning
        if (start_rad > 0.0f && (ang - a_min) <= start_rad) {
          r[i] = std::numeric_limits<float>::quiet_NaN();
          continue;
        }

        // near end
        if (end_rad > 0.0f && (a_max - ang) <= end_rad) {
          r[i] = std::numeric_limits<float>::quiet_NaN();
          continue;
        }
      }
    }

    // 1) Angle mask
    if (mask_enable_) {
      const float d2r = float(M_PI/180.0);
      const float pos_min = float(pos_min_deg_) * d2r;
      const float pos_max = float(pos_max_deg_) * d2r;
      const float neg_min = float(neg_min_deg_) * d2r;
      const float neg_max = float(neg_max_deg_) * d2r;
      for (int i=0;i<N;++i) {
        const float ang = msg->angle_min + i*msg->angle_increment;
        if ((ang>=pos_min && ang<=pos_max) || (ang>=neg_min && ang<=neg_max)) {
          r[i] = std::numeric_limits<float>::quiet_NaN();
        }
      }
    }

    // 2) Box mask
    if (box_enable_) {
      const double xmin = box_x_min_ - margin_, xmax = box_x_max_ + margin_;
      const double ymin = box_y_min_ - margin_, ymax = box_y_max_ + margin_;
      for (int i=0;i<N;++i) {
        const float ri = r[i];
        if (!finite(ri)) continue;
        const float ang = msg->angle_min + i*msg->angle_increment;
        const float x = ri * std::cos(ang);
        const float y = ri * std::sin(ang);
        if (x>=xmin && x<=xmax && y>=ymin && y<=ymax) {
          r[i] = std::numeric_limits<float>::quiet_NaN();
        }
      }
    }

    // 3) Range clamp
    const float clamp_min = use_msg_limits_ ? msg->range_min : (float)range_min_;
    const float clamp_max = use_msg_limits_ ? msg->range_max : (float)range_max_;
    for (int i=0;i<N;++i) {
      if (!finite(r[i])) continue;
      if (r[i] < clamp_min || r[i] > clamp_max) r[i] = std::numeric_limits<float>::quiet_NaN();
    }

// 4) Shadow filter (edge/graze suppression)
    if (shadow_enable_ && N>2) {
      // --- debug counters ---
      int shadow_examined = 0;       // points inside grazing windows with finite range
      int shadow_dropped  = 0;       // points dropped due to jump
      int shadow_isolated = 0;       // points with no finite neighbors (else-branch)

      std::vector<float> tmp = r; // work copy
      const float min_a = float(shadow_min_angle_deg_ * M_PI/180.0);
      const float max_a = float(shadow_max_angle_deg_ * M_PI/180.0);
      const int k = std::max(1, shadow_neighbors_);
      const int w = std::max(1, shadow_window_);

      for (int i=0;i<N;++i) {
        if (!finite(tmp[i])) continue;
        // Compare against neighbors when in "grazing windows"
        const float ang = msg->angle_min + i*msg->angle_increment;
        const float absang = std::fabs(std::fmod(std::fabs(ang), (float)M_PI));
        if (absang < min_a || absang > max_a) {
          ++shadow_examined;

          float nb_min = std::numeric_limits<float>::infinity();
          float nb_max = 0.f;
          for (int d=1; d<=k; ++d) {
            const int L = std::max(0, i-d*w);
            const int R = std::min(N-1, i+d*w);
            if (finite(tmp[L])) { nb_min = std::min(nb_min, tmp[L]); nb_max = std::max(nb_max, tmp[L]); }
            if (finite(tmp[R])) { nb_min = std::min(nb_min, tmp[R]); nb_max = std::max(nb_max, tmp[R]); }
          }

          if (nb_min < std::numeric_limits<float>::infinity()) {
            const float mid = 0.5f*(nb_min+nb_max);
            const float jump = std::fabs(tmp[i] - mid);
            const float ref  = std::max(0.1f, mid);
            if (jump > shadow_range_jump_ratio_ * ref) {
              r[i] = std::numeric_limits<float>::quiet_NaN();
              ++shadow_dropped;
            }
          } else {
            // no finite neighbors in the window — current behavior: drop
            r[i] = std::numeric_limits<float>::quiet_NaN();
            ++shadow_isolated;
          }
        }
      }

      // Throttled debug: every 2 seconds
      // RCLCPP_INFO_THROTTLE(
      //   get_logger(), *get_clock(), 2000,
      //   "shadow: examined=%d, dropped=%d (%.1f%%), isolated=%d | min_deg=%.1f max_deg=%.1f k=%d w=%d jump_ratio=%.2f",
      //   shadow_examined, shadow_dropped,
      //   shadow_examined ? (100.0 * shadow_dropped / shadow_examined) : 0.0,
      //   shadow_isolated,
      //   shadow_min_angle_deg_, shadow_max_angle_deg_, k, w, shadow_range_jump_ratio_);
    }
        // 4.5) Spike filter (kills single-beam edge spikes)
    if (N > 4) {
      // params (expose as ROS params below)
      const int   hops   = std::max(1, spike_hops_);         // how far to sample on each side (in beams)
      const float rrel   = (float)spike_rel_thresh_;         // relative threshold (fraction of neighbor dist)
      const float rabs   = (float)spike_abs_thresh_m_;       // absolute threshold in meters
      const bool  drop_if_one_side = spike_drop_one_side_;

      std::vector<float> tmp = r;  // read-only view
      int spike_dropped = 0;

      for (int i=0; i<N; ++i) {
        const float ri = tmp[i];
        if (!finite(ri)) continue;

        const int L = std::max(0, i - hops);
        const int R = std::min(N-1, i + hops);

        float rl = std::numeric_limits<float>::quiet_NaN();
        float rr = std::numeric_limits<float>::quiet_NaN();

        // pick first finite on each side at exactly L/R (cheap & stable)
        if (finite(tmp[L])) rl = tmp[L];
        if (finite(tmp[R])) rr = tmp[R];

        int side_ok = 0;
        bool left_spike  = false;
        bool right_spike = false;

        if (std::isfinite(rl)) {
          ++side_ok;
          left_spike = (rl - ri) > std::max(rabs, rrel * std::max(0.1f, rl));
        }
        if (std::isfinite(rr)) {
          ++side_ok;
          right_spike = (rr - ri) > std::max(rabs, rrel * std::max(0.1f, rr));
        }

        // drop if it’s a deep local min vs BOTH sides (strict), or either side if enabled
        if ((side_ok >= 2 && left_spike && right_spike) ||
            (drop_if_one_side && ((side_ok >= 1) && (left_spike || right_spike)))) {
          r[i] = std::numeric_limits<float>::quiet_NaN();
          ++spike_dropped;
        }
      }

      // RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 2000,
      //   "spike dropped=%d | hops=%d rel=%.3f abs=%.3f one_side=%d",
      //   spike_dropped, hops, rrel, rabs, (int)drop_if_one_side);
    }


    // 5) Speckle removal (isolation by Euclidean distance in the scan ring)
    if (speckle_enable_ && N>2) {
      std::vector<float> tmp = r;
      const float rad2 = (float)(speckle_radius_ * speckle_radius_);
      for (int i=0;i<N;++i) {
        if (!finite(tmp[i])) continue;
        int count = 0;
        const int max_window = std::max(1, speckle_window_);
        const float ang_i = msg->angle_min + i*msg->angle_increment;
        const float xi = tmp[i]*std::cos(ang_i), yi = tmp[i]*std::sin(ang_i);
        for (int d=1; d<=max_window && count<speckle_min_neighbors_; ++d) {
          const int L = i-d, R = i+d;
          if (L>=0 && finite(tmp[L])) {
            const float aL = msg->angle_min + L*msg->angle_increment;
            const float dx = xi - tmp[L]*std::cos(aL);
            const float dy = yi - tmp[L]*std::sin(aL);
            if (dx*dx+dy*dy <= rad2) ++count;
          }
          if (R<N && finite(tmp[R]) && count<speckle_min_neighbors_) {
            const float aR = msg->angle_min + R*msg->angle_increment;
            const float dx = xi - tmp[R]*std::cos(aR);
            const float dy = yi - tmp[R]*std::sin(aR);
            if (dx*dx+dy*dy <= rad2) ++count;
          }
        }
        if (count < speckle_min_neighbors_) {
          r[i] = std::numeric_limits<float>::quiet_NaN();
        }
      }
    }
    // 5.9) Remove tiny contiguous clusters (run-length on finite points)
    int min_cluster = 3;  // param if you like
    int i = 0;
    while (i < N) {
      while (i < N && !finite(r[i])) ++i;     // skip NaNs
      int s = i;
      while (i < N && finite(r[i])) ++i;      // run of finite
      int e = i;                              // [s, e)
      if (e - s > 0 && (e - s) < min_cluster) {
        for (int j = s; j < e; ++j) r[j] = std::numeric_limits<float>::quiet_NaN();
      }
    }


    // 6) Median smoothing (spatial) — ignores NaNs
    if (median_enable_ && median_window_>1) {
      std::vector<float> tmp = r, win;
      win.reserve(median_window_);
      const int half = median_window_/2;
      for (int i=0;i<N;++i) {
        win.clear();
        for (int d=-half; d<=half; ++d) {
          const int j = i+d;
          if (j>=0 && j<N && finite(tmp[j])) win.push_back(tmp[j]);
        }
        if (!win.empty()) {
          std::nth_element(win.begin(), win.begin()+win.size()/2, win.end());
          r[i] = win[win.size()/2];
        }
      }
    }

    pub_->publish(out);
  }

  // ---- state ----
  bool mask_enable_{true}, box_enable_{true};
  double pos_min_deg_{69.0}, pos_max_deg_{91.5}, neg_min_deg_{-105.0}, neg_max_deg_{-62.0};
  double box_x_min_{-0.5}, box_x_max_{0.2}, box_y_min_{-0.23}, box_y_max_{0.23}, margin_{0.02};

  bool   use_msg_limits_{false};
  double range_min_{0.15}, range_max_{20.0};

  bool   shadow_enable_{true};
  int    shadow_neighbors_{2}, shadow_window_{1};
  double shadow_min_angle_deg_{10.0}, shadow_max_angle_deg_{170.0};
  double shadow_range_jump_ratio_{0.10};

  bool   speckle_enable_{true};
  double speckle_radius_{0.10};
  int    speckle_min_neighbors_{1};
  int    speckle_window_{8};          // beams to each side to search neighbors

    // --- spike filter params ---
  bool   spike_enable_{true};
  int    spike_hops_{8};              // beams to each side to sample (via L/R hops)
  double spike_rel_thresh_{0.12};     // fraction of neighbor range (12%)
  double spike_abs_thresh_m_{0.08};   // absolute gap (meters)
  bool   spike_drop_one_side_{true};  // drop even if only one side shows jump

  bool   median_enable_{true};
  int    median_window_{5};
  bool   edge_mask_enable_{true};
  double edge_start_deg_{2.0};
  double edge_end_deg_{2.0};


  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr sub_;
  rclcpp::Publisher<sensor_msgs::msg::LaserScan>::SharedPtr pub_;
};

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<BoxAndInlineFilters>());
  rclcpp::shutdown();
  return 0;
}




// #include <rclcpp/rclcpp.hpp>
// #include <sensor_msgs/msg/laser_scan.hpp>

// #include <cmath>
// #include <limits>

// class LaserFilterNode : public rclcpp::Node {
// public:
//   LaserFilterNode() : Node("laser_filter_node") {
//     // Subscribe to LaserScan topic
//     subscription_ = this->create_subscription<sensor_msgs::msg::LaserScan>(
//       "/scan",
//       rclcpp::SensorDataQoS(),
//       std::bind(&LaserFilterNode::scanCallback, this, std::placeholders::_1));

//     // Publisher for filtered LaserScan
//     publisher_ = this->create_publisher<sensor_msgs::msg::LaserScan>("/filtered_scan", 25);
//   }

// private:
//   void scanCallback(const sensor_msgs::msg::LaserScan::SharedPtr scan_msg) {
//     auto filtered_scan_msg = *scan_msg;
//     int filtered_count = 0;

//     // Precompute radian limits
//     const float deg_to_rad = M_PI / 180.0f;

//     // Note: 69–91.5° (~+69° to +91.5°), -105–-62° (~-105° to -62°)
//     const float pos_min = 69.0f * deg_to_rad;
//     const float pos_max = 91.5f * deg_to_rad;
//     const float neg_min = -105.0f * deg_to_rad;
//     const float neg_max = -62.0f * deg_to_rad;

//     for (size_t i = 0; i < scan_msg->ranges.size(); ++i) {
//       const float angle =
//         scan_msg->angle_min + static_cast<float>(i) * scan_msg->angle_increment;

//       // Positive sector
//       if (angle >= pos_min && angle <= pos_max) {
//         filtered_scan_msg.ranges[i] = std::numeric_limits<float>::quiet_NaN();
//         ++filtered_count;
//       }

//       // Negative sector
//       if (angle >= neg_min && angle <= neg_max) {
//         filtered_scan_msg.ranges[i] = std::numeric_limits<float>::quiet_NaN();
//         ++filtered_count;
//       }
//     }

//     // Optional debug
//     // RCLCPP_INFO(this->get_logger(), "Filtered %d points out of %zu",
//     //             filtered_count, scan_msg->ranges.size());

//     publisher_->publish(filtered_scan_msg);
//   }

//   rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr subscription_;
//   rclcpp::Publisher<sensor_msgs::msg::LaserScan>::SharedPtr publisher_;
// };

// int main(int argc, char **argv) {
//   rclcpp::init(argc, argv);
//   rclcpp::spin(std::make_shared<LaserFilterNode>());
//   rclcpp::shutdown();
//   return 0;
// }


// #include <rclcpp/rclcpp.hpp>
// #include <sensor_msgs/msg/laser_scan.hpp>

// // ---- Portable TF2 includes (handles flat or nested layouts) ----
// #if __has_include(<tf2_ros/transform_listener.h>)
//   #include <tf2_ros/transform_listener.h>
// #elif __has_include(<tf2_ros/transform_listener.hpp>)
//   #include <tf2_ros/transform_listener.hpp>
// #elif __has_include(<tf2_ros/tf2_ros/transform_listener.h>)
//   #include <tf2_ros/tf2_ros/transform_listener.h>
// #elif __has_include(<tf2_ros/tf2_ros/transform_listener.hpp>)
//   #include <tf2_ros/tf2_ros/transform_listener.hpp>
// #else
//   #error "Could not find tf2_ros transform_listener header"
// #endif

// #if __has_include(<tf2_ros/buffer.h>)
//   #include <tf2_ros/buffer.h>
// #elif __has_include(<tf2_ros/tf2_ros/buffer.h>)
//   #include <tf2_ros/tf2_ros/buffer.h>
// #else
//   #error "Could not find tf2_ros buffer header"
// #endif
// // ---------------------------------------------------------------

// #include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
// #include <geometry_msgs/msg/transform_stamped.hpp>


// #include <cmath>
// #include <limits>
// #include <vector>
// #include <string>
// #include <algorithm>

// class LaserFilterNode : public rclcpp::Node {
// public:
//   LaserFilterNode()
//   : Node("laser_filter_node"),
//     tf_buffer_(std::make_shared<tf2_ros::Buffer>(this->get_clock())),
//     tf_listener_(*tf_buffer_) {

//     // Topics
//     input_topic_  = declare_parameter<std::string>("input", "/scan");
//     output_topic_ = declare_parameter<std::string>("output", "/filtered_scan");
//     target_frame_ = declare_parameter<std::string>("target_frame", "base_link");

//     // ---- Angular notch mask (your sectors) ----
//     mask_enable_      = declare_parameter<bool>("mask.enable", true);
//     mask_use_degrees_ = declare_parameter<bool>("mask.use_degrees", true);
//     mask_ranges_      = declare_parameter<std::vector<double>>(
//       "mask.ranges", std::vector<double>{/* min1,max1,min2,max2,... (deg or rad) */});

//     // ---- Self-filter box around base_link (robot/extrusions) ----
//     box_enable_ = declare_parameter<bool>("box.enable", true);
//     box_min_x_  = declare_parameter<double>("box.min_x", -0.35);
//     box_max_x_  = declare_parameter<double>("box.max_x",  0.35);
//     box_min_y_  = declare_parameter<double>("box.min_y", -0.30);
//     box_max_y_  = declare_parameter<double>("box.max_y",  0.30);
//     box_min_z_  = declare_parameter<double>("box.min_z", -0.20);
//     box_max_z_  = declare_parameter<double>("box.max_z",  0.50);

//     // ---- Optional median smoothing ----
//     median_enable_ = declare_parameter<bool>("median.enable", false);
//     median_window_ = declare_parameter<int>("median.window", 3); // odd: 3/5/7

//     // ---- Single-dot spike killer ----
//     spike_enable_       = declare_parameter<bool>("spike.enable", true);
//     spike_window_       = declare_parameter<int>("spike.window", 2);          // neighbors per side
//     spike_range_margin_ = declare_parameter<double>("spike.range_margin", 0.15); // m

//     // ---- Range clip guard ----
//     clip_enable_    = declare_parameter<bool>("clip.enable", true);
//     clip_min_       = declare_parameter<double>("clip.min", 0.12);
//     clip_max_       = declare_parameter<double>("clip.max", 12.0);
//     use_msg_limits_ = declare_parameter<bool>("clip.use_message_limits", false);

//     sub_ = create_subscription<sensor_msgs::msg::LaserScan>(
//       input_topic_, rclcpp::SensorDataQoS(),
//       std::bind(&LaserFilterNode::scanCb, this, std::placeholders::_1));

//     pub_ = create_publisher<sensor_msgs::msg::LaserScan>(output_topic_, rclcpp::SensorDataQoS());

//     RCLCPP_INFO(get_logger(), "Laser filter: %s -> %s | mask=%s box=%s spike=%s median=%s",
//       input_topic_.c_str(), output_topic_.c_str(),
//       mask_enable_ ? "on" : "off",
//       box_enable_ ? "on" : "off",
//       spike_enable_ ? "on" : "off",
//       median_enable_ ? "on" : "off");
//   }

// private:
//   static inline bool finite(float v) {
//     return std::isfinite(v) && v > 0.0f;
//   }

//   void scanCb(const sensor_msgs::msg::LaserScan::SharedPtr msg) {
//     auto out = *msg;
//     auto &ranges = out.ranges;
//     const size_t N = ranges.size();

//     // 0) Range clip guard
//     if (clip_enable_) {
//       const float rmin = (float)(use_msg_limits_ ? msg->range_min : clip_min_);
//       const float rmax = (float)(use_msg_limits_ ? msg->range_max : clip_max_);
//       for (size_t i = 0; i < N; ++i) {
//         if (!finite(ranges[i]) || ranges[i] < rmin || ranges[i] > rmax) {
//           ranges[i] = std::numeric_limits<float>::quiet_NaN();
//         }
//       }
//     }

//     // 0.5) Angular notch mask
//     if (mask_enable_ && !mask_ranges_.empty()) {
//       const double to_rad = mask_use_degrees_ ? (M_PI / 180.0) : 1.0;
//       if (mask_ranges_.size() % 2 != 0) {
//         RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 3000,
//           "mask.ranges must be even count (min,max pairs). Ignoring.");
//       } else {
//         for (size_t i = 0; i < N; ++i) {
//           const double angle = msg->angle_min + (double)i * msg->angle_increment;
//           bool masked = false;
//           for (size_t j = 0; j < mask_ranges_.size(); j += 2) {
//             const double a_min = mask_ranges_[j]   * to_rad;
//             const double a_max = mask_ranges_[j+1] * to_rad;
//             if (angle >= a_min && angle <= a_max) { masked = true; break; }
//           }
//           if (masked) ranges[i] = std::numeric_limits<float>::quiet_NaN();
//         }
//       }
//     }

//     // 1) Self-filter box in base_link
//     if (box_enable_) {
//       geometry_msgs::msg::TransformStamped T;
//       bool have_tf = true;
//       try {
//         T = tf_buffer_->lookupTransform(
//           target_frame_, msg->header.frame_id, msg->header.stamp,
//           rclcpp::Duration::from_seconds(0.05));
//       } catch (const tf2::TransformException &ex) {
//         have_tf = false;
//         RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 3000, "TF: %s", ex.what());
//       }

//       if (have_tf) {
//         // yaw-only rotation for 2D lidar (fast + sufficient)
//         tf2::Quaternion q; tf2::fromMsg(T.transform.rotation, q);
//         double roll, pitch, yaw; tf2::Matrix3x3(q).getRPY(roll, pitch, yaw);
//         const double c = std::cos(yaw), s = std::sin(yaw);
//         const double tx = T.transform.translation.x;
//         const double ty = T.transform.translation.y;
//         const double tz = T.transform.translation.z;

//         for (size_t i = 0; i < N; ++i) {
//           const float r = ranges[i]; if (!finite(r)) continue;
//           const double ang = msg->angle_min + (double)i * msg->angle_increment;
//           const double xs = r * std::cos(ang), ys = r * std::sin(ang), zs = 0.0;
//           const double xb = c*xs - s*ys + tx;
//           const double yb = s*xs + c*ys + ty;
//           const double zb = zs + tz;
//           if (xb >= box_min_x_ && xb <= box_max_x_ &&
//               yb >= box_min_y_ && yb <= box_max_y_ &&
//               zb >= box_min_z_ && zb <= box_max_z_) {
//             ranges[i] = std::numeric_limits<float>::quiet_NaN();
//           }
//         }
//       }
//     }

//     // 2) Optional median smoothing (tiny)
//     if (median_enable_ && median_window_ >= 3 && (median_window_ % 2 == 1)) {
//       std::vector<float> tmp = ranges;
//       const int W = median_window_ / 2;
//       std::vector<float> window; window.reserve(median_window_);
//       for (int i = 0; i < (int)N; ++i) {
//         window.clear();
//         for (int k = std::max(0, i - W); k <= std::min((int)N - 1, i + W); ++k) {
//           if (finite(ranges[k])) window.push_back(ranges[k]);
//         }
//         if (!window.empty()) {
//           std::nth_element(window.begin(), window.begin() + window.size()/2, window.end());
//           tmp[i] = window[window.size()/2];
//         } else {
//           tmp[i] = std::numeric_limits<float>::quiet_NaN();
//         }
//       }
//       ranges.swap(tmp);
//     }

//     // 3) Single-dot spike killer
//     if (spike_enable_ && spike_window_ > 0) {
//       std::vector<float> filtered = ranges;
//       const int W = spike_window_;
//       for (int i = 0; i < (int)N; ++i) {
//         const float r0 = ranges[i]; if (!finite(r0)) continue;

//         int finite_neighbors = 0;
//         float min_neighbor = std::numeric_limits<float>::infinity();
//         for (int k = std::max(0, i - W); k <= std::min((int)N - 1, i + W); ++k) {
//           if (k == i) continue;
//           const float rk = ranges[k];
//           if (finite(rk)) {
//             ++finite_neighbors;
//             if (rk < min_neighbor) min_neighbor = rk;
//           }
//         }

//         bool is_spike = (finite_neighbors == 0);
//         if (!is_spike && std::isfinite(min_neighbor)) {
//           if (r0 + (float)spike_range_margin_ < min_neighbor) is_spike = true;
//         }
//         if (is_spike) filtered[i] = std::numeric_limits<float>::quiet_NaN();
//       }
//       ranges.swap(filtered);
//     }

//     pub_->publish(out);
//   }

//   // Params
//   std::string input_topic_, output_topic_, target_frame_;

//   // Angular mask
//   bool mask_enable_, mask_use_degrees_;
//   std::vector<double> mask_ranges_;

//   // Box
//   bool box_enable_;
//   double box_min_x_, box_max_x_, box_min_y_, box_max_y_, box_min_z_, box_max_z_;

//   // Median
//   bool median_enable_;
//   int  median_window_;

//   // Spike
//   bool spike_enable_;
//   int  spike_window_;
//   double spike_range_margin_;

//   // Clip
//   bool clip_enable_, use_msg_limits_;
//   double clip_min_, clip_max_;

//   // ROS
//   rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr sub_;
//   rclcpp::Publisher<sensor_msgs::msg::LaserScan>::SharedPtr pub_;
//   std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
//   tf2_ros::TransformListener tf_listener_;
// };

// int main(int argc, char** argv) {
//   rclcpp::init(argc, argv);
//   rclcpp::spin(std::make_shared<LaserFilterNode>());
//   rclcpp::shutdown();
//   return 0;
// }
