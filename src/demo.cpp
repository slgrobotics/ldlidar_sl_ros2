/**
 * @file main.cpp
 * @author LDRobot (contact@ldrobot.com)
 * @brief  main process App
 *         This code is only applicable to LDROBOT LiDAR LD00 LD03 LD08 LD14
 * products sold by Shenzhen LDROBOT Co., LTD
 * @version 0.1
 * @date 2021-11-10
 *
 * @copyright Copyright (c) 2021  SHENZHEN LDROBOT CO., LTD. All rights
 * reserved.
 * Licensed under the MIT License (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License in the file LICENSE
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 */
#include <algorithm>
#include <cmath>
#include <limits>
#include <memory>
#include <thread>
#include "ros2_api.h"
#include "ldlidar_driver.h"

// Optional - For rviz2: time shift corrections
#define TIME_SHIFT_SEC 0
#define TIME_SHIFT_NSEC 400000000

constexpr double kRangeFilterMargin = 0.01;

struct ScanAcquisition
{
  uint64_t first_beam_ns;
  uint64_t last_beam_ns;
};

void ToLaserscanMessagePublish(
  const ldlidar::Points2D &src, double lidar_spin_freq, const ScanAcquisition &acquisition,
  const LaserScanSetting &setting, const rclcpp::Node::SharedPtr &node,
  const rclcpp::Publisher<sensor_msgs::msg::LaserScan>::SharedPtr &lidarpub);

void  ToSensorPointCloudMessagePublish(ldlidar::Points2D& src, LaserScanSetting& setting,
  rclcpp::Node::SharedPtr& node, rclcpp::Publisher<sensor_msgs::msg::PointCloud>::SharedPtr& lidarpub);

static float ClassifyScanRange(const ldlidar::PointData &point, const LaserScanSetting &setting)
{
  const float invalid = std::numeric_limits<float>::quiet_NaN();
  const float infinity = std::numeric_limits<float>::infinity();
  if (point.rejected_by_filter ||
    (setting.enable_angle_crop_func && point.angle >= setting.angle_crop_min &&
    point.angle <= setting.angle_crop_max))
  {
    return invalid;
  }
  if (point.distance == 0) {
    return infinity;
  }
  if (point.intensity < setting.min_intensity) {
    return invalid;
  }

  const double range = point.distance / 1000.0;
  if (range < setting.range_min) {
    return -infinity;
  }
  if (range < setting.range_min + kRangeFilterMargin ||
    range > setting.range_max - kRangeFilterMargin)
  {
    return invalid;
  }
  return static_cast<float>(range);
}

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);

  // create a ROS2 Node
  auto node = std::make_shared<rclcpp::Node>("ldlidar_published"); 

  std::string product_name;
	std::string laser_scan_topic_name;
  std::string point_cloud_2d_topic_name;
	std::string port_name;
  LaserScanSetting setting;
	setting.frame_id = "base_laser";
  setting.laser_scan_dir = true;
  setting.enable_angle_crop_func = false;
  setting.angle_crop_min = 0.0;
  setting.angle_crop_max = 0.0;
  setting.min_intensity = 0.0;
  int serial_baudrate = 0;
  bool do_filtering = false;
  setting.do_triplets = false;
  
  ldlidar::LDType lidartypename = ldlidar::LDType::NO_VER;

  // Added to measure average beam count (points per revolution) at start:
  int beam_count = 0;
  int beam_count_i = 0;
  int min_beam_count = std::numeric_limits<int>::max();
  int max_beam_count = 0;

  // Maximum polling/publication rate. Zero publishes every available revolution.
  const double limit_scan_rate = node->declare_parameter<double>("limit_scan_rate", 6.0);
  if (!std::isfinite(limit_scan_rate) || limit_scan_rate < 0.0) {
    RCLCPP_ERROR(node->get_logger(), "limit_scan_rate must be finite and nonnegative");
    rclcpp::shutdown();
    return EXIT_FAILURE;
  }

  rcl_interfaces::msg::ParameterDescriptor startup_descriptor;
  startup_descriptor.read_only = true;
  const auto beam_count_tolerance = node->declare_parameter<int64_t>(
    "beam_count_tolerance", 5, startup_descriptor);
  if (beam_count_tolerance < 1 || beam_count_tolerance > 30) {
    RCLCPP_ERROR(node->get_logger(), "beam_count_tolerance must be an integer from 1 to 30");
    rclcpp::shutdown();
    return EXIT_FAILURE;
  }
  const int beam_count_cutoff = static_cast<int>(beam_count_tolerance);

  setting.range_min = node->declare_parameter<double>("range_min", 0.1, startup_descriptor);
  setting.range_max = node->declare_parameter<double>("range_max", 12.0, startup_descriptor);
  if (!std::isfinite(setting.range_min) || !std::isfinite(setting.range_max) ||
    setting.range_min < 0.0 || setting.range_max > std::numeric_limits<float>::max() ||
    setting.range_min + kRangeFilterMargin >= setting.range_max - kRangeFilterMargin)
  {
    RCLCPP_ERROR(
      node->get_logger(),
      "range_min and range_max must be finite LaserScan bounds in meters, with "
      "a nonnegative minimum and room for the 0.01 m filter margin at each end");
    rclcpp::shutdown();
    return EXIT_FAILURE;
  }

  // declare ros2 param
  node->declare_parameter<std::string>("product_name", product_name);
  node->declare_parameter<std::string>("laser_scan_topic_name", laser_scan_topic_name);
  node->declare_parameter<std::string>("point_cloud_2d_topic_name", point_cloud_2d_topic_name);
  node->declare_parameter<std::string>("frame_id", setting.frame_id);
  node->declare_parameter<std::string>("port_name", port_name);
  node->declare_parameter<int>("serial_baudrate", serial_baudrate);
  node->declare_parameter<bool>("laser_scan_dir", setting.laser_scan_dir);
  node->declare_parameter<bool>("enable_angle_crop_func", setting.enable_angle_crop_func);
  node->declare_parameter<double>("angle_crop_min", setting.angle_crop_min);
  node->declare_parameter<double>("angle_crop_max", setting.angle_crop_max);
  node->declare_parameter<int>("min_intensity", setting.min_intensity);
  node->declare_parameter<bool>("do_filtering", do_filtering);
  node->declare_parameter<bool>("do_triplets", setting.do_triplets);

  // get ros2 param
  node->get_parameter("product_name", product_name);
  node->get_parameter("laser_scan_topic_name", laser_scan_topic_name);
  node->get_parameter("point_cloud_2d_topic_name", point_cloud_2d_topic_name);
  node->get_parameter("frame_id", setting.frame_id);
  node->get_parameter("port_name", port_name);
  node->get_parameter("serial_baudrate", serial_baudrate);
  node->get_parameter("laser_scan_dir", setting.laser_scan_dir);
  node->get_parameter("enable_angle_crop_func", setting.enable_angle_crop_func);
  node->get_parameter("angle_crop_min", setting.angle_crop_min);
  node->get_parameter("angle_crop_max", setting.angle_crop_max);
  node->get_parameter("min_intensity", setting.min_intensity);
  node->get_parameter("do_filtering", do_filtering); // use Points2D Slbf::NearFilter
  node->get_parameter("do_triplets", setting.do_triplets); // combine beams into triplets, cut beams count by three

  ldlidar::LDLidarDriver* lidar_drv = new ldlidar::LDLidarDriver();

  RCLCPP_INFO(node->get_logger(), "LDLiDAR SDK Pack Version is:%s", lidar_drv->GetLidarSdkVersionNumber().c_str());
  RCLCPP_INFO(node->get_logger(), "ROS2 param input:");
  RCLCPP_INFO(node->get_logger(), "<laser_scan_topic_name>: %s", laser_scan_topic_name.c_str());
  RCLCPP_INFO(node->get_logger(), "<point_cloud_2d_topic_name>: %s", point_cloud_2d_topic_name.c_str());
  RCLCPP_INFO(node->get_logger(), "<frame_id>: %s", setting.frame_id.c_str());
  RCLCPP_INFO(node->get_logger(), "<port_name>: %s ", port_name.c_str());
  RCLCPP_INFO(node->get_logger(), "<serial_baudrate>: %d ", serial_baudrate);
  RCLCPP_INFO(node->get_logger(), "<laser_scan_dir>: %s", (setting.laser_scan_dir?"Counterclockwise":"Clockwise"));
  RCLCPP_INFO(node->get_logger(), "<enable_angle_crop_func>: %s", (setting.enable_angle_crop_func?"true":"false"));
  RCLCPP_INFO(node->get_logger(), "<angle_crop_min>: %f", setting.angle_crop_min);
  RCLCPP_INFO(node->get_logger(), "<angle_crop_max>: %f", setting.angle_crop_max);
  RCLCPP_INFO(node->get_logger(), "<beam_count_tolerance>: %d (exclusive cutoff)", beam_count_cutoff);
  RCLCPP_INFO(node->get_logger(), "LaserScan range: %g to %g m", setting.range_min, setting.range_max);
  RCLCPP_INFO(node->get_logger(), "<min_intensity>: %d ", setting.min_intensity);
  RCLCPP_INFO(node->get_logger(), "<do_filtering>: %d ", do_filtering);
  RCLCPP_INFO(node->get_logger(), "<do_triplets>: %d ", setting.do_triplets);

  if (port_name.empty()) {
    RCLCPP_ERROR(node->get_logger(), "fail, port_name is empty!");
    exit(EXIT_FAILURE);
  }

  // Stamp received packets in the same clock domain as the ROS messages.
  lidar_drv->RegisterGetTimestampFunctional([clock = node->get_clock()]() {
    return static_cast<uint64_t>(std::max<int64_t>(0, clock->now().nanoseconds()));
  });

  // make sure: .../ldlidar_driver/src/lipkg.cpp:224 - commented out exclusion of LD_14P_* in the if statement
  lidar_drv->EnableFilterAlgorithnmProcess(do_filtering);
  
  if(!strcmp(product_name.c_str(), "LDLiDAR_LD14")) {
    lidartypename = ldlidar::LDType::LD_14;
  } else if(!strcmp(product_name.c_str(), "LDLiDAR_LD14P")) {
    lidartypename = ldlidar::LDType::LD_14P_4000HZ;  // the measurement frequency of lidar is 4kHz.
  } else {
    RCLCPP_ERROR(node->get_logger(),"Error, input param <product_name> is fail!!");
    exit(EXIT_FAILURE);
  }

  if (lidar_drv->Start(lidartypename, port_name, serial_baudrate)) {
    RCLCPP_INFO(node->get_logger(), "ldlidar node start is success");
  } else {
    RCLCPP_ERROR(node->get_logger(), "ldlidar node start is fail");
    exit(EXIT_FAILURE);
  }

  if (lidar_drv->WaitLidarCommConnect(3500)) {
    RCLCPP_INFO(node->get_logger(), "ldlidar communication is normal.");
  } else {
    RCLCPP_ERROR(node->get_logger(), "ldlidar communication is abnormal.");
    exit(EXIT_FAILURE);
  }

  // create ldlidar data topic and publisher
  rclcpp::Publisher<sensor_msgs::msg::LaserScan>::SharedPtr lidar_pub_laserscan = 
      node->create_publisher<sensor_msgs::msg::LaserScan>(laser_scan_topic_name, 10);
  
  rclcpp::Publisher<sensor_msgs::msg::PointCloud>::SharedPtr lidar_pub_pointcloud = 
      node->create_publisher<sensor_msgs::msg::PointCloud>(point_cloud_2d_topic_name, 10);

  std::unique_ptr<rclcpp::WallRate> scan_rate;
  if (limit_scan_rate > 0.0) {
    scan_rate = std::make_unique<rclcpp::WallRate>(limit_scan_rate);
    RCLCPP_INFO(node->get_logger(), "Scan rate limited to %.2f Hz", limit_scan_rate);
  } else {
    RCLCPP_INFO(node->get_logger(), "Scan rate follows available LiDAR revolutions");
  }

  ldlidar::Points2D laser_scan_points_raw;
  ldlidar::Points2D laser_scan_points;

  RCLCPP_INFO(node->get_logger(), "start normal, pub lidar data");

  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node);

  while (rclcpp::ok() && ldlidar::LDLidarDriver::IsOk()) {
    // Service parameter requests and other ROS callbacks while publishing scans.
    executor.spin_some();
  
    switch (lidar_drv->GetLaserScanData(laser_scan_points_raw, 1500)){
      case ldlidar::LidarStatus::NORMAL: {
        double lidar_scan_freq = 0;
        lidar_drv->GetLidarScanFreq(lidar_scan_freq);
        int n_points = static_cast<int>(laser_scan_points_raw.size());

        int n_samples = 20;
        if(beam_count_i++ < n_samples) {
          // Measure average beam count (points per revolution) at start:
          if(beam_count_i > 1) {
            // skip the first sample, it is messed up
            beam_count += n_points;
            min_beam_count = std::min(min_beam_count, n_points);
            max_beam_count = std::max(max_beam_count, n_points);
          }
          //RCLCPP_INFO(node->get_logger(), "LIDAR beam count: %d", n_points);
          if(beam_count_i == n_samples) {
            beam_count = beam_count / (n_samples - 1);

            beam_count = (beam_count / 3) * 3; // ensure it consists of triples for filtering

            RCLCPP_INFO(
              node->get_logger(), "LIDAR: Average beam count: %d (min: %d, max: %d, n_samples: %d)",
              beam_count, min_beam_count, max_beam_count, n_samples);
          }
        } else if (std::abs(n_points - beam_count) < beam_count_cutoff) {
          // Save acquisition timing before trimming, padding, or combining beams.
          const ScanAcquisition acquisition{
            laser_scan_points_raw.front().stamp, laser_scan_points_raw.back().stamp};
          // ensure the size of points vector is constant between revolutions:
          laser_scan_points_raw.resize(beam_count, laser_scan_points_raw.back());

          if(setting.do_triplets) {

            laser_scan_points.clear();

            // combine beams into triplets, cut beams count by three:
            for(int i = 1; i < beam_count - 2 ;i += 3) {

              int p_intensity = 0;
              int p_distance = 0;
              int p_count = 0;
              int no_echo_count = 0;
              int no_echo_intensity = 0;

              const ldlidar::PointData *closest = nullptr;
              for (int j = i - 1; j < i + 2; ++j) {
                const auto &point = laser_scan_points_raw.at(j);
                const float range = ClassifyScanRange(point, setting);
                if (std::isfinite(range)) {
                  p_distance += point.distance;
                  p_intensity += point.intensity;
                  ++p_count;
                } else if (range == std::numeric_limits<float>::infinity()) {
                  ++no_echo_count;
                  no_echo_intensity += point.intensity;
                } else if (range == -std::numeric_limits<float>::infinity() &&
                  (closest == nullptr || point.distance < closest->distance))
                {
                  closest = &point;
                }
              }

              const auto &middle = laser_scan_points_raw.at(i);
              auto pd = ldlidar::PointData(middle.angle, 0, 0, middle.stamp, middle.x, middle.y);
              if (closest != nullptr) {
                pd.distance = closest->distance;
                pd.intensity = closest->intensity;
              } else if (p_count > 0) {
                pd.distance = p_distance / p_count;
                pd.intensity = p_intensity / p_count;
              } else if (no_echo_count == 3) {
                pd.intensity = no_echo_intensity / no_echo_count;
              } else {
                pd.rejected_by_filter = true;
              }

              laser_scan_points.push_back(pd);
            }

            //RCLCPP_INFO(node->get_logger(), "LIDAR beam count: %d  %d  %d", beam_count, static_cast<int>(laser_scan_points_raw.size()), static_cast<int>(laser_scan_points.size()));

            ToLaserscanMessagePublish(
              laser_scan_points, lidar_scan_freq, acquisition, setting, node, lidar_pub_laserscan);
            ToSensorPointCloudMessagePublish(laser_scan_points, setting, node, lidar_pub_pointcloud);

          } else {
 
            ToLaserscanMessagePublish(
              laser_scan_points_raw, lidar_scan_freq, acquisition, setting, node, lidar_pub_laserscan);
            ToSensorPointCloudMessagePublish(laser_scan_points_raw, setting, node, lidar_pub_pointcloud);
 
          }
        } else {
          RCLCPP_WARN(
            node->get_logger(),
            "LIDAR beam count: %d (expected %d with a difference of less than %d, n_samples: %d)",
            n_points, beam_count, beam_count_cutoff, n_samples);
        }
        break;
      }
      case ldlidar::LidarStatus::DATA_TIME_OUT: {
        RCLCPP_ERROR(node->get_logger(), "ldlidar point cloud data publish time out, please check your lidar device.");
        lidar_drv->Stop();
        break;
      }
      case ldlidar::LidarStatus::DATA_WAIT: {
        break;
      }
      default:
        break;
    }

    if (scan_rate) {
      scan_rate->sleep();
    } else {
      // The SDK returns DATA_WAIT without blocking between complete frames.
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
  }

  lidar_drv->Stop();

  delete lidar_drv;
  lidar_drv = nullptr;

  RCLCPP_INFO(node->get_logger(), "this node of ldlidar_published is end");
  rclcpp::shutdown();

  return 0;
}

void ToLaserscanMessagePublish(
  const ldlidar::Points2D &src, double lidar_spin_freq, const ScanAcquisition &acquisition,
  const LaserScanSetting &setting, const rclcpp::Node::SharedPtr &node,
  const rclcpp::Publisher<sensor_msgs::msg::LaserScan>::SharedPtr &lidarpub) {
  if (src.empty() || !std::isfinite(lidar_spin_freq) || lidar_spin_freq <= 0.0) {
    return;
  }
  if (acquisition.first_beam_ns == 0 || acquisition.last_beam_ns < acquisition.first_beam_ns) {
    RCLCPP_WARN_THROTTLE(
      node->get_logger(), *node->get_clock(), 5000,
      "Skipping LaserScan without valid acquisition timestamps");
    return;
  }

  const int beam_size = static_cast<int>(src.size());
  const float angle_min = 0.0f;
  const float angle_max = beam_size > 1 ? 2 * M_PI : 0.0f;
  const float angle_increment = beam_size > 1 ? angle_max / (beam_size - 1) : 0.0f;
  const double acquisition_span =
    (acquisition.last_beam_ns - acquisition.first_beam_ns) * 1e-9;

  sensor_msgs::msg::LaserScan output;
  // Keep increasing angles for consumers such as SLAM Toolbox. When the
  // array is reversed, index zero was acquired last and time runs backward.
  const uint64_t first_bin_ns = beam_size > 1 && setting.laser_scan_dir ?
    acquisition.last_beam_ns : acquisition.first_beam_ns;
  output.header.stamp = rclcpp::Time(first_bin_ns, node->get_clock()->get_clock_type());
  output.header.frame_id = setting.frame_id;
  output.angle_min = angle_min;
  output.angle_max = angle_max;
  output.range_min = setting.range_min;
  output.range_max = setting.range_max;
  output.angle_increment = angle_increment;
  output.scan_time = 1.0 / lidar_spin_freq;
  output.time_increment = beam_size > 1 ?
    (setting.laser_scan_dir ? -acquisition_span : acquisition_span) / (beam_size - 1) : 0.0;
  // First fill all the data with Nan
  output.ranges.assign(beam_size, std::numeric_limits<float>::quiet_NaN());
  output.intensities.assign(beam_size, std::numeric_limits<float>::quiet_NaN());
  for (const auto &point : src) {
    const float range = ClassifyScanRange(point, setting);
    if (std::isnan(range)) {
      continue;
    }

    const float angle = ANGLE_TO_RADIAN(point.angle);
    int index = beam_size > 1 ?
      static_cast<int>(std::ceil((angle - angle_min) / angle_increment)) : 0;
    if (index < 0 || index >= beam_size) {
      continue;
    }
    if (setting.laser_scan_dir) {
      index = beam_size - index - 1;
    }

    // Keep the closest hit and its intensity when samples share a bin.
    if (std::isnan(output.ranges[index]) || range < output.ranges[index]) {
      output.ranges[index] = range;
      output.intensities[index] = point.intensity;
    }
  }
  lidarpub->publish(output);
}

void  ToSensorPointCloudMessagePublish(ldlidar::Points2D& src, LaserScanSetting& setting,
  rclcpp::Node::SharedPtr& node, rclcpp::Publisher<sensor_msgs::msg::PointCloud>::SharedPtr& lidarpub) {
  
  rclcpp::Time start_scan_time;
  double scan_time;
  float time_increment;
  static rclcpp::Time end_scan_time;
  static bool first_scan = true;

  ldlidar::Points2D dst = src;

  start_scan_time = node->now();
  scan_time = (start_scan_time.seconds() - end_scan_time.seconds());

  if (first_scan) {
    first_scan = false;
    end_scan_time = start_scan_time;
    return;
  }

  if (setting.laser_scan_dir) {
    for (auto&point : dst) {
      point.angle = 360.f - point.angle;
      if (point.angle < 0) {
        point.angle += 360.f;
      }
    }
  } 

  int frame_points_num = static_cast<int>(dst.size());

  sensor_msgs::msg::PointCloud output;

  output.header.stamp = start_scan_time;
  //output.header.stamp = start_scan_time - rclcpp::Duration(TIME_SHIFT_SEC, TIME_SHIFT_NSEC);
  output.header.frame_id = setting.frame_id;

  sensor_msgs::msg::ChannelFloat32 defaultchannelval[3];

  defaultchannelval[0].name = std::string("intensity");
  defaultchannelval[0].values.assign(frame_points_num, std::numeric_limits<float>::quiet_NaN());
  // output.channels.assign(1, defaultchannelval);
  output.channels.push_back(defaultchannelval[0]);

  if (frame_points_num <= 1) {
    time_increment = 0;
  } else {
    time_increment = static_cast<float>(scan_time / (double)(frame_points_num - 1));
  }
  defaultchannelval[1].name = std::string("timeincrement");
  defaultchannelval[1].values.assign(1, time_increment);
  output.channels.push_back(defaultchannelval[1]);
  
  defaultchannelval[2].name = std::string("scantime");
  defaultchannelval[2].values.assign(1, scan_time);
  output.channels.push_back(defaultchannelval[2]);

  geometry_msgs::msg::Point32 points_xyz_defaultval;
  points_xyz_defaultval.x = std::numeric_limits<float>::quiet_NaN();
  points_xyz_defaultval.y = std::numeric_limits<float>::quiet_NaN();
  points_xyz_defaultval.z = std::numeric_limits<float>::quiet_NaN();
  output.points.assign(frame_points_num, points_xyz_defaultval);

  for (int i = 0; i < frame_points_num; i++) {
    float range = dst[i].distance / 1000.f;  // distance unit transform to meters
    float intensity = dst[i].intensity;      // laser receive intensity 
    float dir_angle = ANGLE_TO_RADIAN(dst[i].angle);
    //  Convert polar coordinates to Cartesian coordinates:
    output.points[i].x = range * cos(dir_angle);
    output.points[i].y = range * sin(dir_angle);
    output.points[i].z = 0.0;
    output.channels[0].values[i] = intensity;
  }
  lidarpub->publish(output);
  end_scan_time = start_scan_time;
}

/********************* (C) COPYRIGHT SHENZHEN LDROBOT CO., LTD *******END OF FILE ********/
