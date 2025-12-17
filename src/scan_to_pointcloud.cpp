/*
    MIT License

    Copyright (c) 2025 Senming Tan (senmingtan5@gmail.com)

    Permission is hereby granted, free of charge, to any person obtaining a copy
    of this software and associated documentation files (the "Software"), to deal
    in the Software without restriction, including without limitation the rights
    to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
    copies of the Software, and to permit persons to whom the Software is
    furnished to do so, subject to the following conditions:

    The above copyright notice and this permission notice shall be included in all
    copies or substantial portions of the Software.

    THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
    IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
    FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
    AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
    LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
    OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
    SOFTWARE.
*/

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <cmath>
#include <memory>
#include <deque>
#include <mutex>

class ScanToPointCloudSmooth : public rclcpp::Node
{
public:
  ScanToPointCloudSmooth() : Node("scan_to_pointcloud_smooth"),
    tf_buffer_(this->get_clock()),
    tf_listener_(tf_buffer_)
  {
    // 参数
    this->declare_parameter("publish_rate", 10.0);
    this->declare_parameter("odom_buffer_size", 20);
    this->declare_parameter("time_sync_threshold", 0.05);
    this->declare_parameter("max_tf_age", 0.1);
    this->declare_parameter("world_frame", "odom");
    this->declare_parameter("base_frame", "base_link");
    
    publish_rate_ = this->get_parameter("publish_rate").as_double();
    odom_buffer_size_ = this->get_parameter("odom_buffer_size").as_int();
    time_sync_threshold_ = this->get_parameter("time_sync_threshold").as_double();
    max_tf_age_ = this->get_parameter("max_tf_age").as_double();
    world_frame_ = this->get_parameter("world_frame").as_string();
    base_frame_ = this->get_parameter("base_frame").as_string();
    
    // 订阅 LaserScan
    scan_sub_ = this->create_subscription<sensor_msgs::msg::LaserScan>(
      "/scan", rclcpp::SensorDataQoS(),
      std::bind(&ScanToPointCloudSmooth::scanCallback, this, std::placeholders::_1));
    
    // 发布 PointCloud2
    cloud_pub_ = this->create_publisher<sensor_msgs::msg::PointCloud2>("car_pc2", 10);
    
    // 发布里程计
    odom_pub_ = this->create_publisher<nav_msgs::msg::Odometry>("car_odom", 10);
    
    // 定时发布线程
    publish_thread_ = std::thread(&ScanToPointCloudSmooth::publishLoop, this);
    
    // 初始化点云消息
    initPointCloudMsg();
    
    RCLCPP_INFO(this->get_logger(), "Scan to PointCloud2 Smooth converter initialized");
    RCLCPP_INFO(this->get_logger(), "World frame: %s, Base frame: %s", 
                world_frame_.c_str(), base_frame_.c_str());
    RCLCPP_INFO(this->get_logger(), "Publishing at %.1f Hz", publish_rate_);
  }
  
  ~ScanToPointCloudSmooth() {
    running_ = false;
    if (publish_thread_.joinable()) {
      publish_thread_.join();
    }
  }

private:
  struct PoseInfo {
    rclcpp::Time stamp;
    geometry_msgs::msg::Pose pose;
    geometry_msgs::msg::Twist twist;  // 可选的速度信息
  };
  
  struct TimedScan {
    rclcpp::Time stamp;
    sensor_msgs::msg::LaserScan scan;
  };
  
  void initPointCloudMsg() {
    cloud_msg_.header.frame_id = world_frame_;
    cloud_msg_.height = 1;
    cloud_msg_.is_dense = true;
    
    // 设置点云字段
    sensor_msgs::PointCloud2Modifier modifier(cloud_msg_);
    modifier.setPointCloud2Fields(3,
      "x", 1, sensor_msgs::msg::PointField::FLOAT32,
      "y", 1, sensor_msgs::msg::PointField::FLOAT32,
      "z", 1, sensor_msgs::msg::PointField::FLOAT32);
  }
  
  void scanCallback(const sensor_msgs::msg::LaserScan::SharedPtr scan) {
    std::lock_guard<std::mutex> lock(data_mutex_);
    
    TimedScan timed_scan;
    timed_scan.stamp = scan->header.stamp;
    timed_scan.scan = *scan;
    
    scan_buffer_ = timed_scan;  // 只保存最新的扫描
    
    RCLCPP_DEBUG(this->get_logger(), "Received scan with %zu ranges at %.3f", 
                 scan->ranges.size(), timed_scan.stamp.seconds());
  }
  
  bool getTransformAtTime(const rclcpp::Time& time,
                         const std::string& target_frame,
                         const std::string& source_frame,
                         geometry_msgs::msg::TransformStamped& transform) {
    try {
      // 尝试获取指定时间的变换
      transform = tf_buffer_.lookupTransform(
        target_frame, source_frame, time,
        rclcpp::Duration::from_seconds(max_tf_age_));
      return true;
    } catch (tf2::TransformException &ex) {
      RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 1000,
                          "TF lookup at time %.3f failed: %s", 
                          time.seconds(), ex.what());
      
      // 如果获取指定时间失败，尝试获取最新的变换
      try {
        transform = tf_buffer_.lookupTransform(
          target_frame, source_frame, tf2::TimePointZero);
        RCLCPP_DEBUG(this->get_logger(), 
                    "Using latest transform for time %.3f", time.seconds());
        return true;
      } catch (tf2::TransformException &ex2) {
        RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 1000,
                            "Latest TF also failed: %s", ex2.what());
        return false;
      }
    }
  }
  
  geometry_msgs::msg::Pose transformToPose(const geometry_msgs::msg::TransformStamped& tf) {
    geometry_msgs::msg::Pose pose;
    pose.position.x = tf.transform.translation.x;
    pose.position.y = tf.transform.translation.y;
    pose.position.z = tf.transform.translation.z;
    pose.orientation = tf.transform.rotation;
    return pose;
  }
  
  bool interpolatePose(const rclcpp::Time& target_time, 
                      const PoseInfo& pose1, 
                      const PoseInfo& pose2,
                      geometry_msgs::msg::Pose& result) {
    if (pose1.stamp > pose2.stamp) {
      RCLCPP_WARN(this->get_logger(), "Pose timestamps are reversed");
      return false;
    }
    
    // 计算时间差
    double total_duration = (pose2.stamp - pose1.stamp).seconds();
    double target_offset = (target_time - pose1.stamp).seconds();
    
    if (total_duration < 1e-6) {
      result = pose1.pose;
      return true;
    }
    
    double alpha = target_offset / total_duration;
    alpha = std::max(0.0, std::min(1.0, alpha));
    
    // 线性插值位置
    result.position.x = (1.0 - alpha) * pose1.pose.position.x + alpha * pose2.pose.position.x;
    result.position.y = (1.0 - alpha) * pose1.pose.position.y + alpha * pose2.pose.position.y;
    result.position.z = (1.0 - alpha) * pose1.pose.position.z + alpha * pose2.pose.position.z;
    
    // 使用SLERP插值四元数
    tf2::Quaternion q1(pose1.pose.orientation.x,
                       pose1.pose.orientation.y,
                       pose1.pose.orientation.z,
                       pose1.pose.orientation.w);
    
    tf2::Quaternion q2(pose2.pose.orientation.x,
                       pose2.pose.orientation.y,
                       pose2.pose.orientation.z,
                       pose2.pose.orientation.w);
    
    tf2::Quaternion q_interp = q1.slerp(q2, alpha);
    q_interp.normalize();
    
    result.orientation.x = q_interp.x();
    result.orientation.y = q_interp.y();
    result.orientation.z = q_interp.z();
    result.orientation.w = q_interp.w();
    
    return true;
  }
  
  bool getInterpolatedPose(const rclcpp::Time& target_time, geometry_msgs::msg::Pose& result) {
    if (pose_buffer_.size() < 2) {
      return false;
    }
    
    // 寻找目标时间前后的两个位姿
    PoseInfo *pose_before = nullptr;
    PoseInfo *pose_after = nullptr;
    
    for (size_t i = 0; i < pose_buffer_.size(); ++i) {
      if (pose_buffer_[i].stamp <= target_time) {
        pose_before = &pose_buffer_[i];
      }
      if (pose_buffer_[i].stamp >= target_time) {
        pose_after = &pose_buffer_[i];
        break;
      }
    }
    
    if (!pose_before || !pose_after) {
      RCLCPP_DEBUG(this->get_logger(), 
                  "Cannot find poses around time %.3f", target_time.seconds());
      return false;
    }
    
    return interpolatePose(target_time, *pose_before, *pose_after, result);
  }
  
  void convertScanToPointCloud(const sensor_msgs::msg::LaserScan& scan,
                               const geometry_msgs::msg::Pose& robot_pose) {
    // 统计有效点数量
    size_t valid_points = 0;
    for (size_t i = 0; i < scan.ranges.size(); ++i) {
      if (std::isfinite(scan.ranges[i]) && 
          scan.ranges[i] >= scan.range_min && 
          scan.ranges[i] <= scan.range_max) {
        valid_points++;
      }
    }
    
    if (valid_points == 0) {
      cloud_msg_.data.clear();
      cloud_msg_.width = 0;
      return;
    }
    
    // 准备点云数据
    cloud_msg_.header.stamp = scan.header.stamp;  // 使用扫描的时间戳
    cloud_msg_.width = valid_points;
    cloud_msg_.row_step = cloud_msg_.width * cloud_msg_.point_step;
    cloud_msg_.data.resize(cloud_msg_.row_step);
    
    // 使用迭代器
    sensor_msgs::PointCloud2Iterator<float> iter_x(cloud_msg_, "x");
    sensor_msgs::PointCloud2Iterator<float> iter_y(cloud_msg_, "y");
    sensor_msgs::PointCloud2Iterator<float> iter_z(cloud_msg_, "z");
    
    // 转换四元数到旋转矩阵
    tf2::Quaternion q(robot_pose.orientation.x,
                     robot_pose.orientation.y,
                     robot_pose.orientation.z,
                     robot_pose.orientation.w);
    tf2::Matrix3x3 rot(q);
    
    // 转换每个激光点到世界坐标系
    for (size_t i = 0; i < scan.ranges.size(); ++i) {
      if (std::isfinite(scan.ranges[i]) && 
          scan.ranges[i] >= scan.range_min && 
          scan.ranges[i] <= scan.range_max) {
        
        float angle = scan.angle_min + i * scan.angle_increment;
        float range = scan.ranges[i];
        
        // 激光点在base_link下的坐标
        float local_x = range * cos(angle);
        float local_y = range * sin(angle);
        float local_z = 0.0;
        
        // 旋转到世界坐标系
        tf2::Vector3 point_local(local_x, local_y, local_z);
        tf2::Vector3 point_world = rot * point_local;
        
        // 平移到世界坐标系
        point_world.setX(point_world.x() + robot_pose.position.x);
        point_world.setY(point_world.y() + robot_pose.position.y);
        point_world.setZ(point_world.z() + robot_pose.position.z);
        
        // 写入点云
        *iter_x = point_world.x();
        *iter_y = point_world.y();
        *iter_z = point_world.z();
        
        ++iter_x;
        ++iter_y;
        ++iter_z;
      }
    }
  }
  
  void publishLoop() {
    rclcpp::Rate rate(publish_rate_);
    
    while (rclcpp::ok() && running_) {
      // 获取当前时间
      rclcpp::Time now = this->now();
      
      // 检查是否有扫描数据
      bool has_scan = false;
      TimedScan current_scan;
      
      {
        std::lock_guard<std::mutex> lock(data_mutex_);
        has_scan = scan_buffer_.has_value();
        if (has_scan) {
          current_scan = scan_buffer_.value();
        }
      }
      
      if (!has_scan) {
        RCLCPP_DEBUG_THROTTLE(this->get_logger(), *this->get_clock(), 2000,
                             "Waiting for scan data...");
        rate.sleep();
        continue;
      }
      
      try {
        // 1. 获取base_link到odom的变换
        geometry_msgs::msg::TransformStamped base_to_world;
        
        if (!getTransformAtTime(current_scan.stamp, 
                               world_frame_, base_frame_,
                               base_to_world)) {
          RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 1000,
                              "Cannot get base to world transform for time %.3f",
                              current_scan.stamp.seconds());
          rate.sleep();
          continue;
        }
        
        // 2. 转换变换为位姿
        geometry_msgs::msg::Pose robot_pose = transformToPose(base_to_world);
        
        // 3. 存储位姿到缓冲区用于插值
        PoseInfo pose_info;
        pose_info.stamp = current_scan.stamp;
        pose_info.pose = robot_pose;
        
        pose_buffer_.push_back(pose_info);
        if (pose_buffer_.size() > 20) {  // 保持合理的缓冲区大小
          pose_buffer_.pop_front();
        }
        
        // 4. 发布里程计
        publishOdometry(robot_pose, current_scan.stamp);
        
        // 5. 转换并发布点云
        convertScanToPointCloud(current_scan.scan, robot_pose);
        if (cloud_msg_.width > 0) {
          cloud_pub_->publish(cloud_msg_);
          RCLCPP_DEBUG(this->get_logger(), 
                      "Published point cloud with %d points at %.3f", 
                      cloud_msg_.width, current_scan.stamp.seconds());
        }
        
        // 6. 标记已处理的扫描
        {
          std::lock_guard<std::mutex> lock(data_mutex_);
          scan_buffer_.reset();
        }
        
      } catch (const std::exception& e) {
        RCLCPP_ERROR(this->get_logger(), "Error in publish loop: %s", e.what());
      }
      
      rate.sleep();
    }
  }
  
  void publishOdometry(const geometry_msgs::msg::Pose& pose, const rclcpp::Time& stamp) {
    nav_msgs::msg::Odometry odom;
    odom.header.stamp = stamp;
    odom.header.frame_id = world_frame_;
    odom.child_frame_id = base_frame_;
    
    // 位置
    odom.pose.pose = pose;
    
    // 设置协方差
    for (int i = 0; i < 36; i++) {
      odom.pose.covariance[i] = 0.0;
    }
    // 位置协方差
    odom.pose.covariance[0] = 0.01;  // x
    odom.pose.covariance[7] = 0.01;  // y
    odom.pose.covariance[14] = 0.01; // z
    odom.pose.covariance[21] = 0.01; // roll
    odom.pose.covariance[28] = 0.01; // pitch
    odom.pose.covariance[35] = 0.01; // yaw
    
    // 尝试从TF获取速度信息
    geometry_msgs::msg::Twist twist;
    if (estimateTwistFromTF(stamp, twist)) {
      odom.twist.twist = twist;
    } else {
      // 如果没有速度信息，设为0
      odom.twist.twist.linear.x = 0.0;
      odom.twist.twist.linear.y = 0.0;
      odom.twist.twist.linear.z = 0.0;
      odom.twist.twist.angular.x = 0.0;
      odom.twist.twist.angular.y = 0.0;
      odom.twist.twist.angular.z = 0.0;
    }
    
    // 速度协方差
    for (int i = 0; i < 36; i++) {
      odom.twist.covariance[i] = 0.0;
    }
    
    odom_pub_->publish(odom);
    
    RCLCPP_DEBUG(this->get_logger(), 
                "Published odometry at (%.2f, %.2f, %.2f) time %.3f",
                pose.position.x, pose.position.y, pose.position.z,
                stamp.seconds());
  }
  
  bool estimateTwistFromTF(const rclcpp::Time& stamp, geometry_msgs::msg::Twist& twist) {
    if (pose_buffer_.size() < 2) {
      return false;
    }
    
    // 获取最近的两个位姿计算速度
    const auto& pose1 = pose_buffer_[pose_buffer_.size() - 2];
    const auto& pose2 = pose_buffer_.back();
    
    double dt = (pose2.stamp - pose1.stamp).seconds();
    if (dt < 1e-6) {
      return false;
    }
    
    // 计算线速度
    twist.linear.x = (pose2.pose.position.x - pose1.pose.position.x) / dt;
    twist.linear.y = (pose2.pose.position.y - pose1.pose.position.y) / dt;
    twist.linear.z = (pose2.pose.position.z - pose1.pose.position.z) / dt;
    
    // 计算角速度
    tf2::Quaternion q1(pose1.pose.orientation.x,
                      pose1.pose.orientation.y,
                      pose1.pose.orientation.z,
                      pose1.pose.orientation.w);
    
    tf2::Quaternion q2(pose2.pose.orientation.x,
                      pose2.pose.orientation.y,
                      pose2.pose.orientation.z,
                      pose2.pose.orientation.w);
    
    tf2::Quaternion delta_q = q2 * q1.inverse();
    tf2::Vector3 axis = delta_q.getAxis();
    double angle = delta_q.getAngle();
    
    twist.angular.x = axis.x() * angle / dt;
    twist.angular.y = axis.y() * angle / dt;
    twist.angular.z = axis.z() * angle / dt;
    
    return true;
  }
  
  // ROS接口
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_pub_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
  
  // TF
  tf2_ros::Buffer tf_buffer_;
  tf2_ros::TransformListener tf_listener_;
  
  // 数据缓冲区
  std::optional<TimedScan> scan_buffer_;
  std::deque<PoseInfo> pose_buffer_;  // 用于插值的位姿缓冲区
  std::mutex data_mutex_;
  
  // 点云消息
  sensor_msgs::msg::PointCloud2 cloud_msg_;
  
  // 参数
  double publish_rate_;
  int odom_buffer_size_;
  double time_sync_threshold_;
  double max_tf_age_;
  std::string world_frame_;
  std::string base_frame_;
  
  // 线程控制
  std::thread publish_thread_;
  std::atomic<bool> running_{true};
};

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<ScanToPointCloudSmooth>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}