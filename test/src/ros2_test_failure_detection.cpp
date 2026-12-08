/*
 * Copyright (c) 2026, the mcl_3dl authors
 * All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions are met:
 *
 *     * Redistributions of source code must retain the above copyright
 *       notice, this list of conditions and the following disclaimer.
 *     * Redistributions in binary form must reproduce the above copyright
 *       notice, this list of conditions and the following disclaimer in the
 *       documentation and/or other materials provided with the distribution.
 *     * Neither the name of the copyright holder nor the names of its
 *       contributors may be used to endorse or promote products derived from
 *       this software without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
 * AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
 * IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
 * ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT OWNER OR CONTRIBUTORS BE
 * LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
 * CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
 * SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
 * INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
 * CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
 * ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 * POSSIBILITY OF SUCH DAMAGE.
 */

#include <gtest/gtest.h>

#include <array>
#include <chrono>
#include <vector>

#include "geometry_msgs/msg/pose_with_covariance_stamped.hpp"
#include "geometry_msgs/msg/vector3_stamped.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "sensor_msgs/point_cloud2_iterator.hpp"

namespace
{
// A box around the origin; 1 x 2 x 2 m at scale 1.
sensor_msgs::msg::PointCloud2 generateBox(const float offset_x, const float scale)
{
  sensor_msgs::msg::PointCloud2 cloud;
  cloud.height = 1;
  cloud.is_bigendian = false;
  cloud.is_dense = false;
  sensor_msgs::PointCloud2Modifier modifier(cloud);
  modifier.setPointCloud2Fields(
    4, "x", 1, sensor_msgs::msg::PointField::FLOAT32, "y", 1, sensor_msgs::msg::PointField::FLOAT32,
    "z", 1, sensor_msgs::msg::PointField::FLOAT32, "intensity", 1,
    sensor_msgs::msg::PointField::FLOAT32);

  std::vector<std::array<float, 3>> points;
  for (float a = -1; a < 1; a += 0.05) {
    for (float b = -1; b < 1; b += 0.05) {
      points.push_back({a / 2, b, 1.0});
      points.push_back({a / 2, b, -1.0});
      points.push_back({0.5, b, a});
      points.push_back({-0.5, b, a});
      points.push_back({a / 2, 1.0, b});
      points.push_back({a / 2, -1.0, b});
    }
  }

  modifier.resize(points.size());
  cloud.width = points.size();
  sensor_msgs::PointCloud2Iterator<float> iter_x(cloud, "x");
  sensor_msgs::PointCloud2Iterator<float> iter_y(cloud, "y");
  sensor_msgs::PointCloud2Iterator<float> iter_z(cloud, "z");
  for (const auto & p : points) {
    *iter_x = p[0] * scale + offset_x;
    *iter_y = p[1] * scale;
    *iter_z = p[2] * scale;
    ++iter_x;
    ++iter_y;
    ++iter_z;
  }
  return cloud;
}
}  // namespace

class FailureDetection : public ::testing::Test
{
protected:
  rclcpp::Node::SharedPtr node_;
  rclcpp::Subscription<geometry_msgs::msg::Vector3Stamped>::SharedPtr sub_failure_probability_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr sub_aligned_;
  rclcpp::Subscription<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr sub_pose_cov_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_mapcloud_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_cloud_;
  rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr pub_imu_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr pub_odom_;
  rclcpp::Publisher<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr pub_init_;

  geometry_msgs::msg::Vector3Stamped::ConstSharedPtr failure_probability_;
  sensor_msgs::msg::PointCloud2::ConstSharedPtr aligned_;
  geometry_msgs::msg::PoseWithCovarianceStamped::ConstSharedPtr pose_cov_;

  void SetUp() override
  {
    node_ = rclcpp::Node::make_shared("test_failure_detection");

    sub_failure_probability_ = node_->create_subscription<geometry_msgs::msg::Vector3Stamped>(
      "failure_probability", 1,
      [this](const geometry_msgs::msg::Vector3Stamped::ConstSharedPtr & msg) {
        failure_probability_ = msg;
      });
    sub_aligned_ = node_->create_subscription<sensor_msgs::msg::PointCloud2>(
      "mcl_3dl/mrf_aligned", rclcpp::QoS(1).transient_local(),
      [this](const sensor_msgs::msg::PointCloud2::ConstSharedPtr & msg) { aligned_ = msg; });
    sub_pose_cov_ = node_->create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>(
      "amcl_pose", 1,
      [this](const geometry_msgs::msg::PoseWithCovarianceStamped::ConstSharedPtr & msg) {
        pose_cov_ = msg;
      });

    pub_mapcloud_ = node_->create_publisher<sensor_msgs::msg::PointCloud2>(
      "mapcloud", rclcpp::QoS(1).transient_local());
    pub_cloud_ = node_->create_publisher<sensor_msgs::msg::PointCloud2>("cloud", 1);
    pub_imu_ = node_->create_publisher<sensor_msgs::msg::Imu>("imu/data", 1);
    pub_odom_ = node_->create_publisher<nav_msgs::msg::Odometry>("odom", 1);
    pub_init_ = node_->create_publisher<geometry_msgs::msg::PoseWithCovarianceStamped>(
      "initialpose", rclcpp::QoS(1).transient_local());

    geometry_msgs::msg::PoseWithCovarianceStamped pose;
    pose.header.frame_id = "map";
    pose.header.stamp = node_->now();
    pose.pose.pose.orientation.w = 1.0;
    pose.pose.covariance[6 * 0 + 0] = 0.05 * 0.05;
    pose.pose.covariance[6 * 1 + 1] = 0.05 * 0.05;
    pose.pose.covariance[6 * 2 + 2] = 0.05 * 0.05;
    pose.pose.covariance[6 * 5 + 5] = 0.05 * 0.05;
    pub_init_->publish(pose);

    rclcpp::WallRate wait(10);
    for (int i = 0; i < 100 && rclcpp::ok() && !pose_cov_; i++) {
      wait.sleep();
      rclcpp::spin_some(node_);
    }
  }

  // Feeds the scan of the box at scale 1, seen from the robot at x = 1, against
  // the given map until the detector has had time to settle.
  void localizeAgainst(const sensor_msgs::msg::PointCloud2 & map)
  {
    auto map_msg = map;
    map_msg.header.frame_id = "map";
    pub_mapcloud_->publish(map_msg);
    rclcpp::sleep_for(std::chrono::seconds(1));

    failure_probability_ = nullptr;
    aligned_ = nullptr;
    rclcpp::WallRate rate(10);
    for (int i = 0; i < 40 && rclcpp::ok(); ++i) {
      rate.sleep();
      rclcpp::spin_some(node_);

      auto cloud = generateBox(0, 1);
      cloud.header.frame_id = "base_link";
      cloud.header.stamp = node_->now();
      pub_cloud_->publish(cloud);

      sensor_msgs::msg::Imu imu;
      imu.header.frame_id = "base_link";
      imu.header.stamp = node_->now();
      imu.orientation.w = 1;
      imu.linear_acceleration.z = 9.8;
      pub_imu_->publish(imu);

      nav_msgs::msg::Odometry odom;
      odom.header.frame_id = "odom";
      odom.header.stamp = node_->now();
      odom.pose.pose.position.x = 1;
      odom.pose.pose.orientation.w = 1;
      pub_odom_->publish(odom);
    }
  }
};

TEST_F(FailureDetection, Aligned)
{
  localizeAgainst(generateBox(1, 1));
  ASSERT_TRUE(rclcpp::ok());
  ASSERT_TRUE(static_cast<bool>(failure_probability_));
  EXPECT_EQ(failure_probability_->header.frame_id, "base_link");
  EXPECT_GE(failure_probability_->vector.x, 0.0);
  EXPECT_LT(failure_probability_->vector.x, 0.5);
  EXPECT_GE(failure_probability_->vector.y, 0.0);
  EXPECT_LT(failure_probability_->vector.y, 0.5);
  EXPECT_GE(failure_probability_->vector.z, 0.0);
  EXPECT_LT(failure_probability_->vector.z, 0.5);

  ASSERT_TRUE(static_cast<bool>(aligned_));
  EXPECT_EQ(aligned_->header.frame_id, "map");
  EXPECT_GT(aligned_->width * aligned_->height, 0u);
}

TEST_F(FailureDetection, Misaligned)
{
  // No pose puts the scan on a map half as large again.
  localizeAgainst(generateBox(1, 1.5));
  ASSERT_TRUE(rclcpp::ok());
  ASSERT_TRUE(static_cast<bool>(failure_probability_));
  EXPECT_GT(failure_probability_->vector.x, 0.5);
  EXPECT_GT(failure_probability_->vector.y + failure_probability_->vector.z, 0.5);
}

int main(int argc, char ** argv)
{
  testing::InitGoogleTest(&argc, argv);
  rclcpp::init(argc, argv);
  int ret = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return ret;
}
