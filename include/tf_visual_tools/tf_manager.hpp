/****************************************************************************************************
 *  Software License Agreement (BSD License)
 *
 *  Copyright 2017, Andy McEvoy
 *
 *  Redistribution and use in source and binary forms, with or without modification, are permitted
 *  provided that the following conditions are met:
 *
 *  1. Redistributions of source code must retain the above copyright notice, this list of conditions
 *  and the following disclaimer.
 *
 *  2. Redistributions in binary form must reproduce the above copyright notice, this list of
 *  conditions and the following disclaimer in the documentation and/or other materials provided
 *  with the distribution.
 *
 *  3. Neither the name of the copyright holder nor the names of its contributors may be used to
 *  endorse or promote products derived from this software without specific prior written permission.
 *
 *  THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS" AND ANY EXPRESS OR
 *  IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND
 *  FITNESS FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR
 *  CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL
 *  DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS OF USE,
 *  DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER
 *  IN CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT
 *  OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
 ****************************************************************************************************/
/*
 * Author(s) : Andy McEvoy ( mcevoy.andy@gmail.com )
 * Desc      : implementation of TFRemoteReceiver. See H file for documentation.
 * Created   : 09 - May - 2017
 */

/*
 * Copyright (c) 2025 Fraunhofer Institute for Integrated Circuits
 * Changes to project: Ported from ROS 1 to ROS 2
 * Author(s) : Gokhul Raj Ravikumar (gokhulraj6200@gmail.com)
 * Maintainer(s) : Sebastian Zarnack (sebastian.zarnack@iis.fraunhofer.de)
 * Created   : 2025 - April - 29
 */

#ifndef RVIZ_TF_PUBLISHER_H_
#define RVIZ_TF_PUBLISHER_H_

#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <tf2_ros/transform_broadcaster.h>
#include <tf2/transform_datatypes.h>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2_ros/static_transform_broadcaster.h>
#include <tf2_msgs/msg/tf_message.hpp>
#include <tf_visual_tools/srv/snapshot.hpp>
#include <tf_visual_tools/tf_snapshot.hpp>

#include <vector>
#include <map>
#include <mutex>
#include <string>
#include <algorithm>

namespace tf_visual_tools
{
class RvizTFPublisher : public rclcpp::Node
{
public:
  RvizTFPublisher();
  /// Wall-timer callback; also drives forwarding in proxy mode.
  void publishTFs();

private:
  void receiveOriginalTF(const tf2_msgs::msg::TFMessage::SharedPtr msg, bool is_static);
  void publishCalibratedTF(const geometry_msgs::msg::TransformStamped & tf);
  bool isOverridden(const geometry_msgs::msg::TransformStamped & tf) const;
  void publishOverriddenTFs();
  void publishRestoredTF(const geometry_msgs::msg::TransformStamped & tf);
  bool transformEqual(
    const geometry_msgs::msg::Transform & left,
    const geometry_msgs::msg::Transform & right) const;
  void fillSnapshotResponse(
    const std::map<std::string, SnapshotEntry> & entries,
    tf_visual_tools::srv::Snapshot::Response::SharedPtr response);
  /// Publish on /tf_static; a no-op outside proxy mode, where no such publisher exists.
  void publishStatic(const tf2_msgs::msg::TFMessage & message);
  void removeTF(const geometry_msgs::msg::TransformStamped::SharedPtr remove_tf_msg);
  void createTF(const geometry_msgs::msg::TransformStamped::SharedPtr create_tf_msg);
  void enableTF(const geometry_msgs::msg::TransformStamped::SharedPtr enable_tf_msg);
  void updateTF(const geometry_msgs::msg::TransformStamped::SharedPtr update_tf_msg);
  void saveSnapshot(
    const tf_visual_tools::srv::Snapshot::Request::SharedPtr request,
    tf_visual_tools::srv::Snapshot::Response::SharedPtr response);
  void loadSnapshot(
    const tf_visual_tools::srv::Snapshot::Request::SharedPtr request,
    tf_visual_tools::srv::Snapshot::Response::SharedPtr response);
  void publishCachedTFs();
  void checkCompetingPublishers();

  rclcpp::TimerBase::SharedPtr conflict_timer_;
  rclcpp::TimerBase::SharedPtr publish_timer_;
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr forwarding_callback_handle_;
  rclcpp::Subscription<geometry_msgs::msg::TransformStamped>::SharedPtr create_tf_sub_;
  rclcpp::Subscription<geometry_msgs::msg::TransformStamped>::SharedPtr enable_tf_sub_;
  rclcpp::Subscription<geometry_msgs::msg::TransformStamped>::SharedPtr remove_tf_sub_;
  rclcpp::Subscription<geometry_msgs::msg::TransformStamped>::SharedPtr update_tf_sub_;
  rclcpp::Subscription<tf2_msgs::msg::TFMessage>::SharedPtr original_tf_sub_;
  rclcpp::Subscription<tf2_msgs::msg::TFMessage>::SharedPtr original_static_tf_sub_;
  rclcpp::Publisher<tf2_msgs::msg::TFMessage>::SharedPtr tf_pub_;
  rclcpp::Publisher<tf2_msgs::msg::TFMessage>::SharedPtr static_tf_pub_;
  rclcpp::Service<tf_visual_tools::srv::Snapshot>::SharedPtr save_snapshot_service_;
  rclcpp::Service<tf_visual_tools::srv::Snapshot>::SharedPtr load_snapshot_service_;

  bool conflict_reported_ = false;
  bool manage_existing_tf_;
  bool forwarding_enabled_;
  // Last value handled by the publish cycle, to catch a false -> true edge.
  bool forwarding_was_enabled_ = false;
  std::mutex tf_mutex_;
  std::vector<std::string> overridden_tfs_;
  std::vector<geometry_msgs::msg::TransformStamped> active_tfs_;
  std::map<std::string, geometry_msgs::msg::TransformStamped> original_dynamic_tfs_;
  std::map<std::string, geometry_msgs::msg::TransformStamped> original_static_tfs_;
};
} // namespace tf_visual_tools

#endif
