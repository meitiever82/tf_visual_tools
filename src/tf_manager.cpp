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

#include <tf_visual_tools/tf_manager.hpp>

namespace tf_visual_tools
{

  RvizTFPublisher::RvizTFPublisher()
      : Node("tf_publisher")
  {
    manage_existing_tf_ = this->declare_parameter("manage_existing_tf", false);
    managed_children_ = this->declare_parameter<std::vector<std::string>>(
        "managed_children", std::vector<std::string>{});
    // Ordinary tf_visual_tools must not claim the vehicle's static TF topic.
    // Only the isolated calibration proxy may publish calibrated static TF.
    if (manage_existing_tf_)
      static_tf_pub_ = this->create_publisher<tf2_msgs::msg::TFMessage>(
          "/tf_static", rclcpp::QoS(100).transient_local());
    tf_pub_ = this->create_publisher<tf2_msgs::msg::TFMessage>("/tf", rclcpp::QoS(100));
    create_tf_sub_ = this->create_subscription<geometry_msgs::msg::TransformStamped>(
        "/rviz_tf_create", 10, std::bind(&RvizTFPublisher::createTF, this, std::placeholders::_1));
    enable_tf_sub_ = this->create_subscription<geometry_msgs::msg::TransformStamped>(
        "/rviz_tf_enable", 10, std::bind(&RvizTFPublisher::enableTF, this, std::placeholders::_1));
    remove_tf_sub_ = this->create_subscription<geometry_msgs::msg::TransformStamped>(
        "/rviz_tf_remove", 10, std::bind(&RvizTFPublisher::removeTF, this, std::placeholders::_1));
    update_tf_sub_ = this->create_subscription<geometry_msgs::msg::TransformStamped>(
        "/rviz_tf_update", 10, std::bind(&RvizTFPublisher::updateTF, this, std::placeholders::_1));
    if (manage_existing_tf_)
    {
      auto calibration_qos = rclcpp::QoS(1).transient_local();
      create_tf_sub_ = this->create_subscription<geometry_msgs::msg::TransformStamped>(
          "/rviz_tf_calibration_create", calibration_qos,
          std::bind(&RvizTFPublisher::createTF, this, std::placeholders::_1));
      enable_tf_sub_ = this->create_subscription<geometry_msgs::msg::TransformStamped>(
          "/rviz_tf_calibration_enable", calibration_qos,
          std::bind(&RvizTFPublisher::enableTF, this, std::placeholders::_1));
      remove_tf_sub_ = this->create_subscription<geometry_msgs::msg::TransformStamped>(
          "/rviz_tf_calibration_remove", calibration_qos,
          std::bind(&RvizTFPublisher::removeTF, this, std::placeholders::_1));
      update_tf_sub_ = this->create_subscription<geometry_msgs::msg::TransformStamped>(
          "/rviz_tf_calibration_update", calibration_qos,
          std::bind(&RvizTFPublisher::updateTF, this, std::placeholders::_1));
      original_tf_sub_ = this->create_subscription<tf2_msgs::msg::TFMessage>(
          "/tf_original", rclcpp::QoS(100),
          [this](const tf2_msgs::msg::TFMessage::SharedPtr msg) { receiveOriginalTF(msg, false); });
      original_static_tf_sub_ = this->create_subscription<tf2_msgs::msg::TFMessage>(
          "/tf_static_original", rclcpp::QoS(100).transient_local(),
          [this](const tf2_msgs::msg::TFMessage::SharedPtr msg) { receiveOriginalTF(msg, true); });
      RCLCPP_WARN(get_logger(), "TF calibration proxy active. Original topics: /tf_original and /tf_static_original");
    }
  }

  void RvizTFPublisher::receiveOriginalTF(const tf2_msgs::msg::TFMessage::SharedPtr msg, bool is_static)
  {
    tf2_msgs::msg::TFMessage forwarded;
    {
      std::lock_guard<std::mutex> lock(tf_mutex_);
      auto &cache = is_static ? original_static_tfs_ : original_dynamic_tfs_;
      for (const auto &tf : msg->transforms)
      {
        cache[tf.header.frame_id + "/" + tf.child_frame_id] = tf;
        if (!isOverridden(tf))
          forwarded.transforms.push_back(tf);
      }
    }
    if (forwarded.transforms.empty())
      return;
    if (is_static)
      static_tf_pub_->publish(forwarded);
    else
      tf_pub_->publish(forwarded);
  }

  void RvizTFPublisher::createTF(const geometry_msgs::msg::TransformStamped::SharedPtr create_tf_msg)
  {
    if (manage_existing_tf_ &&
        std::find(managed_children_.begin(), managed_children_.end(), create_tf_msg->child_frame_id) == managed_children_.end())
    {
      RCLCPP_WARN(get_logger(), "Ignoring unmanaged TF %s in calibration proxy mode.",
                  create_tf_msg->child_frame_id.c_str());
      return;
    }
    std::lock_guard<std::mutex> lock(tf_mutex_);
    for (auto &tf : active_tfs_)
    {
      if (create_tf_msg->child_frame_id == tf.child_frame_id &&
          create_tf_msg->header.frame_id == tf.header.frame_id)
      {
        tf.transform = create_tf_msg->transform;
        return;
      }
    }
    active_tfs_.push_back(*create_tf_msg);
  }

  void RvizTFPublisher::enableTF(const geometry_msgs::msg::TransformStamped::SharedPtr enable_tf_msg)
  {
    if (manage_existing_tf_ &&
        std::find(managed_children_.begin(), managed_children_.end(), enable_tf_msg->child_frame_id) == managed_children_.end())
      return;
    for (auto &tf : active_tfs_)
    {
      if (tf.child_frame_id == enable_tf_msg->child_frame_id &&
          tf.header.frame_id == enable_tf_msg->header.frame_id)
      {
        tf.transform = enable_tf_msg->transform;
        break;
      }
    }
    if (std::none_of(active_tfs_.begin(), active_tfs_.end(), [enable_tf_msg](const auto &tf) {
      return tf.child_frame_id == enable_tf_msg->child_frame_id &&
             tf.header.frame_id == enable_tf_msg->header.frame_id;
    }))
      active_tfs_.push_back(*enable_tf_msg);
    const std::string key = enable_tf_msg->header.frame_id + "/" + enable_tf_msg->child_frame_id;
    if (std::find(overridden_tfs_.begin(), overridden_tfs_.end(), key) == overridden_tfs_.end())
      overridden_tfs_.push_back(key);
    if (manage_existing_tf_)
      publishCalibratedTF(*enable_tf_msg);
  }

  void RvizTFPublisher::removeTF(const geometry_msgs::msg::TransformStamped::SharedPtr remove_tf_msg)
  {
    std::lock_guard<std::mutex> lock(tf_mutex_);
    const std::string key = remove_tf_msg->header.frame_id + "/" + remove_tf_msg->child_frame_id;
    overridden_tfs_.erase(std::remove(overridden_tfs_.begin(), overridden_tfs_.end(), key), overridden_tfs_.end());
    active_tfs_.erase(std::remove_if(active_tfs_.begin(), active_tfs_.end(),
        [remove_tf_msg](const auto &tf) {
          return tf.header.frame_id == remove_tf_msg->header.frame_id &&
                 tf.child_frame_id == remove_tf_msg->child_frame_id;
        }), active_tfs_.end());
    if (manage_existing_tf_)
      publishRestoredTF(*remove_tf_msg);
  }

  void RvizTFPublisher::updateTF(const geometry_msgs::msg::TransformStamped::SharedPtr update_tf_msg)
  {
    std::lock_guard<std::mutex> lock(tf_mutex_);
    for (std::size_t i = 0; i < active_tfs_.size(); i++)
    {
      if (update_tf_msg->child_frame_id.compare(active_tfs_[i].child_frame_id) == 0 &&
          update_tf_msg->header.frame_id.compare(active_tfs_[i].header.frame_id) == 0)
      {
        active_tfs_[i].transform = update_tf_msg->transform;
        if (manage_existing_tf_ && isOverridden(active_tfs_[i]))
          publishCalibratedTF(active_tfs_[i]);
      }
    }
  }

  bool RvizTFPublisher::isOverridden(const geometry_msgs::msg::TransformStamped &tf) const
  {
    const std::string key = tf.header.frame_id + "/" + tf.child_frame_id;
    return std::find(overridden_tfs_.begin(), overridden_tfs_.end(), key) != overridden_tfs_.end();
  }

  void RvizTFPublisher::publishCalibratedTF(const geometry_msgs::msg::TransformStamped &tf)
  {
    geometry_msgs::msg::TransformStamped calibrated_tf = tf;
    calibrated_tf.header.stamp = this->get_clock()->now();
    tf2_msgs::msg::TFMessage msg;
    msg.transforms.push_back(calibrated_tf);
    // Do not add a dynamic competitor to a transform sourced from /tf_static.
    if (original_static_tfs_.count(tf.header.frame_id + "/" + tf.child_frame_id))
      static_tf_pub_->publish(msg);
    else
      tf_pub_->publish(msg);
  }

  void RvizTFPublisher::publishRestoredTF(const geometry_msgs::msg::TransformStamped &tf)
  {
    const std::string key = tf.header.frame_id + "/" + tf.child_frame_id;
    tf2_msgs::msg::TFMessage restored;
    if (original_static_tfs_.count(key))
    {
      restored.transforms.push_back(original_static_tfs_.at(key));
      static_tf_pub_->publish(restored);
    }
    if (original_dynamic_tfs_.count(key))
    {
      restored.transforms.clear();
      restored.transforms.push_back(original_dynamic_tfs_.at(key));
      tf_pub_->publish(restored);
    }
  }

  void RvizTFPublisher::publishOverriddenTFs()
  {
    for (const auto &tf : active_tfs_)
    {
      if (isOverridden(tf))
        publishCalibratedTF(tf);
    }
  }

  void RvizTFPublisher::publishTFs()
  {
    std::lock_guard<std::mutex> lock(tf_mutex_);
    if (manage_existing_tf_)
    {
      publishOverriddenTFs();
      return;
    }
    tf2_msgs::msg::TFMessage msg;
    for (auto tf : active_tfs_)
    {
      tf.header.stamp = this->get_clock()->now();
      msg.transforms.push_back(tf);
    }
    if (!msg.transforms.empty())
      tf_pub_->publish(msg);
  }

} // namespace tf_visual_tools
