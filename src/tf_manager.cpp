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
#include <cstdio>

namespace tf_visual_tools
{

/// Initialize the TF publisher, subscriptions, proxy services, and forwarding parameters.
RvizTFPublisher::RvizTFPublisher()
: Node("tf_publisher")
{
  manage_existing_tf_ = this->declare_parameter("manage_existing_tf", false);
  forwarding_enabled_ = this->declare_parameter("forwarding_enabled", manage_existing_tf_);
  forwarding_was_enabled_ = forwarding_enabled_;
  // Validate only. This callback runs before the parameter is committed and may
  // be invoked from any executor thread, so it must neither publish nor change
  // the forwarding state; a rejected set would otherwise leave it inconsistent.
  // The next publish cycle notices the false -> true edge and sends the cache.
  forwarding_callback_handle_ = this->add_on_set_parameters_callback(
    [this](const std::vector<rclcpp::Parameter> & parameters) {
      rcl_interfaces::msg::SetParametersResult result;
      result.successful = true;
      for (const auto & parameter : parameters) {
        if (parameter.get_name() == "forwarding_enabled" &&
        parameter.get_type() != rclcpp::ParameterType::PARAMETER_BOOL)
        {
          result.successful = false;
          result.reason = "forwarding_enabled must be a bool";
        }
      }
      return result;
    });

  // A wall timer, not rclcpp::Rate in the main thread: the publish period must
  // stay 20 ms even when use_sim_time makes the ROS clock jump or pause during
  // bag replay. Driving it from the executor also removes the second thread.
  publish_timer_ = this->create_wall_timer(
    std::chrono::milliseconds(20), std::bind(&RvizTFPublisher::publishTFs, this));
  // Ordinary tf_visual_tools must not claim the vehicle's static TF topic.
  // Only the isolated calibration proxy may publish calibrated static TF.
  if (manage_existing_tf_) {
    static_tf_pub_ = this->create_publisher<tf2_msgs::msg::TFMessage>(
      "/tf_static", rclcpp::QoS(100).transient_local());
  }
  tf_pub_ = this->create_publisher<tf2_msgs::msg::TFMessage>("/tf", rclcpp::QoS(100));
  if (manage_existing_tf_) {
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
      [this](const tf2_msgs::msg::TFMessage::SharedPtr msg) {receiveOriginalTF(msg, false);});
    original_static_tf_sub_ = this->create_subscription<tf2_msgs::msg::TFMessage>(
      "/tf_static_original", rclcpp::QoS(100).transient_local(),
      [this](const tf2_msgs::msg::TFMessage::SharedPtr msg) {receiveOriginalTF(msg, true);});
    RCLCPP_WARN(
      get_logger(),
      "TF calibration proxy active. Original topics: /tf_original and /tf_static_original");
    // The proxy cannot silence a publisher it did not start. If another node
    // also writes /tf or /tf_static, TF2 keeps whichever parent arrives first
    // and silently drops the other, so an override would look like a no-op.
    conflict_timer_ = this->create_wall_timer(
      std::chrono::seconds(3), std::bind(&RvizTFPublisher::checkCompetingPublishers, this));
    save_snapshot_service_ = this->create_service<tf_visual_tools::srv::Snapshot>(
      "/tf_visual_tools/save_snapshot",
      std::bind(
        &RvizTFPublisher::saveSnapshot, this, std::placeholders::_1,
        std::placeholders::_2));
    load_snapshot_service_ = this->create_service<tf_visual_tools::srv::Snapshot>(
      "/tf_visual_tools/load_snapshot",
      std::bind(
        &RvizTFPublisher::loadSnapshot, this, std::placeholders::_1,
        std::placeholders::_2));
  } else {
    create_tf_sub_ = this->create_subscription<geometry_msgs::msg::TransformStamped>(
      "/rviz_tf_create", 10, std::bind(&RvizTFPublisher::createTF, this, std::placeholders::_1));
    enable_tf_sub_ = this->create_subscription<geometry_msgs::msg::TransformStamped>(
      "/rviz_tf_enable", 10, std::bind(&RvizTFPublisher::enableTF, this, std::placeholders::_1));
    remove_tf_sub_ = this->create_subscription<geometry_msgs::msg::TransformStamped>(
      "/rviz_tf_remove", 10, std::bind(&RvizTFPublisher::removeTF, this, std::placeholders::_1));
    update_tf_sub_ = this->create_subscription<geometry_msgs::msg::TransformStamped>(
      "/rviz_tf_update", 10, std::bind(&RvizTFPublisher::updateTF, this, std::placeholders::_1));
  }
}

void RvizTFPublisher::publishStatic(const tf2_msgs::msg::TFMessage & message)
{
  // Only proxy mode owns a static publisher. Guarding here keeps every caller
  // safe even if one is reached with no /tf_static publisher configured.
  if (!static_tf_pub_ || message.transforms.empty()) {
    return;
  }
  static_tf_pub_->publish(message);
}

/// @brief 缓存收到的原始 TF，并在需要时转发给 /tf 或 /tf_static
/// @details dynamic TF 由 publishTFs() 定时转发，static TF 立即转发
/// @param msg
/// @param is_static
void RvizTFPublisher::receiveOriginalTF(
  const tf2_msgs::msg::TFMessage::SharedPtr msg,
  bool is_static)
{
  tf2_msgs::msg::TFMessage forwarded;
  {
    std::lock_guard<std::mutex> lock(tf_mutex_);
    auto & cache = is_static ? original_static_tfs_ : original_dynamic_tfs_;
    for (const auto & tf : msg->transforms) {
      const std::string key = tfKey(tf);
      const auto previous = cache.find(key);
      const bool changed = previous == cache.end() ||
        (is_static ? !transformEqual(previous->second.transform, tf.transform) :
        previous->second.header.stamp != tf.header.stamp);
      cache[key] = tf;
      if (forwarding_enabled_ && changed && !isOverridden(tf)) {
        // Dynamic transforms are republished by publishTFs() at a fixed rate,
        // so forwarding them here as well would double the output rate.
        if (is_static) {
          forwarded.transforms.push_back(tf);
        }
      }
    }
  }
  publishStatic(forwarded);
}

/// Add or update a TF in the active management list.
void RvizTFPublisher::createTF(const geometry_msgs::msg::TransformStamped::SharedPtr create_tf_msg)
{
  std::lock_guard<std::mutex> lock(tf_mutex_);
  const std::string key = tfKey(*create_tf_msg);
  if (manage_existing_tf_ &&
    (!validTransform(*create_tf_msg) ||
    original_dynamic_tfs_.count(key) == original_static_tfs_.count(key)))
  {
    RCLCPP_ERROR(
      get_logger(), "Proxy create requires one valid discovered original TF: %s", key.c_str());
    return;
  }
  for (auto & tf : active_tfs_) {
    if (create_tf_msg->child_frame_id == tf.child_frame_id &&
      create_tf_msg->header.frame_id == tf.header.frame_id)
    {
      tf.transform = create_tf_msg->transform;
      return;
    }
  }
  active_tfs_.push_back(*create_tf_msg);
}

/// Validate and enable a calibrated override for a TF.
void RvizTFPublisher::enableTF(const geometry_msgs::msg::TransformStamped::SharedPtr enable_tf_msg)
{
  std::lock_guard<std::mutex> lock(tf_mutex_);
  const std::string key = tfKey(*enable_tf_msg);
  if (!validTransform(*enable_tf_msg)) {
    RCLCPP_ERROR(get_logger(), "Rejecting non-finite or non-unit transform: %s", key.c_str());
    return;
  }
  if (manage_existing_tf_) {
    const bool dynamic = original_dynamic_tfs_.count(key);
    const bool is_static = original_static_tfs_.count(key);
    if (dynamic == is_static) {
      RCLCPP_ERROR(
        get_logger(), "TF must have exactly one discovered original source: %s", key.c_str());
      return;
    }
  }
  for (auto & tf : active_tfs_) {
    if (tf.child_frame_id == enable_tf_msg->child_frame_id &&
      tf.header.frame_id == enable_tf_msg->header.frame_id)
    {
      tf.transform = enable_tf_msg->transform;
      break;
    }
  }
  if (std::none_of(
      active_tfs_.begin(), active_tfs_.end(), [enable_tf_msg](const auto & tf) {
        return tf.child_frame_id == enable_tf_msg->child_frame_id &&
        tf.header.frame_id == enable_tf_msg->header.frame_id;
      }))
  {
    active_tfs_.push_back(*enable_tf_msg);
  }
  if (std::find(overridden_tfs_.begin(), overridden_tfs_.end(), key) == overridden_tfs_.end()) {
    overridden_tfs_.push_back(key);
  }
  if (manage_existing_tf_) {
    publishCalibratedTF(*enable_tf_msg);
  }
}

/// Remove a calibrated override and restore the original TF.
void RvizTFPublisher::removeTF(const geometry_msgs::msg::TransformStamped::SharedPtr remove_tf_msg)
{
  std::lock_guard<std::mutex> lock(tf_mutex_);
  const std::string key = remove_tf_msg->header.frame_id + "/" + remove_tf_msg->child_frame_id;
  overridden_tfs_.erase(
    std::remove(
      overridden_tfs_.begin(),
      overridden_tfs_.end(), key), overridden_tfs_.end());
  active_tfs_.erase(
    std::remove_if(
      active_tfs_.begin(), active_tfs_.end(),
      [remove_tf_msg](const auto & tf) {
        return tf.header.frame_id == remove_tf_msg->header.frame_id &&
        tf.child_frame_id == remove_tf_msg->child_frame_id;
      }), active_tfs_.end());
  if (manage_existing_tf_) {
    publishRestoredTF(*remove_tf_msg);
  }
}

/// Update the transform value for an existing managed TF.
void RvizTFPublisher::updateTF(const geometry_msgs::msg::TransformStamped::SharedPtr update_tf_msg)
{
  std::lock_guard<std::mutex> lock(tf_mutex_);
  if (!validTransform(*update_tf_msg)) {
    RCLCPP_ERROR(
      get_logger(), "Rejecting non-finite or non-unit transform update: %s",
      tfKey(*update_tf_msg).c_str());
    return;
  }
  for (std::size_t i = 0; i < active_tfs_.size(); i++) {
    if (update_tf_msg->child_frame_id.compare(active_tfs_[i].child_frame_id) == 0 &&
      update_tf_msg->header.frame_id.compare(active_tfs_[i].header.frame_id) == 0)
    {
      active_tfs_[i].transform = update_tf_msg->transform;
      if (manage_existing_tf_ && isOverridden(active_tfs_[i])) {
        publishCalibratedTF(active_tfs_[i]);
      }
    }
  }
}

/// Check whether a TF edge currently has a calibrated override.
bool RvizTFPublisher::isOverridden(const geometry_msgs::msg::TransformStamped & tf) const
{
  const std::string key = tf.header.frame_id + "/" + tf.child_frame_id;
  return std::find(overridden_tfs_.begin(), overridden_tfs_.end(), key) != overridden_tfs_.end();
}

/// Publish one newly calibrated TF to the appropriate dynamic or static topic.
void RvizTFPublisher::publishCalibratedTF(const geometry_msgs::msg::TransformStamped & tf)
{
  if (!forwarding_enabled_) {
    return;
  }
  geometry_msgs::msg::TransformStamped calibrated_tf = tf;
  tf2_msgs::msg::TFMessage msg;
  // Do not add a dynamic competitor to a transform sourced from /tf_static.
  const std::string key = tfKey(tf);
  if (original_static_tfs_.count(key)) {
    msg.transforms.push_back(tf);
    publishStatic(msg);
  } else {
    calibrated_tf.header.stamp = this->get_clock()->now();
    msg.transforms.push_back(calibrated_tf);
    tf_pub_->publish(msg);
  }
}

/// Publish the cached original value after removing a calibrated override.
void RvizTFPublisher::publishRestoredTF(const geometry_msgs::msg::TransformStamped & tf)
{
  if (!forwarding_enabled_) {
    return;
  }
  const std::string key = tf.header.frame_id + "/" + tf.child_frame_id;
  tf2_msgs::msg::TFMessage restored;
  if (original_static_tfs_.count(key)) {
    restored.transforms.push_back(original_static_tfs_.at(key));
    publishStatic(restored);
  }
  if (original_dynamic_tfs_.count(key)) {
    restored.transforms.clear();
    auto current = original_dynamic_tfs_.at(key);
    current.header.stamp = this->get_clock()->now();
    restored.transforms.push_back(current);
    tf_pub_->publish(restored);
  }
}

/// Periodically republish dynamic TF edges that currently have overrides.
void RvizTFPublisher::publishOverriddenTFs()
{
  const auto stamp = this->get_clock()->now();
  for (const auto & tf : active_tfs_) {
    if (isOverridden(tf)) {
      const std::string key = tfKey(tf);
      if (original_dynamic_tfs_.count(key)) {
        tf2_msgs::msg::TFMessage message;
        auto calibrated = tf;
        calibrated.header.stamp = stamp;
        message.transforms.push_back(calibrated);
        tf_pub_->publish(message);
      }
    }
  }
}

/// Republish cached static TFs and all active dynamic overrides.
void RvizTFPublisher::publishCachedTFs()
{
  tf2_msgs::msg::TFMessage static_message;
  for (const auto &[key, original] : original_static_tfs_) {
    const auto override = std::find_if(
      active_tfs_.begin(), active_tfs_.end(),
      [&key](const auto & tf) {return tfKey(tf) == key;});
    static_message.transforms.push_back(
      override == active_tfs_.end() || !isOverridden(*override) ?
      original : *override);
  }
  publishStatic(static_message);
  publishOverriddenTFs();
}

/// Publish the active TF state periodically or forward cached originals in proxy mode.
void RvizTFPublisher::publishTFs()
{
  std::lock_guard<std::mutex> lock(tf_mutex_);
  // The set-parameters callback only validates, so the cached member has to be
  // refreshed from the committed parameter here. Reading it in the callback
  // would be wrong too: that callback runs before the value is committed.
  forwarding_enabled_ = this->get_parameter("forwarding_enabled").as_bool();
  // Enabling forwarding has to flush the cached tree once. Doing it here rather
  // than in the parameter callback keeps the DDS publish out of that callback.
  const bool just_enabled = forwarding_enabled_ && !forwarding_was_enabled_;
  forwarding_was_enabled_ = forwarding_enabled_;
  if (manage_existing_tf_ && just_enabled) {
    publishCachedTFs();
  }
  if (manage_existing_tf_) {
    if (forwarding_enabled_) {
      tf2_msgs::msg::TFMessage message;
      const auto stamp = this->get_clock()->now();
      for (const auto &[key, tf] : original_dynamic_tfs_) {
        if (isOverridden(tf)) {
          continue;
        }
        auto current = tf;
        current.header.stamp = stamp;
        message.transforms.push_back(current);
      }
      if (!message.transforms.empty()) {
        tf_pub_->publish(message);
      }
    }
    publishOverriddenTFs();
    return;
  }
  tf2_msgs::msg::TFMessage msg;
  for (auto tf : active_tfs_) {
    tf.header.stamp = this->get_clock()->now();
    msg.transforms.push_back(tf);
  }
  if (!msg.transforms.empty()) {
    tf_pub_->publish(msg);
  }
}

/// Warn once if another node also publishes to /tf or /tf_static.
void RvizTFPublisher::checkCompetingPublishers()
{
  if (conflict_reported_ || !manage_existing_tf_) {
    conflict_timer_->cancel();
    return;
  }
  const std::string self = this->get_name();
  std::string message;
  for (const std::string & topic : {std::string("/tf_static"), std::string("/tf")}) {
    std::vector<std::string> foreign;
    for (const auto & endpoint : this->get_publishers_info_by_topic(topic)) {
      if (endpoint.node_name() != self) {
        foreign.push_back(endpoint.node_name());
      }
    }
    if (!foreign.empty()) {
      if (!message.empty()) {
        message += "; ";
      }
      message += topic + " <- ";
      for (std::size_t i = 0; i < foreign.size(); ++i) {
        message += (i == 0 ? "" : ", ") + foreign[i];
      }
    }
  }
  if (message.empty()) {
    return;
  }
  conflict_reported_ = true;
  conflict_timer_->cancel();
  RCLCPP_WARN(
    get_logger(),
    "Other nodes also advertise %s. This is harmless if they publish nothing, but if one of "
    "them writes the same parent/child edge TF2 keeps whichever arrives first and the override "
    "is dropped. Verify with 'ros2 topic echo' before calibrating, or give this stack a private "
    "ROS_DOMAIN_ID.", message.c_str());
}

/// Save the complete discovered TF tree and every active override to a snapshot file.
void RvizTFPublisher::saveSnapshot(
  const tf_visual_tools::srv::Snapshot::Request::SharedPtr request,
  tf_visual_tools::srv::Snapshot::Response::SharedPtr response)
{
  std::lock_guard<std::mutex> lock(tf_mutex_);
  try {
    std::map<std::string, SnapshotEntry> entries;
    for (const auto &[key, tf] : original_dynamic_tfs_) {
      entries[key] = SnapshotEntry{tf, tf, false, false};
    }
    for (const auto &[key, tf] : original_static_tfs_) {
      if (entries.count(key)) {
        throw std::runtime_error("TF is both static and dynamic: " + key);
      }
      entries[key] = {tf, tf, true, false};
    }
    for (const auto & tf : active_tfs_) {
      if (!isOverridden(tf)) {
        continue;
      }
      auto entry = entries.find(tfKey(tf));
      if (entry == entries.end()) {
        throw std::runtime_error("Override has no original TF: " + tfKey(tf));
      }
      entry->second.effective = tf;
      entry->second.modified = true;
    }
    response->message = writeSnapshot(request->path, entries);
    fillSnapshotResponse(entries, response);
    response->success = true;
  } catch (const std::exception & error) {
    response->success = false;
    response->message = error.what();
  }
}

/// Fill a snapshot service response with original and effective TF states.
void RvizTFPublisher::fillSnapshotResponse(
  const std::map<std::string, SnapshotEntry> & entries,
  tf_visual_tools::srv::Snapshot::Response::SharedPtr response)
{
  response->original.clear();
  response->effective.clear();
  response->is_static.clear();
  response->modified.clear();
  for (const auto &[key, entry] : entries) {
    response->original.push_back(entry.original);
    if (!entry.modified) {
      const auto dynamic = original_dynamic_tfs_.find(key);
      const auto is_static = original_static_tfs_.find(key);
      response->effective.push_back(
        dynamic != original_dynamic_tfs_.end() ? dynamic->second : is_static->second);
    } else {
      response->effective.push_back(entry.effective);
    }
    response->is_static.push_back(entry.is_static);
    response->modified.push_back(entry.modified);
  }
}

/// Compare transforms, accounting for the two equivalent signs of a unit quaternion.
bool RvizTFPublisher::transformEqual(
  const geometry_msgs::msg::Transform & left,
  const geometry_msgs::msg::Transform & right) const
{
  const auto & a = left.rotation;
  const auto & b = right.rotation;
  const double dot = std::abs(a.x * b.x + a.y * b.y + a.z * b.z + a.w * b.w);
  return left.translation == right.translation && std::abs(dot - 1.0) <= 1e-6;
}

/// Load and validate a snapshot before replacing the active override state.
void RvizTFPublisher::loadSnapshot(
  const tf_visual_tools::srv::Snapshot::Request::SharedPtr request,
  tf_visual_tools::srv::Snapshot::Response::SharedPtr response)
{
  std::lock_guard<std::mutex> lock(tf_mutex_);
  try {
    const auto snapshot = readSnapshot(request->path);
    std::map<std::string, SnapshotEntry> current;
    for (const auto &[key, tf] : original_dynamic_tfs_) {
      current[key] = SnapshotEntry{tf, tf, false, false};
    }
    for (const auto &[key, tf] : original_static_tfs_) {
      if (!current.emplace(key, SnapshotEntry{tf, tf, true, false}).second) {
        throw std::runtime_error("TF is both static and dynamic: " + key);
      }
    }
    if (snapshot.size() != current.size()) {
      throw std::runtime_error("Snapshot does not contain exactly the current TF tree");
    }
    for (const auto &[key, saved] : snapshot) {
      const auto found = current.find(key);
      if (found == current.end()) {
        throw std::runtime_error("Snapshot TF is missing from the current tree: " + key);
      }
      if (saved.is_static != found->second.is_static) {
        throw std::runtime_error("Snapshot changes static/dynamic type: " + key);
      }
      if (saved.is_static &&
        !transformEqual(saved.original.transform, found->second.original.transform))
      {
        throw std::runtime_error("Static original TF differs from snapshot: " + key);
      }
    }
    // Validate everything before changing active state.
    active_tfs_.clear();
    overridden_tfs_.clear();
    for (const auto &[key, saved] : snapshot) {
      if (!saved.modified) {
        continue;
      }
      active_tfs_.push_back(saved.effective);
      overridden_tfs_.push_back(key);
    }
    publishCachedTFs();
    response->success = true;
    response->message = "Complete TF tree loaded; saved overrides are now enabled.";
    fillSnapshotResponse(snapshot, response);
  } catch (const std::exception & error) {
    response->success = false;
    response->message = error.what();
  }
}

} // namespace tf_visual_tools
