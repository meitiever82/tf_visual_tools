// Copyright (c) 2026
// SPDX-License-Identifier: BSD-3-Clause
#ifndef TF_VISUAL_TOOLS_TF_SNAPSHOT_HPP_
#define TF_VISUAL_TOOLS_TF_SNAPSHOT_HPP_

#include <geometry_msgs/msg/transform_stamped.hpp>
#include <map>
#include <string>
#include <vector>

namespace tf_visual_tools
{
struct SnapshotEntry
{
  geometry_msgs::msg::TransformStamped original;
  geometry_msgs::msg::TransformStamped effective;
  bool is_static = false;
  bool modified = false;
};

std::string tfKey(const geometry_msgs::msg::TransformStamped &tf);
bool validTransform(const geometry_msgs::msg::TransformStamped &tf);
std::string writeSnapshot(const std::string &path,
                          const std::map<std::string, SnapshotEntry> &entries);
std::map<std::string, SnapshotEntry> readSnapshot(const std::string &path);
}  // namespace tf_visual_tools

#endif  // TF_VISUAL_TOOLS_TF_SNAPSHOT_HPP_
