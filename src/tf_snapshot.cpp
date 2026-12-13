// Copyright (c) 2026
// SPDX-License-Identifier: BSD-3-Clause
#include <tf_visual_tools/tf_snapshot.hpp>

#include <algorithm>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <set>
#include <sstream>
#include <stdexcept>

namespace tf_visual_tools
{
namespace
{
using geometry_msgs::msg::TransformStamped;

void validate(const TransformStamped & tf)
{
  if (!validTransform(tf)) {
    throw std::runtime_error("Invalid transform or non-unit quaternion");
  }
}

void writeTransform(std::ostream & out, const TransformStamped & tf)
{
  const auto & t = tf.transform.translation;
  const auto & q = tf.transform.rotation;
  out << tf.header.frame_id << ' ' << tf.child_frame_id << ' '
      << t.x << ' ' << t.y << ' ' << t.z << ' '
      << q.x << ' ' << q.y << ' ' << q.z << ' ' << q.w;
}

TransformStamped readTransform(std::istream & input)
{
  TransformStamped tf;
  auto & t = tf.transform.translation;
  auto & q = tf.transform.rotation;
  if (!(input >> tf.header.frame_id >> tf.child_frame_id >> t.x >> t.y >> t.z >> q.x >> q.y >>
    q.z >> q.w))
  {
    throw std::runtime_error("Invalid snapshot transform; expected frame child xyz qx qy qz qw");
  }
  validate(tf);
  return tf;
}
}  // namespace

bool validTransform(const TransformStamped & tf)
{
  const auto & t = tf.transform.translation;
  const auto & q = tf.transform.rotation;
  return !tf.header.frame_id.empty() && !tf.child_frame_id.empty() &&
         tf.header.frame_id != tf.child_frame_id &&
         std::isfinite(t.x) && std::isfinite(t.y) && std::isfinite(t.z) &&
         std::isfinite(q.x) && std::isfinite(q.y) && std::isfinite(q.z) &&
         std::isfinite(q.w) &&
         std::abs(q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w - 1.0) <= 1e-3;
}

std::string tfKey(const TransformStamped & tf)
{
  return tf.header.frame_id + "/" + tf.child_frame_id;
}

std::string writeSnapshot(
  const std::string & path,
  const std::map<std::string, SnapshotEntry> & entries)
{
  if (entries.empty()) {
    throw std::runtime_error("No original TF has been discovered");
  }
  std::ostringstream output;
  output << std::setprecision(17)
         << "# tf_visual_tools snapshot v1; xyz metres; xyzw quaternion; no automatic publishing\n"
         <<
    "# STATIC MODIFIED ORIGINAL(parent child xyz qx qy qz qw) EFFECTIVE(parent child xyz qx qy qz qw)\n";
  for (const auto &[key, entry] : entries) {
    if (key != tfKey(entry.original) || key != tfKey(entry.effective)) {
      throw std::runtime_error("Snapshot parent/child mismatch");
    }
    validate(entry.original);
    validate(entry.effective);
    output << (entry.is_static ? 1 : 0) << ' ' << (entry.modified ? 1 : 0) << ' ';
    writeTransform(output, entry.original);
    output << ' ';
    writeTransform(output, entry.effective);
    output << '\n';
  }
  const std::string temp_path = path + ".tmp";
  {
    std::ofstream file(temp_path, std::ios::trunc);
    if (!file || !(file << output.str()) || !file.flush()) {
      throw std::runtime_error("Cannot write snapshot: " + temp_path);
    }
  }
  if (std::rename(temp_path.c_str(), path.c_str()) != 0) {
    std::remove(temp_path.c_str());
    throw std::runtime_error("Cannot replace snapshot: " + path);
  }
  return std::to_string(entries.size()) +
         " TF edges saved. Loading after confirmation enables entries marked modified.";
}

std::map<std::string, SnapshotEntry> readSnapshot(const std::string & path)
{
  std::ifstream file(path);
  if (!file) {
    throw std::runtime_error("Cannot open snapshot: " + path);
  }
  std::map<std::string, SnapshotEntry> entries;
  std::string line;
  std::size_t line_number = 0;
  try {
    while (std::getline(file, line)) {
      ++line_number;
      if (line.empty() || line[0] == '#') {
        continue;
      }
      std::istringstream input(line);
      int is_static, modified;
      if (!(input >> is_static >> modified) || (is_static != 0 && is_static != 1) ||
        (modified != 0 && modified != 1))
      {
        throw std::runtime_error("Invalid static/modified flags");
      }
      SnapshotEntry entry;
      entry.is_static = is_static == 1;
      entry.modified = modified == 1;
      entry.original = readTransform(input);
      entry.effective = readTransform(input);
      std::string extra;
      if (input >> extra || tfKey(entry.original) != tfKey(entry.effective)) {
        throw std::runtime_error("Mismatched original/effective frames or extra fields");
      }
      if (!entries.emplace(tfKey(entry.original), entry).second) {
        throw std::runtime_error("Duplicate TF edge: " + tfKey(entry.original));
      }
    }
  } catch (const std::exception & error) {
    throw std::runtime_error(path + ":" + std::to_string(line_number) + ": " + error.what());
  }
  if (entries.empty()) {
    throw std::runtime_error("Snapshot contains no TF edges");
  }
  return entries;
}
}  // namespace tf_visual_tools
