#include <iomanip>
#include <iostream>
#include <string>
#include <tf2/utils.h>
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf_visual_tools/gui_remote_receiver.hpp>

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  auto &receiver = tf_visual_tools::TFRemoteReceiver::getInstance();
  bool ok = true;
  for (const std::string &child : {"top_lidar_frame", "left_lidar_frame", "right_lidar_frame"})
  {
    geometry_msgs::msg::TransformStamped tf;
    std::string error;
    if (!receiver.lookupTransform("base_link", child, tf, error))
    {
      std::cerr << child << ": " << error << std::endl;
      ok = false;
      continue;
    }
    tf2::Quaternion q;
    tf2::fromMsg(tf.transform.rotation, q);
    double roll, pitch, yaw;
    tf2::Matrix3x3(q).getRPY(roll, pitch, yaw);
    constexpr double degrees = 180.0 / 3.14159265358979323846;
    std::cout << child << " roll pitch yaw x y z = " << std::setprecision(12)
              << roll * degrees << " " << pitch * degrees << " " << yaw * degrees << " "
              << tf.transform.translation.x << " " << tf.transform.translation.y << " "
              << tf.transform.translation.z << std::endl;
  }
  receiver.shutdown();
  rclcpp::shutdown();
  return ok ? 0 : 1;
}
