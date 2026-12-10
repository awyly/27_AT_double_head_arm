#include "move_control/move_control.hpp"

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<move_control::MoveControl>());
  rclcpp::shutdown();
  return 0;
}
  