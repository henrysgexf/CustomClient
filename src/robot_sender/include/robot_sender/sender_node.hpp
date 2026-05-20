#ifndef ROBOT_SENDER__SENDER_NODE_HPP_
#define ROBOT_SENDER__SENDER_NODE_HPP_

#include <rclcpp/rclcpp.hpp>
#include <doorlock_sniper/msg/video_packet.hpp>
#include <fstream>
#include <vector>
#include <string>

namespace robot_sender {

class SenderNode : public rclcpp::Node {
public:
  explicit SenderNode(const rclcpp::NodeOptions & options);
  ~SenderNode();

private:
  void packetCallback(const doorlock_sniper::msg::VideoPacket::SharedPtr msg);
  std::vector<uint8_t> buildFrame(const std::vector<uint8_t>& protobuf_data);
  
  int serial_fd_;
  std::string serial_port_;
  int serial_baudrate_;
  void openSerial();
  void sendFrame(const std::vector<uint8_t>& frame); 

  rclcpp::Subscription<doorlock_sniper::msg::VideoPacket>::SharedPtr sub_;
  std::string output_file_;
  bool verbose_;
  std::ofstream file_;
  uint8_t frame_seq_ = 0;
};

}  // namespace robot_sender

#endif