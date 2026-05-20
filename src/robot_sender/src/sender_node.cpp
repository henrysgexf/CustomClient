#include "robot_sender/sender_node.hpp"
#include "robot_sender/crc_tables.hpp"
#include "custom_byte_block.pb.h"
#include "doorlock_sniper/msg/video_packet.hpp" 
#include <fstream>
#include <memory>
#include <fcntl.h>
#include <termios.h>
#include <unistd.h>
#include <cstring>
#include <errno.h>

namespace robot_sender
{

SenderNode::SenderNode(const rclcpp::NodeOptions & options)
: Node("sender_node", options)
{
  this->declare_parameter("serial_port", "/dev/ttyUSB0");
  this->declare_parameter("serial_baudrate", 921600);
  this->declare_parameter("verbose", false);
  serial_port_ = this->get_parameter("serial_port").as_string();
  serial_baudrate_ = this->get_parameter("serial_baudrate").as_int();
  verbose_ = this->get_parameter("verbose").as_bool();

  openSerial();

sub_ = this->create_subscription<doorlock_sniper::msg::VideoPacket>(
    "/video_stream", 10,
    std::bind(&SenderNode::packetCallback, this, std::placeholders::_1));

  RCLCPP_INFO(this->get_logger(), "Sender started, sending to serial %s", serial_port_.c_str());
}

SenderNode::~SenderNode()
{
  if (serial_fd_ >= 0) close(serial_fd_);
}

void SenderNode::packetCallback(const doorlock_sniper::msg::VideoPacket::SharedPtr msg)
{
  CustomByteBlock block;
  block.set_data(msg->data.data(), msg->data.size());
  std::string serialized;
  if (!block.SerializeToString(&serialized)) {
    RCLCPP_WARN(this->get_logger(), "Serialize failed for seq=%u", msg->sequence_id);
    return;
  }

  std::vector<uint8_t> frame = buildFrame(
      std::vector<uint8_t>(serialized.begin(), serialized.end()));
  sendFrame(frame);   // 改为串口发送

  if (verbose_) {
    RCLCPP_INFO(this->get_logger(),
                "Seq=%u, frame_size=%zu", msg->sequence_id, frame.size());
  }
}

std::vector<uint8_t> SenderNode::buildFrame(const std::vector<uint8_t>& protobuf_data)
{
  std::vector<uint8_t> frame;
  frame.push_back(0xA5);  // SOF
  uint16_t data_len = protobuf_data.size();
  frame.push_back(data_len & 0xFF);
  frame.push_back((data_len >> 8) & 0xFF);
  frame.push_back(frame_seq_++);
  uint8_t hdr_crc = crc8(frame.data(), 4);
  frame.push_back(hdr_crc);
  // cmd_id = 0x0310 (小端)
  frame.push_back(0x10);
  frame.push_back(0x03);
  frame.insert(frame.end(), protobuf_data.begin(), protobuf_data.end());
  uint16_t frame_crc = crc16(frame.data(), frame.size());
  frame.push_back(frame_crc & 0xFF);
  frame.push_back((frame_crc >> 8) & 0xFF);
  return frame;
}

void SenderNode::openSerial()
{
  serial_fd_ = open(serial_port_.c_str(), O_RDWR | O_NOCTTY);;
  if (serial_fd_ < 0) {
    RCLCPP_ERROR(this->get_logger(), "Cannot open serial port %s", serial_port_.c_str());
    throw std::runtime_error("Serial open failed");
  }

  struct termios tty;
  memset(&tty, 0, sizeof tty);
  if (tcgetattr(serial_fd_, &tty) != 0) {
    RCLCPP_ERROR(this->get_logger(), "tcgetattr failed");
    close(serial_fd_);
    throw std::runtime_error("tcgetattr failed");
  }

  cfsetospeed(&tty, 921600);
  cfsetispeed(&tty, 921600);
  tty.c_cflag = (tty.c_cflag & ~CSIZE) | CS8;
  tty.c_iflag &= ~IGNBRK;
  tty.c_lflag = 0;
  tty.c_oflag = 0;
  tty.c_cc[VMIN] = 0;
  tty.c_cc[VTIME] = 5;
  tty.c_iflag &= ~(IXON | IXOFF | IXANY);
  tty.c_cflag |= (CLOCAL | CREAD);
  tty.c_cflag &= ~(PARENB | PARODD);
  tty.c_cflag &= ~CSTOPB;
  tty.c_cflag &= ~CRTSCTS;

  if (tcsetattr(serial_fd_, TCSANOW, &tty) != 0) {
    RCLCPP_ERROR(this->get_logger(), "tcsetattr failed");
    close(serial_fd_);
    throw std::runtime_error("tcsetattr failed");
  }
}

void SenderNode::sendFrame(const std::vector<uint8_t>& frame)
{
  ssize_t written = write(serial_fd_, frame.data(), frame.size());
  if (written != static_cast<ssize_t>(frame.size())) {
    RCLCPP_WARN(this->get_logger(), "Serial write incomplete: %zd/%zu", written, frame.size());
  }
}

}  // namespace robot_sender

// 普通节点的 main 函数
int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<robot_sender::SenderNode>(rclcpp::NodeOptions());
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}