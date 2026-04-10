#ifndef DOORLOCK_SNIPER__VIDEO_SERIAL_BRIDGE_NODE_HPP_
#define DOORLOCK_SNIPER__VIDEO_SERIAL_BRIDGE_NODE_HPP_

#include <rclcpp/rclcpp.hpp>
#include <termios.h>

#include <deque>
#include <string>
#include <vector>

#include "doorlock_sniper/msg/video_packet.hpp"

namespace doorlock_sniper
{

class VideoSerialBridgeNode : public rclcpp::Node
{
public:
  VideoSerialBridgeNode();
  ~VideoSerialBridgeNode() override;

private:
  static constexpr uint8_t kMagic0 = 0x44u;
  static constexpr uint8_t kMagic1 = 0x4Cu;
  static constexpr uint8_t kVersion = 0x01u;
  static constexpr size_t kChunkBytes = 300u;
  static constexpr size_t kChunkPayloadBytes = 288u;
  static constexpr uint8_t kFlagStreamReset = 0x01u;

  void packet_callback(const doorlock_sniper::msg::VideoPacket::SharedPtr msg);
  void flush_timer_callback();
  bool open_serial_port();
  void close_serial_port();
  void append_packet_bytes(const doorlock_sniper::msg::VideoPacket & msg);
  void clip_backlog_if_needed();
  bool flush_one_chunk();
  bool write_all(const uint8_t * data, size_t size);
  static uint16_t crc16_ccitt(const uint8_t * data, size_t size);
  std::vector<uint8_t> build_chunk(uint8_t flags, uint16_t payload_len);
  speed_t map_baud_rate(int baud_rate) const;

  rclcpp::Subscription<doorlock_sniper::msg::VideoPacket>::SharedPtr packet_sub_;
  rclcpp::TimerBase::SharedPtr flush_timer_;

  std::deque<uint8_t> stream_buffer_;
  int serial_fd_ = -1;
  std::string serial_port_;
  std::string topic_;
  int baud_rate_ = 921600;
  int flush_interval_ms_ = 20;
  int reconnect_interval_ms_ = 1000;
  size_t max_backlog_bytes_ = 9216u;
  bool pending_stream_reset_ = true;
  bool have_last_packet_seq_ = false;
  uint64_t last_packet_seq_ = 0u;
  uint32_t chunk_seq_ = 0u;
  uint64_t rx_packet_count_ = 0u;
  uint64_t gap_count_ = 0u;
  uint64_t backlog_drop_events_ = 0u;
  uint64_t backlog_drop_bytes_ = 0u;
  uint64_t tx_chunk_count_ = 0u;
  rclcpp::Time last_reconnect_attempt_;
};

}  // namespace doorlock_sniper

#endif  // DOORLOCK_SNIPER__VIDEO_SERIAL_BRIDGE_NODE_HPP_
