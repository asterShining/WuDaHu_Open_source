#include "doorlock_sniper/video_serial_bridge_node.hpp"

#include <fcntl.h>
#include <termios.h>
#include <unistd.h>

#include <algorithm>
#include <array>
#include <cerrno>
#include <chrono>
#include <cstring>
#include <stdexcept>

namespace doorlock_sniper
{

namespace
{

constexpr tcflag_t kRawModeMask =
  static_cast<tcflag_t>(IGNBRK | BRKINT | PARMRK | ISTRIP | INLCR | IGNCR | ICRNL | IXON);

}  // namespace

VideoSerialBridgeNode::VideoSerialBridgeNode()
: Node("video_serial_bridge_node")
{
  topic_ = this->declare_parameter("topic", std::string("/video_stream"));
  serial_port_ = this->declare_parameter("serial_port", std::string("/dev/ttyACM0"));
  baud_rate_ = this->declare_parameter("baud_rate", 921600);
  flush_interval_ms_ = this->declare_parameter("flush_interval_ms", 20);
  reconnect_interval_ms_ = this->declare_parameter("reconnect_interval_ms", 1000);
  max_backlog_bytes_ = static_cast<size_t>(this->declare_parameter("max_backlog_bytes", 9216));

  if (flush_interval_ms_ < 20) {
    RCLCPP_WARN(
      this->get_logger(),
      "flush_interval_ms=%d too low, clamp to 20 to respect 50Hz uplink budget",
      flush_interval_ms_);
    flush_interval_ms_ = 20;
  }
  if (reconnect_interval_ms_ < 100) {
    RCLCPP_WARN(
      this->get_logger(),
      "reconnect_interval_ms=%d too low, clamp to 100",
      reconnect_interval_ms_);
    reconnect_interval_ms_ = 100;
  }
  if (max_backlog_bytes_ < kChunkPayloadBytes) {
    RCLCPP_WARN(
      this->get_logger(),
      "max_backlog_bytes=%zu too low, clamp to %zu",
      max_backlog_bytes_, kChunkPayloadBytes);
    max_backlog_bytes_ = kChunkPayloadBytes;
  }

  packet_sub_ = this->create_subscription<doorlock_sniper::msg::VideoPacket>(
    topic_,
    rclcpp::QoS(rclcpp::KeepLast(3000)).reliable(),
    std::bind(&VideoSerialBridgeNode::packet_callback, this, std::placeholders::_1));

  flush_timer_ = this->create_wall_timer(
    std::chrono::milliseconds(flush_interval_ms_),
    std::bind(&VideoSerialBridgeNode::flush_timer_callback, this));

  last_reconnect_attempt_ = this->now() - rclcpp::Duration::from_seconds(10.0);
  open_serial_port();

  RCLCPP_INFO(
    this->get_logger(),
    "VideoSerialBridgeNode: topic=%s port=%s baud=%d flush=%dms backlog=%zuB payload=%zuB",
    topic_.c_str(),
    serial_port_.c_str(),
    baud_rate_,
    flush_interval_ms_,
    max_backlog_bytes_,
    kChunkPayloadBytes);
}

VideoSerialBridgeNode::~VideoSerialBridgeNode()
{
  close_serial_port();
}

void VideoSerialBridgeNode::packet_callback(
  const doorlock_sniper::msg::VideoPacket::SharedPtr msg)
{
  if (!msg) {
    return;
  }

  rx_packet_count_++;
  if (have_last_packet_seq_ && msg->sequence_id != (last_packet_seq_ + 1u)) {
    gap_count_++;
    pending_stream_reset_ = true;
    stream_buffer_.clear();
    RCLCPP_WARN(
      this->get_logger(),
      "VideoPacket gap detected: last=%lu current=%lu gap_count=%lu, clear backlog",
      static_cast<unsigned long>(last_packet_seq_),
      static_cast<unsigned long>(msg->sequence_id),
      static_cast<unsigned long>(gap_count_));
  }

  last_packet_seq_ = msg->sequence_id;
  have_last_packet_seq_ = true;
  append_packet_bytes(*msg);
  clip_backlog_if_needed();
}

void VideoSerialBridgeNode::flush_timer_callback()
{
  if (serial_fd_ < 0) {
    const rclcpp::Time now = this->now();
    if ((now - last_reconnect_attempt_).nanoseconds() >=
      static_cast<int64_t>(reconnect_interval_ms_) * 1000000LL)
    {
      open_serial_port();
    }
    return;
  }

  if (!flush_one_chunk() && serial_fd_ >= 0 && (tx_chunk_count_ % 100u) == 0u &&
    tx_chunk_count_ != 0u)
  {
    RCLCPP_INFO(
      this->get_logger(),
      "bridge stats: rx=%lu gaps=%lu tx=%lu backlog=%zuB dropped=%luB events=%lu",
      static_cast<unsigned long>(rx_packet_count_),
      static_cast<unsigned long>(gap_count_),
      static_cast<unsigned long>(tx_chunk_count_),
      stream_buffer_.size(),
      static_cast<unsigned long>(backlog_drop_bytes_),
      static_cast<unsigned long>(backlog_drop_events_));
  }
}

bool VideoSerialBridgeNode::open_serial_port()
{
  last_reconnect_attempt_ = this->now();

  if (serial_fd_ >= 0) {
    return true;
  }

  const int fd = ::open(serial_port_.c_str(), O_RDWR | O_NOCTTY | O_SYNC);
  if (fd < 0) {
    RCLCPP_WARN(
      this->get_logger(),
      "open(%s) failed: %s",
      serial_port_.c_str(),
      std::strerror(errno));
    return false;
  }

  termios tty {};
  if (tcgetattr(fd, &tty) != 0) {
    RCLCPP_ERROR(
      this->get_logger(),
      "tcgetattr(%s) failed: %s",
      serial_port_.c_str(),
      std::strerror(errno));
    ::close(fd);
    return false;
  }

  cfmakeraw(&tty);
  tty.c_iflag &= ~kRawModeMask;
  tty.c_oflag = 0;
  tty.c_lflag = 0;
  tty.c_cflag |= static_cast<tcflag_t>(CLOCAL | CREAD);
  tty.c_cflag &= ~static_cast<tcflag_t>(PARENB | PARODD | CSTOPB | CRTSCTS);
  tty.c_cflag &= ~static_cast<tcflag_t>(CSIZE);
  tty.c_cflag |= CS8;
  tty.c_cc[VMIN] = 0;
  tty.c_cc[VTIME] = 1;

  speed_t speed = B921600;
  try {
    speed = map_baud_rate(baud_rate_);
  } catch (const std::runtime_error & ex) {
    RCLCPP_ERROR(this->get_logger(), "%s", ex.what());
    ::close(fd);
    return false;
  }
  if (cfsetispeed(&tty, speed) != 0 || cfsetospeed(&tty, speed) != 0) {
    RCLCPP_ERROR(
      this->get_logger(),
      "cfsetispeed/cfsetospeed failed for baud=%d: %s",
      baud_rate_,
      std::strerror(errno));
    ::close(fd);
    return false;
  }

  if (tcsetattr(fd, TCSANOW, &tty) != 0) {
    RCLCPP_ERROR(
      this->get_logger(),
      "tcsetattr(%s) failed: %s",
      serial_port_.c_str(),
      std::strerror(errno));
    ::close(fd);
    return false;
  }

  tcflush(fd, TCIOFLUSH);
  serial_fd_ = fd;
  pending_stream_reset_ = true;
  RCLCPP_INFO(
    this->get_logger(),
    "serial port ready: %s @ %d",
    serial_port_.c_str(),
    baud_rate_);
  return true;
}

void VideoSerialBridgeNode::close_serial_port()
{
  if (serial_fd_ >= 0) {
    ::close(serial_fd_);
    serial_fd_ = -1;
  }
}

void VideoSerialBridgeNode::append_packet_bytes(const doorlock_sniper::msg::VideoPacket & msg)
{
  stream_buffer_.insert(stream_buffer_.end(), msg.data.begin(), msg.data.end());
}

void VideoSerialBridgeNode::clip_backlog_if_needed()
{
  if (stream_buffer_.size() <= max_backlog_bytes_) {
    return;
  }

  const size_t drop_bytes = stream_buffer_.size() - max_backlog_bytes_;
  stream_buffer_.erase(stream_buffer_.begin(), stream_buffer_.begin() + static_cast<long>(drop_bytes));
  backlog_drop_events_++;
  backlog_drop_bytes_ += drop_bytes;
  pending_stream_reset_ = true;

  RCLCPP_WARN(
    this->get_logger(),
    "bridge backlog clipped: dropped=%zuB backlog=%zuB total_dropped=%luB events=%lu",
    drop_bytes,
    stream_buffer_.size(),
    static_cast<unsigned long>(backlog_drop_bytes_),
    static_cast<unsigned long>(backlog_drop_events_));
}

bool VideoSerialBridgeNode::flush_one_chunk()
{
  if (serial_fd_ < 0 || stream_buffer_.empty()) {
    return false;
  }

  const uint16_t payload_len = static_cast<uint16_t>(
    std::min(stream_buffer_.size(), kChunkPayloadBytes));
  const uint8_t flags = pending_stream_reset_ ? kFlagStreamReset : 0u;
  std::vector<uint8_t> chunk = build_chunk(flags, payload_len);

  if (!write_all(chunk.data(), chunk.size())) {
    close_serial_port();
    pending_stream_reset_ = true;
    return false;
  }

  stream_buffer_.erase(stream_buffer_.begin(), stream_buffer_.begin() + payload_len);
  pending_stream_reset_ = false;
  tx_chunk_count_++;
  return true;
}

bool VideoSerialBridgeNode::write_all(const uint8_t * data, size_t size)
{
  if (serial_fd_ < 0 || data == nullptr || size == 0u) {
    return false;
  }

  size_t written_total = 0u;
  while (written_total < size) {
    const ssize_t written = ::write(
      serial_fd_,
      data + written_total,
      size - written_total);
    if (written < 0) {
      if (errno == EINTR) {
        continue;
      }
      RCLCPP_ERROR(
        this->get_logger(),
        "serial write failed on %s: %s",
        serial_port_.c_str(),
        std::strerror(errno));
      return false;
    }
    if (written == 0) {
      RCLCPP_ERROR(this->get_logger(), "serial write returned 0 unexpectedly");
      return false;
    }
    written_total += static_cast<size_t>(written);
  }

  return true;
}

uint16_t VideoSerialBridgeNode::crc16_ccitt(const uint8_t * data, size_t size)
{
  uint16_t crc = 0xFFFFu;
  if (data == nullptr) {
    return crc;
  }

  for (size_t idx = 0u; idx < size; ++idx) {
    crc ^= data[idx];
    for (int bit = 0; bit < 8; ++bit) {
      if ((crc & 0x0001u) != 0u) {
        crc = static_cast<uint16_t>((crc >> 1) ^ 0x8408u);
      } else {
        crc = static_cast<uint16_t>(crc >> 1);
      }
    }
  }

  return crc;
}

std::vector<uint8_t> VideoSerialBridgeNode::build_chunk(uint8_t flags, uint16_t payload_len)
{
  std::vector<uint8_t> chunk(kChunkBytes, 0u);

  chunk[0] = kMagic0;
  chunk[1] = kMagic1;
  chunk[2] = kVersion;
  chunk[3] = flags;
  chunk[4] = static_cast<uint8_t>(chunk_seq_ & 0xFFu);
  chunk[5] = static_cast<uint8_t>((chunk_seq_ >> 8) & 0xFFu);
  chunk[6] = static_cast<uint8_t>((chunk_seq_ >> 16) & 0xFFu);
  chunk[7] = static_cast<uint8_t>((chunk_seq_ >> 24) & 0xFFu);
  chunk[8] = static_cast<uint8_t>(payload_len & 0xFFu);
  chunk[9] = static_cast<uint8_t>((payload_len >> 8) & 0xFFu);

  for (uint16_t idx = 0u; idx < payload_len; ++idx) {
    chunk[10u + idx] = stream_buffer_[idx];
  }

  const uint16_t crc = crc16_ccitt(chunk.data(), 298u);
  chunk[298] = static_cast<uint8_t>(crc & 0xFFu);
  chunk[299] = static_cast<uint8_t>((crc >> 8) & 0xFFu);

  chunk_seq_++;
  return chunk;
}

speed_t VideoSerialBridgeNode::map_baud_rate(int baud_rate) const
{
  switch (baud_rate) {
    case 115200:
      return B115200;
    case 230400:
      return B230400;
    case 460800:
      return B460800;
    case 921600:
      return B921600;
    default:
      throw std::runtime_error("unsupported baud rate");
  }
}

}  // namespace doorlock_sniper

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<doorlock_sniper::VideoSerialBridgeNode>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
