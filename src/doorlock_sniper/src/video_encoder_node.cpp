#include "doorlock_sniper/video_encoder_node.hpp"
#include <cv_bridge/cv_bridge.h>
#include <rclcpp_components/register_node_macro.hpp>
#include <algorithm>
#include <cctype>
#include <chrono>
#include <cstring>  // 为 memcpy/memset
#include <filesystem>
#include <iomanip>
#include <sstream>
// 串口相关
#include <fcntl.h>
#include <termios.h>
#include <unistd.h>
#include <errno.h>

namespace doorlock_sniper
{

namespace
{

// 这里把用户参数里的整数波特率统一映射到 termios 常量，作用是让 launch/参数文件里的 baud 真正生效；
// 原因是之前虽然声明了 serial_baud 参数，但实际始终硬编码 921600，调参和实物配置会发生语义漂移。
speed_t resolve_termios_baud(int baud)
{
  switch (baud) {
    case 9600:
      return B9600;
    case 19200:
      return B19200;
    case 38400:
      return B38400;
    case 57600:
      return B57600;
    case 115200:
      return B115200;
    case 230400:
      return B230400;
    case 460800:
      return B460800;
#ifdef B921600
    case 921600:
      return B921600;
#endif
    default:
      return static_cast<speed_t>(0);
  }
}

}  // namespace

VideoEncoderNode::VideoEncoderNode(const rclcpp::NodeOptions & options)
: Node("video_encoder_node", options),
  pipeline_(nullptr),
  appsrc_(nullptr),
  appsink_(nullptr),
  bus_(nullptr),
  packet_sequence_id_(0),    // 初始化顺序与声明一致
  frame_count_(0),
  display_running_(false)    // 最后初始化
{
  constexpr int kVideoPacketBytes = 150;

  param_input_topic_ = this->declare_parameter("input_topic", "/image_raw");
  param_crop_size_ = this->declare_parameter("crop_size", 800);
  param_output_size_ = this->declare_parameter("output_size", 400);
  param_output_fps_ = this->declare_parameter("output_fps", 60);
  param_target_bitrate_ = this->declare_parameter("target_bitrate", 40);
  param_packet_size_ = this->declare_parameter("packet_size", kVideoPacketBytes);
  param_static_simplify_ = this->declare_parameter("static_simplify", true);
  param_motion_threshold_ = this->declare_parameter("motion_threshold", 14);
  param_motion_erode_px_ = this->declare_parameter("motion_erode_px", 1);
  param_motion_dilate_px_ = this->declare_parameter("motion_dilate_px", 2);
  param_motion_trail_frames_ = this->declare_parameter("motion_trail_frames", 3);
  param_trail_disable_motion_ratio_ = this->declare_parameter("trail_disable_motion_ratio", 0.30);
  param_bg_update_alpha_ = this->declare_parameter("bg_update_alpha", 0.01);
  param_bg_blur_sigma_ = this->declare_parameter("bg_blur_sigma", 1.2);
  param_center_clear_size_ = this->declare_parameter("center_clear_size", 100);
  param_force_monochrome_ = this->declare_parameter("force_monochrome", false);
  param_bandwidth_limit_kbytes_ = this->declare_parameter("bandwidth_limit_kbytes", 7.0);
  param_bandwidth_window_s_ = this->declare_parameter("bandwidth_window_s", 2.0);
  param_max_tx_delay_s_ = this->declare_parameter("max_tx_delay_s", 1.0);
  param_enable_display_ = this->declare_parameter("enable_display", true);
  param_x264_preset_ = this->declare_parameter("x264_preset", std::string("auto"));
  param_debug_dump_enable_ = this->declare_parameter("debug_dump_enable", false);
  param_debug_dump_every_n_frames_ = this->declare_parameter("debug_dump_every_n_frames", 20);
  param_debug_dump_save_raw_ = this->declare_parameter("debug_dump_save_raw", true);
  param_debug_dump_save_roi_ = this->declare_parameter("debug_dump_save_roi", true);
  param_debug_dump_save_static_ = this->declare_parameter("debug_dump_save_static", true);
  param_debug_dump_save_final_ = this->declare_parameter("debug_dump_save_final", true);
  param_debug_dump_dir_ = this->declare_parameter("debug_dump_dir", std::string("sniper_debug_imgs"));
  param_serial_port_ = this->declare_parameter("serial_port", std::string("/dev/ttyACM0"));
  param_serial_baud_ = this->declare_parameter("serial_baud", 921600);

  if (param_output_fps_ < 1) {
    RCLCPP_WARN(this->get_logger(), "Invalid output_fps=%d, clamp to 1", param_output_fps_);
    param_output_fps_ = 1;
  }
  if (param_output_fps_ > 60) {
    RCLCPP_WARN(this->get_logger(), "output_fps=%d too high, clamp to 60", param_output_fps_);
    param_output_fps_ = 60;
  }

  if (param_packet_size_ != kVideoPacketBytes) {
    RCLCPP_WARN(
      this->get_logger(),
      "VideoPacket.msg payload is fixed to %d bytes, override packet_size %d -> %d",
      kVideoPacketBytes, param_packet_size_, kVideoPacketBytes);
    param_packet_size_ = kVideoPacketBytes;
  }

  if (param_target_bitrate_ < 200) {
    RCLCPP_WARN(
      this->get_logger(),
      "Very low bitrate (%d kbps) detected, using low-bitrate optimized pipeline",
      param_target_bitrate_);
  }
  if (param_motion_trail_frames_ < 0) {
    RCLCPP_WARN(
      this->get_logger(), "motion_trail_frames=%d invalid, clamp to 0",
      param_motion_trail_frames_);
    param_motion_trail_frames_ = 0;
  }
  if (param_motion_trail_frames_ > 15) {
    RCLCPP_WARN(
      this->get_logger(), "motion_trail_frames=%d too high, clamp to 15",
      param_motion_trail_frames_);
    param_motion_trail_frames_ = 15;
  }
  if (param_trail_disable_motion_ratio_ < 0.0) {
    RCLCPP_WARN(
      this->get_logger(), "trail_disable_motion_ratio=%.3f invalid, clamp to 0.0",
      param_trail_disable_motion_ratio_);
    param_trail_disable_motion_ratio_ = 0.0;
  }
  if (param_trail_disable_motion_ratio_ > 1.0) {
    RCLCPP_WARN(
      this->get_logger(), "trail_disable_motion_ratio=%.3f invalid, clamp to 1.0",
      param_trail_disable_motion_ratio_);
    param_trail_disable_motion_ratio_ = 1.0;
  }

  if (param_motion_erode_px_ < 0) {
    RCLCPP_WARN(
      this->get_logger(), "motion_erode_px=%d invalid, clamp to 0",
      param_motion_erode_px_);
    param_motion_erode_px_ = 0;
  }
  if (param_motion_erode_px_ > 20) {
    RCLCPP_WARN(
      this->get_logger(), "motion_erode_px=%d too high, clamp to 20",
      param_motion_erode_px_);
    param_motion_erode_px_ = 20;
  }
  if (param_motion_dilate_px_ < 0) {
    RCLCPP_WARN(
      this->get_logger(), "motion_dilate_px=%d invalid, clamp to 0",
      param_motion_dilate_px_);
    param_motion_dilate_px_ = 0;
  }
  if (param_motion_dilate_px_ > 20) {
    RCLCPP_WARN(
      this->get_logger(), "motion_dilate_px=%d too high, clamp to 20",
      param_motion_dilate_px_);
    param_motion_dilate_px_ = 20;
  }

  if (param_bandwidth_limit_kbytes_ < 1.0) {
    RCLCPP_WARN(
      this->get_logger(), "bandwidth_limit_kbytes=%.2f too low, clamp to 1.0",
      param_bandwidth_limit_kbytes_);
    param_bandwidth_limit_kbytes_ = 1.0;
  }
  if (param_bandwidth_window_s_ < 0.2) {
    RCLCPP_WARN(
      this->get_logger(), "bandwidth_window_s=%.2f too low, clamp to 0.2",
      param_bandwidth_window_s_);
    param_bandwidth_window_s_ = 0.2;
  }
  if (param_max_tx_delay_s_ < 0.05) {
    RCLCPP_WARN(
      this->get_logger(), "max_tx_delay_s=%.2f too low, clamp to 0.05",
      param_max_tx_delay_s_);
    param_max_tx_delay_s_ = 0.05;
  }
  if (param_debug_dump_every_n_frames_ < 1) {
    RCLCPP_WARN(
      this->get_logger(), "debug_dump_every_n_frames=%d invalid, clamp to 1",
      param_debug_dump_every_n_frames_);
    param_debug_dump_every_n_frames_ = 1;
  }
  if (param_debug_dump_enable_) {
    const bool any_encoder_save =
      param_debug_dump_save_raw_ || param_debug_dump_save_roi_ ||
      param_debug_dump_save_static_ || param_debug_dump_save_final_;
    if (!any_encoder_save) {
      RCLCPP_WARN(
        this->get_logger(),
        "debug_dump_enable=true but all encoder dump switches are off");
    } else {
      const std::filesystem::path dump_dir = std::filesystem::path(param_debug_dump_dir_) / "encoder";
      std::error_code ec;
      std::filesystem::create_directories(dump_dir, ec);
      if (ec) {
        RCLCPP_WARN(
          this->get_logger(),
          "Create debug dump dir failed: %s (%s), disable debug dump",
          dump_dir.string().c_str(), ec.message().c_str());
        param_debug_dump_enable_ = false;
      } else {
        RCLCPP_INFO(
          this->get_logger(),
          "Debug dump enabled: every %d frames -> %s (raw=%s roi=%s static=%s final=%s)",
          param_debug_dump_every_n_frames_,
          dump_dir.string().c_str(),
          param_debug_dump_save_raw_ ? "on" : "off",
          param_debug_dump_save_roi_ ? "on" : "off",
          param_debug_dump_save_static_ ? "on" : "off",
          param_debug_dump_save_final_ ? "on" : "off");
      }
    }
  }

  image_sub_ = this->create_subscription<sensor_msgs::msg::Image>(
    param_input_topic_,
    rclcpp::SensorDataQoS(),
    std::bind(&VideoEncoderNode::image_callback, this, std::placeholders::_1));

  packet_pub_ = this->create_publisher<doorlock_sniper::msg::VideoPacket>(
    "video_stream",
    rclcpp::QoS(rclcpp::KeepLast(3000)).reliable());

  initialize_gstreamer();

  if (param_enable_display_) {
    display_running_ = true;
    display_thread_ = std::thread(&VideoEncoderNode::display_loop, this);
  }

  RCLCPP_INFO(this->get_logger(), 
    "VideoEncoderNode: crop=%d -> %dx%d@%dfps %dkbps, packets=%dbytes, static_simplify=%s, "
    "motion_open(y=%d,x=%d), trail=%df disable@%.0f%% mono=%s, "
    "tx_limit=%.2fkB/s@%.2fs max_delay=%.2fs x264_preset=%s",
    param_crop_size_, param_output_size_, param_output_size_,
    param_output_fps_, param_target_bitrate_, param_packet_size_,
    param_static_simplify_ ? "on" : "off",
    param_motion_erode_px_, param_motion_dilate_px_,
    param_motion_trail_frames_, param_trail_disable_motion_ratio_ * 100.0,
    param_force_monochrome_ ? "on" : "off",
    param_bandwidth_limit_kbytes_, param_bandwidth_window_s_, param_max_tx_delay_s_,
    param_x264_preset_.c_str());

  init_serial();
}

VideoEncoderNode::~VideoEncoderNode()
{
  if (param_enable_display_) {
    display_running_ = false;
    if (display_thread_.joinable()) display_thread_.join();
    cv::destroyAllWindows();
  }
  shutdown_gstreamer();
  if (serial_fd_ >= 0) {
    close(serial_fd_);
    serial_fd_ = -1;
  }
}

void VideoEncoderNode::initialize_gstreamer()
{
  gst_init(nullptr, nullptr);

  pipeline_ = gst_pipeline_new("encoder_pipe");
  appsrc_ = gst_element_factory_make("appsrc", "source");
  appsink_ = gst_element_factory_make("appsink", "sink");
  GstElement *convert = gst_element_factory_make("videoconvert", "convert");
  GstElement *encoder = gst_element_factory_make("x264enc", "encoder");
  GstElement *parser = gst_element_factory_make("h264parse", "parser");

  if (!pipeline_ || !appsrc_ || !appsink_ || !convert || !encoder) {
    RCLCPP_FATAL(this->get_logger(), "GStreamer element creation failed");
    return;
  }

  GstCaps *caps = gst_caps_new_simple(
    "video/x-raw",
    "format", G_TYPE_STRING, "BGR",
    "width", G_TYPE_INT, param_output_size_,
    "height", G_TYPE_INT, param_output_size_,
    "framerate", GST_TYPE_FRACTION, param_output_fps_, 1,
    nullptr);
  g_object_set(G_OBJECT(appsrc_),
    "caps", caps,
    "stream-type", 0,
    "format", GST_FORMAT_TIME,
    "is-live", TRUE,
    "do-timestamp", TRUE,
    nullptr);
  gst_caps_unref(caps);

  const bool low_bitrate_mode = (param_target_bitrate_ <= 80);
  const int key_int = std::max(8 * param_output_fps_, 30);
  const int default_speed_preset = low_bitrate_mode ? 9 : 3;  // veryslow / veryfast
  int speed_preset = default_speed_preset;
  std::string preset_lower = param_x264_preset_;
  std::transform(
    preset_lower.begin(), preset_lower.end(), preset_lower.begin(),
    [](unsigned char c) { return static_cast<char>(std::tolower(c)); });

  if (!preset_lower.empty() && preset_lower != "auto") {
    if (preset_lower == "ultrafast") speed_preset = 1;
    else if (preset_lower == "superfast") speed_preset = 2;
    else if (preset_lower == "veryfast") speed_preset = 3;
    else if (preset_lower == "faster") speed_preset = 4;
    else if (preset_lower == "fast") speed_preset = 5;
    else if (preset_lower == "medium") speed_preset = 6;
    else if (preset_lower == "slow") speed_preset = 7;
    else if (preset_lower == "slower") speed_preset = 8;
    else if (preset_lower == "veryslow") speed_preset = 9;
    else if (preset_lower == "placebo") speed_preset = 10;
    else {
      RCLCPP_WARN(
        this->get_logger(),
        "Unknown x264_preset='%s', fallback to auto default",
        param_x264_preset_.c_str());
      speed_preset = default_speed_preset;
    }
  }

  if (low_bitrate_mode) {
    g_object_set(
      G_OBJECT(encoder),
      "bitrate", param_target_bitrate_,
      "speed-preset", speed_preset,
      "tune", 0,                  // no tuning, favor efficiency
      "byte-stream", TRUE,
      "key-int-max", key_int,     // 减少 I 帧开销
      "bframes", 4,
      "rc-lookahead", 40,
      "sync-lookahead", 20,
      "sliced-threads", FALSE,
      "ref", 5,
      "aud", TRUE,
      "vbv-buf-capacity", 500,
      "option-string", "repeat-headers=1:scenecut=0:aq-mode=2:aq-strength=1.2:mbtree=1:qcomp=0.75:subme=8:trellis=2:deblock=1,1:force-cfr=1",
      "pass", 0,
      nullptr);
  } else {
    g_object_set(
      G_OBJECT(encoder),
      "bitrate", param_target_bitrate_,
      "speed-preset", speed_preset,
      "tune", 0x00000004,         // zerolatency
      "byte-stream", TRUE,
      "key-int-max", 2 * param_output_fps_,
      "bframes", 0,
      "rc-lookahead", 0,
      "sync-lookahead", 0,
      "sliced-threads", TRUE,
      "aud", TRUE,
      "option-string", "repeat-headers=1:scenecut=0:ref=1:force-cfr=1",
      "pass", 0,
      nullptr);
  }

  GstCaps *h264_caps = gst_caps_new_simple(
    "video/x-h264",
    "stream-format", G_TYPE_STRING, "byte-stream",
    "alignment", G_TYPE_STRING, "au",
    nullptr);

  g_object_set(G_OBJECT(appsink_),
    "caps", h264_caps,
    "max-buffers", 5,
    "drop", FALSE,
    "emit-signals", FALSE,
    "sync", FALSE,
    nullptr);
  gst_caps_unref(h264_caps);

  if (parser) {
    // h264parse is useful but optional; some systems don't ship plugins-bad by default.
    g_object_set(
      G_OBJECT(parser),
      "config-interval", -1,
      "disable-passthrough", TRUE,
      nullptr);
    gst_bin_add_many(GST_BIN(pipeline_), appsrc_, convert, encoder, parser, appsink_, nullptr);
    if (!gst_element_link_many(appsrc_, convert, encoder, parser, appsink_, nullptr)) {
      RCLCPP_FATAL(this->get_logger(), "GStreamer pipeline link failed");
      return;
    }
  } else {
    RCLCPP_WARN(
      this->get_logger(),
      "GStreamer element h264parse is unavailable, continue without parser");
    gst_bin_add_many(GST_BIN(pipeline_), appsrc_, convert, encoder, appsink_, nullptr);
    if (!gst_element_link_many(appsrc_, convert, encoder, appsink_, nullptr)) {
      RCLCPP_FATAL(this->get_logger(), "GStreamer pipeline link failed");
      return;
    }
  }

  GstStateChangeReturn ret = gst_element_set_state(pipeline_, GST_STATE_PLAYING);
  if (ret == GST_STATE_CHANGE_FAILURE) {
    RCLCPP_FATAL(this->get_logger(), "GStreamer pipeline start failed");
    return;
  }
  
  bus_ = gst_element_get_bus(pipeline_);
  RCLCPP_INFO(
    this->get_logger(),
    "GStreamer encoder ready (%s mode, byte-stream)",
    low_bitrate_mode ? "low-bitrate" : "low-latency");
}

void VideoEncoderNode::shutdown_gstreamer()
{
  if (pipeline_) {
    gst_element_set_state(pipeline_, GST_STATE_NULL);
    if (bus_) gst_object_unref(bus_);
    gst_object_unref(pipeline_);
    pipeline_ = nullptr;
  }
}

void VideoEncoderNode::init_serial()
{
  last_serial_open_attempt_ns_ = this->now().nanoseconds();

  const speed_t baud = resolve_termios_baud(param_serial_baud_);
  if (baud == static_cast<speed_t>(0)) {
    RCLCPP_WARN(
      this->get_logger(),
      "Unsupported serial_baud=%d for %s, raw serial TX disabled",
      param_serial_baud_, param_serial_port_.c_str());
    return;
  }

  serial_fd_ = open(param_serial_port_.c_str(), O_WRONLY | O_NOCTTY);
  if (serial_fd_ < 0) {
    RCLCPP_WARN(
      this->get_logger(),
      "Serial port %s open failed: %s — raw video TX disabled",
      param_serial_port_.c_str(), strerror(errno));
    return;
  }

  struct termios tty {};
  if (tcgetattr(serial_fd_, &tty) != 0) {
    RCLCPP_WARN(this->get_logger(), "tcgetattr failed: %s", strerror(errno));
    close(serial_fd_);
    serial_fd_ = -1;
    return;
  }

  // 这里显式写入参数化波特率，作用是让 launch/配置文件可以切串口配置而不是被代码硬编码覆盖；
  // 原因是当前链路已经从“固定裁判串口”收敛为“原始 H.264 VCP 桥接”，串口侧必须和实际枚举设备保持一致。
  cfsetispeed(&tty, baud);
  cfsetospeed(&tty, baud);

  // 8N1，无流控
  tty.c_cflag = (tty.c_cflag & ~CSIZE) | CS8;
  tty.c_cflag &= ~(PARENB | CSTOPB | CRTSCTS);
  tty.c_cflag |= (CLOCAL | CREAD);
  tty.c_lflag = 0;
  tty.c_iflag = 0;
  tty.c_oflag = 0;
  tty.c_cc[VMIN]  = 0;
  tty.c_cc[VTIME] = 0;

  if (tcsetattr(serial_fd_, TCSANOW, &tty) != 0) {
    RCLCPP_WARN(this->get_logger(), "tcsetattr failed: %s", strerror(errno));
    close(serial_fd_);
    serial_fd_ = -1;
    return;
  }

  RCLCPP_INFO(
    this->get_logger(),
    "Serial port %s opened at %dbps for raw H.264 TX",
    param_serial_port_.c_str(), param_serial_baud_);
}

void VideoEncoderNode::write_serial_chunk(const uint8_t * data, size_t data_len)
{
  const int64_t now_ns = this->now().nanoseconds();

  if (data == nullptr || data_len == 0u) {
    return;
  }

  if (serial_fd_ < 0) {
    if ((last_serial_open_attempt_ns_ == 0) ||
        ((now_ns - last_serial_open_attempt_ns_) >= 1000000000LL)) {
      // 这里在串口当前未连接时按秒重试打开设备，作用是让“先启动节点、后插上 C 板”的联调流程不再需要重启上位机进程；
      // 原因是 USB CDC 的枚举时机受设备上电、线材和系统识别影响，若只在构造函数里尝试一次，后续即便设备出现也永远不会恢复。
      init_serial();
    }

    if (serial_fd_ < 0) {
      // 这里把“上位机当前没有拿到 C 板对应串口设备”单独记账，作用是让周期日志能够明确区分“没有待发数据”和“根本没连上设备”；
      // 原因是联调时最常见的问题就是设备节点没枚举出来，如果只看成功计数为零，很难判断断点到底在上位机内部还是 USB 物理连接。
      serial_tx_not_open_count_++;
      return;
    }
  }

  size_t written_total = 0u;
  while (written_total < data_len) {
    // 这里循环处理短写，作用是确保当前这块原始 H.264 数据完整落到 VCP；
    // 原因是 USB CDC/tty 在高频小包场景下允许一次 write 只消费部分字节，若不补写会把码流截断成不可恢复的坏流。
    const ssize_t written = write(serial_fd_, data + written_total, data_len - written_total);
    if (written > 0) {
      written_total += static_cast<size_t>(written);
      continue;
    }

    if (written < 0 && errno == EINTR) {
      // 这里仅对 EINTR 原地重试，作用是把被信号打断的系统调用恢复成完整写入；
      // 原因是链路改成原始码流后不能再接受“半个 chunk 就退出”的行为，否则下游云台板只能拿到坏的字节序列。
      continue;
    }

    RCLCPP_WARN_THROTTLE(
      this->get_logger(), *this->get_clock(), 2000,
      "Serial raw write failed after %zu/%zu bytes: %s",
      written_total, data_len, strerror(errno));
    serial_tx_fail_count_++;

    if (serial_fd_ >= 0) {
      // 这里在运行中出现写失败后主动关闭句柄，作用是把“旧句柄残废但仍非负”的状态收敛回统一的未连接态；
      // 原因是 USB 线松动或设备重枚举后，继续持有旧 fd 只会反复报错，不利于后续自动重连。
      close(serial_fd_);
      serial_fd_ = -1;
    }

    return;
  }

  // 这里仅在整块数据完整写入后再累计成功统计，作用是确保“发送成功”这个结论严格对应到 C 板串口真正收到了一整个 chunk；
  // 原因是这条链路承载的是连续 H.264 字节流，哪怕少写一个字节，下游也会把后续所有数据都看成错位坏流。
  serial_tx_bytes_total_ += data_len;
  serial_tx_chunk_count_++;
  serial_tx_last_chunk_bytes_ = static_cast<uint32_t>(data_len);
  last_serial_tx_success_ns_ = now_ns;
}

cv::Mat VideoEncoderNode::preprocess_image(
  const cv::Mat & input,
  cv::Mat * roi_downsample,
  cv::Mat * static_removed)
{
  int x = (input.cols - param_crop_size_) / 2;
  int y = (input.rows - param_crop_size_) / 2;
  x = std::max(0, x);
  y = std::max(0, y);
  int w = std::min(param_crop_size_, input.cols - x);
  int h = std::min(param_crop_size_, input.rows - y);

  cv::Mat cropped = input(cv::Rect(x, y, w, h));
  cv::Mat resized;
  cv::resize(cropped, resized, cv::Size(param_output_size_, param_output_size_), 
             0, 0, cv::INTER_LINEAR);
  if (roi_downsample) {
    resized.copyTo(*roi_downsample);
  }
  cv::Mat working = resized;
  if (param_force_monochrome_) {
    cv::Mat gray_full;
    cv::cvtColor(working, gray_full, cv::COLOR_BGR2GRAY);
    cv::cvtColor(gray_full, working, cv::COLOR_GRAY2BGR);
  }

  if (!param_static_simplify_) {
    if (static_removed) {
      working.copyTo(*static_removed);
    }
    return working;
  }

  cv::Mat gray;
  cv::cvtColor(working, gray, cv::COLOR_BGR2GRAY);
  if (background_gray_f32_.empty()) {
    gray.convertTo(background_gray_f32_, CV_32F);
    return working;
  }

  cv::Mat bg_u8;
  cv::convertScaleAbs(background_gray_f32_, bg_u8);

  cv::Mat diff;
  cv::absdiff(gray, bg_u8, diff);

  cv::Mat motion_mask;
  cv::threshold(diff, motion_mask, param_motion_threshold_, 255, cv::THRESH_BINARY);
  if (param_motion_erode_px_ > 0) {
    if (motion_erode_kernel_.empty()) {
      const int k = 2 * param_motion_erode_px_ + 1;
      motion_erode_kernel_ = cv::getStructuringElement(
        cv::MORPH_ELLIPSE, cv::Size(k, k));
    }
    cv::erode(motion_mask, motion_mask, motion_erode_kernel_, cv::Point(-1, -1), 1);
  }
  if (param_motion_dilate_px_ > 0) {
    if (motion_dilate_kernel_.empty()) {
      const int k = 2 * param_motion_dilate_px_ + 1;
      motion_dilate_kernel_ = cv::getStructuringElement(
        cv::MORPH_ELLIPSE, cv::Size(k, k));
    }
    cv::dilate(motion_mask, motion_mask, motion_dilate_kernel_, cv::Point(-1, -1), 1);
  }
  const double motion_ratio_raw =
    static_cast<double>(cv::countNonZero(motion_mask)) / static_cast<double>(motion_mask.total());
  const bool suppress_trail = (motion_ratio_raw >= param_trail_disable_motion_ratio_);

  // 中心区域保护：不做静态模糊
  if (param_center_clear_size_ > 0) {
    const int clear_size = std::min({param_center_clear_size_, working.cols, working.rows});
    const int x0 = std::max(0, working.cols / 2 - clear_size / 2);
    const int y0 = std::max(0, working.rows / 2 - clear_size / 2);
    const int cw = std::min(clear_size, working.cols - x0);
    const int ch = std::min(clear_size, working.rows - y0);
    cv::rectangle(motion_mask, cv::Rect(x0, y0, cw, ch), cv::Scalar(255), cv::FILLED);
  }

  cv::Mat static_base = working.clone();
  if (!param_force_monochrome_ && param_target_bitrate_ <= 80) {
    cv::Mat gray_bg;
    cv::cvtColor(static_base, gray_bg, cv::COLOR_BGR2GRAY);
    cv::cvtColor(gray_bg, static_base, cv::COLOR_GRAY2BGR);
  }
  cv::Mat blurred_static;
  cv::GaussianBlur(
    static_base,
    blurred_static,
    cv::Size(),
    std::max(0.0, param_bg_blur_sigma_),
    std::max(0.0, param_bg_blur_sigma_));

  cv::Mat focused = blurred_static.clone();
  working.copyTo(focused, motion_mask);
  if (static_removed) {
    focused.copyTo(*static_removed);
  }

  // 运动拖影：简单时域 max（当前+历史N帧），仅作用在运动区域联合掩码
  if (param_motion_trail_frames_ > 0) {
    motion_mask_history_.push_back(motion_mask.clone());
    trail_frame_history_.push_back(working.clone());
    const size_t max_history = static_cast<size_t>(param_motion_trail_frames_ + 1);
    while (motion_mask_history_.size() > max_history) {
      motion_mask_history_.pop_front();
    }
    while (trail_frame_history_.size() > max_history) {
      trail_frame_history_.pop_front();
    }

    const size_t history_size = motion_mask_history_.size();
    if (!suppress_trail && history_size > 1 && history_size == trail_frame_history_.size()) {
      cv::Mat trail_mask = motion_mask.clone();
      cv::Mat trail_img = working.clone();
      for (size_t i = 0; i < history_size - 1; ++i) {
        cv::bitwise_or(trail_mask, motion_mask_history_[i], trail_mask);
        cv::max(trail_img, trail_frame_history_[i], trail_img);
      }
      trail_img.copyTo(focused, trail_mask);
    }
  } else {
    motion_mask_history_.clear();
    trail_frame_history_.clear();
  }

  cv::accumulateWeighted(gray, background_gray_f32_, std::clamp(param_bg_update_alpha_, 0.001, 0.2));
  return focused;
}

void VideoEncoderNode::image_callback(const sensor_msgs::msg::Image::SharedPtr msg)
{
  try {
    // 仅在明确要求低于 60fps 时做抽帧；60fps 模式不主动丢帧
    if (param_output_fps_ < 60) {
      const int64_t stamp_ns = rclcpp::Time(msg->header.stamp).nanoseconds();
      const int64_t frame_interval_ns = 1000000000LL / std::max(param_output_fps_, 1);
      const int64_t now_ns = (stamp_ns > 0) ? stamp_ns : this->now().nanoseconds();
      if (last_encode_stamp_ns_ > 0 && (now_ns - last_encode_stamp_ns_) < frame_interval_ns) {
        return;
      }
      last_encode_stamp_ns_ = now_ns;
    }

    cv::Mat input = cv_bridge::toCvShare(msg, "bgr8")->image;
    cv::Mat roi_downsample;
    cv::Mat static_removed;
    cv::Mat processed = preprocess_image(input, &roi_downsample, &static_removed);
    
    if (param_enable_display_) {
      cv::Mat raw_preview;
      cv::resize(
        input,
        raw_preview,
        cv::Size(std::max(1, input.cols / 2), std::max(1, input.rows / 2)),
        0,
        0,
        cv::INTER_AREA);
      std::lock_guard<std::mutex> lock(frame_mutex_);
      raw_preview.copyTo(display_raw_frame_);
      roi_downsample.copyTo(display_roi_frame_);
      static_removed.copyTo(display_static_frame_);
      processed.copyTo(display_frame_);
    }
    
    push_frame_to_gstreamer(processed);
    pull_stream_and_packetize();
    
    frame_count_++;
    
  } catch (const cv_bridge::Exception & e) {
    RCLCPP_ERROR(this->get_logger(), "cv_bridge error: %s", e.what());
  }
}

void VideoEncoderNode::push_frame_to_gstreamer(const cv::Mat & frame)
{
  if (!appsrc_ || frame.empty()) return;

  size_t size = frame.total() * frame.elemSize();
  GstBuffer *buffer = gst_buffer_new_allocate(nullptr, size, nullptr);
  
  GstMapInfo map;
  if (gst_buffer_map(buffer, &map, GST_MAP_WRITE)) {
    memcpy(map.data, frame.data, size);
    gst_buffer_unmap(buffer, &map);
    
    GstFlowReturn ret;
    g_signal_emit_by_name(appsrc_, "push-buffer", buffer, &ret);
    if (ret != GST_FLOW_OK) {
      RCLCPP_WARN(this->get_logger(), "Push buffer failed: %d", ret);
    }
  }
  gst_buffer_unref(buffer);
}

// 150B 分包 + 带宽窗口限速 + 队列时延上限
void VideoEncoderNode::pull_stream_and_packetize()
{
  if (!appsink_) return;

  const size_t packet_bytes = static_cast<size_t>(param_packet_size_);
  const int64_t window_ns = static_cast<int64_t>(param_bandwidth_window_s_ * 1e9);
  const size_t window_limit_bytes = static_cast<size_t>(
    param_bandwidth_limit_kbytes_ * 1000.0 * param_bandwidth_window_s_);
  const size_t max_backlog_bytes = static_cast<size_t>(
    param_bandwidth_limit_kbytes_ * 1000.0 * param_max_tx_delay_s_);
  const int64_t telemetry_ns = this->now().nanoseconds();

  while (true) {
    GstSample *sample = gst_app_sink_try_pull_sample(GST_APP_SINK(appsink_), 0);
    if (!sample) break;

    GstBuffer *buffer = gst_sample_get_buffer(sample);
    if (!buffer) {
      gst_sample_unref(sample);
      continue;
    }

    GstMapInfo map;
    if (gst_buffer_map(buffer, &map, GST_MAP_READ)) {
      std::lock_guard<std::mutex> lock(buffer_mutex_);

      // 追加到流缓冲区
      size_t old_size = stream_buffer_.size();
      stream_buffer_.resize(old_size + map.size);
      memcpy(stream_buffer_.data() + old_size, map.data, map.size);

      // 2秒滑动窗口硬限速：任何窗口内总字节不超过 window_limit_bytes
      while (stream_buffer_.size() >= packet_bytes) {
        const int64_t now_ns = this->now().nanoseconds();
        while (!sent_window_.empty() && (now_ns - sent_window_.front().first) > window_ns) {
          sent_window_bytes_ -= sent_window_.front().second;
          sent_window_.pop_front();
        }

        if (sent_window_bytes_ + packet_bytes > window_limit_bytes) {
          break;
        }

        doorlock_sniper::msg::VideoPacket pkt;
        pkt.sequence_id = packet_sequence_id_++;
        pkt.timestamp_ns = now_ns;

        pkt.data.fill(0);
        memcpy(pkt.data.data(), stream_buffer_.data(), param_packet_size_);

        packet_pub_->publish(pkt);
        // 这里继续沿用 ROS 内部 150B 分块，同时把同一块原始 H.264 字节流写到云台板的 VCP；
        // 原因是本地调试链路仍依赖 VideoPacket.msg，而官方 0x0310 封包职责已经收口到云台板，PC 侧不能再直接伪造裁判包。
        write_serial_chunk(pkt.data.data(), static_cast<size_t>(param_packet_size_));
        sent_window_.emplace_back(now_ns, packet_bytes);
        sent_window_bytes_ += packet_bytes;

        memmove(stream_buffer_.data(), 
                stream_buffer_.data() + param_packet_size_,
                stream_buffer_.size() - param_packet_size_);
        stream_buffer_.resize(stream_buffer_.size() - param_packet_size_);
      }

      // 排队时延上限：防止突发造成长延时。超限时丢弃旧数据。
      if (stream_buffer_.size() > max_backlog_bytes) {
        const size_t target_drop = stream_buffer_.size() - max_backlog_bytes;
        size_t drop_bytes = target_drop;

        // 尽量对齐到下一个 Annex-B 起始码，减少解码错误持续时间
        for (size_t i = target_drop; i + 4 < stream_buffer_.size(); ++i) {
          const bool start_code_3 = (stream_buffer_[i] == 0 && stream_buffer_[i + 1] == 0 &&
                                     stream_buffer_[i + 2] == 1);
          const bool start_code_4 = (stream_buffer_[i] == 0 && stream_buffer_[i + 1] == 0 &&
                                     stream_buffer_[i + 2] == 0 && stream_buffer_[i + 3] == 1);
          if (start_code_3 || start_code_4) {
            drop_bytes = i;
            break;
          }
        }

        memmove(
          stream_buffer_.data(), stream_buffer_.data() + drop_bytes, stream_buffer_.size() - drop_bytes);
        stream_buffer_.resize(stream_buffer_.size() - drop_bytes);

        dropped_bytes_ += drop_bytes;
        dropped_events_++;
        if (dropped_events_ % 20 == 1) {
          RCLCPP_WARN(
            this->get_logger(),
            "TX backlog clipped: dropped=%zuB backlog=%zuB total_dropped=%luB events=%u",
            drop_bytes, stream_buffer_.size(), dropped_bytes_, dropped_events_);
        }
      }

      gst_buffer_unmap(buffer, &map);
    }
    gst_sample_unref(sample);
  }

  if (telemetry_ns - last_telemetry_ns_ > 1000000000LL) {
    const double window_kbytes = static_cast<double>(sent_window_bytes_) / 1000.0;
    const double avg_kbytes_per_s = window_kbytes / param_bandwidth_window_s_;
    const uint64_t serial_tx_chunk_delta =
      serial_tx_chunk_count_ - last_logged_serial_tx_chunk_count_;
    const uint32_t serial_tx_fail_delta =
      serial_tx_fail_count_ - last_logged_serial_tx_fail_count_;
    const uint32_t serial_tx_not_open_delta =
      serial_tx_not_open_count_ - last_logged_serial_tx_not_open_count_;
    int64_t serial_silence_ms = -1;

    if (last_serial_tx_success_ns_ > 0) {
      serial_silence_ms = (telemetry_ns - last_serial_tx_success_ns_) / 1000000LL;
    }

    last_logged_serial_tx_chunk_count_ = serial_tx_chunk_count_;
    last_logged_serial_tx_fail_count_ = serial_tx_fail_count_;
    last_logged_serial_tx_not_open_count_ = serial_tx_not_open_count_;
    last_telemetry_ns_ = telemetry_ns;

    if (serial_fd_ < 0) {
      // 这里把“当前周期上位机根本没有打开到 C 板的串口设备”打成告警，作用是让联调时第一时间确认问题停在 PC 端设备枚举层；
      // 原因是这种情况下继续盯图像编码和分包统计没有意义，必须先把 ttyACM 设备接通。
      RCLCPP_WARN(
        this->get_logger(),
        "PC->C 串口未接通: port=%s ros_pkt_total=%lu serial_ok_total=%lu not_open_delta=%u backlog=%zuB window=%.2f/%.2fkB avg=%.2fkB/s dropped=%luB",
        param_serial_port_.c_str(),
        static_cast<unsigned long>(packet_sequence_id_),
        static_cast<unsigned long>(serial_tx_chunk_count_),
        serial_tx_not_open_delta,
        stream_buffer_.size(),
        window_kbytes,
        static_cast<double>(window_limit_bytes) / 1000.0,
        avg_kbytes_per_s,
        static_cast<unsigned long>(dropped_bytes_));
      return;
    }

    if (serial_tx_chunk_delta == 0u) {
      // 这里把“本周期没有新的成功串口发送”单独打印，作用是区分“设备已经打开但没有数据送出”与“设备没打开”；
      // 原因是这两种状态的排障方向不同，前者要继续看编码输出和写串口失败，后者则先看物理连接和设备节点。
      RCLCPP_WARN(
        this->get_logger(),
        "PC->C 本周期未成功发送: port=%s ros_pkt_total=%lu serial_ok_total=%lu fail_delta=%u not_open_delta=%u backlog=%zuB last_ok_ago=%lldms last_chunk=%uB window=%.2f/%.2fkB avg=%.2fkB/s",
        param_serial_port_.c_str(),
        static_cast<unsigned long>(packet_sequence_id_),
        static_cast<unsigned long>(serial_tx_chunk_count_),
        serial_tx_fail_delta,
        serial_tx_not_open_delta,
        stream_buffer_.size(),
        static_cast<long long>(serial_silence_ms),
        serial_tx_last_chunk_bytes_,
        window_kbytes,
        static_cast<double>(window_limit_bytes) / 1000.0,
        avg_kbytes_per_s);
      return;
    }

    // 这里把“本周期已有新的成功串口发送”作为正常通信态打印，作用是让上位机日志能直接给出‘确实已经往 C 板持续送数据’的证据；
    // 原因是用户当前就是要确认两边是否接通，因此正常态必须显式打印，而不能只在故障时才出日志。
    RCLCPP_INFO(
      this->get_logger(),
      "PC->C 通信正常: port=%s serial_ok_delta=%lu serial_ok_total=%lu serial_bytes_total=%lu last_chunk=%uB fail_delta=%u backlog=%zuB window=%.2f/%.2fkB avg=%.2fkB/s dropped=%luB",
      param_serial_port_.c_str(),
      static_cast<unsigned long>(serial_tx_chunk_delta),
      static_cast<unsigned long>(serial_tx_chunk_count_),
      static_cast<unsigned long>(serial_tx_bytes_total_),
      serial_tx_last_chunk_bytes_,
      serial_tx_fail_delta,
      stream_buffer_.size(),
      window_kbytes,
      static_cast<double>(window_limit_bytes) / 1000.0,
      avg_kbytes_per_s,
      static_cast<unsigned long>(dropped_bytes_));
  }
}

void VideoEncoderNode::display_loop()
{
  cv::namedWindow("Doorlock Sniper Raw", cv::WINDOW_NORMAL);
  cv::namedWindow("Doorlock Sniper ROI", cv::WINDOW_NORMAL);
  cv::namedWindow("Doorlock Sniper Static", cv::WINDOW_NORMAL);
  cv::namedWindow("Doorlock Sniper", cv::WINDOW_NORMAL);
  cv::setWindowProperty("Doorlock Sniper Raw", cv::WND_PROP_ASPECT_RATIO, cv::WINDOW_KEEPRATIO);
  cv::resizeWindow("Doorlock Sniper ROI", param_output_size_, param_output_size_);
  cv::resizeWindow("Doorlock Sniper Static", param_output_size_, param_output_size_);
  cv::resizeWindow("Doorlock Sniper", param_output_size_, param_output_size_);
  
  while (display_running_ && rclcpp::ok()) {
    cv::Mat raw_frame;
    cv::Mat roi_frame;
    cv::Mat static_frame;
    cv::Mat frame;
    {
      std::lock_guard<std::mutex> lock(frame_mutex_);
      if (!display_raw_frame_.empty()) {
        display_raw_frame_.copyTo(raw_frame);
      }
      if (!display_roi_frame_.empty()) {
        display_roi_frame_.copyTo(roi_frame);
      }
      if (!display_static_frame_.empty()) {
        display_static_frame_.copyTo(static_frame);
      }
      if (!display_frame_.empty()) {
        display_frame_.copyTo(frame);
      }
    }
    
    if (!raw_frame.empty()) {
      cv::imshow("Doorlock Sniper Raw", raw_frame);
    }
    if (!roi_frame.empty()) {
      cv::imshow("Doorlock Sniper ROI", roi_frame);
    }
    if (!static_frame.empty()) {
      cv::imshow("Doorlock Sniper Static", static_frame);
    }
    if (!frame.empty()) {
      cv::imshow("Doorlock Sniper", frame);
    }
    if (param_debug_dump_enable_ && !frame.empty()) {
      display_frame_counter_++;
      if ((display_frame_counter_ % static_cast<uint64_t>(param_debug_dump_every_n_frames_)) == 0U) {
        const std::filesystem::path dump_dir = std::filesystem::path(param_debug_dump_dir_) / "encoder";
        std::ostringstream idx;
        idx << std::setw(8) << std::setfill('0') << display_frame_counter_;
        const std::string frame_id = idx.str();
        if (param_debug_dump_save_raw_ && !raw_frame.empty()) {
          cv::imwrite((dump_dir / ("raw_" + frame_id + ".png")).string(), raw_frame);
        }
        if (param_debug_dump_save_roi_ && !roi_frame.empty()) {
          cv::imwrite((dump_dir / ("roi_" + frame_id + ".png")).string(), roi_frame);
        }
        if (param_debug_dump_save_static_ && !static_frame.empty()) {
          cv::imwrite((dump_dir / ("static_" + frame_id + ".png")).string(), static_frame);
        }
        if (param_debug_dump_save_final_) {
          cv::imwrite((dump_dir / ("final_" + frame_id + ".png")).string(), frame);
        }
      }
    }
    cv::waitKey(1);
    
    std::this_thread::sleep_for(std::chrono::milliseconds(16));
  }
  
  cv::destroyWindow("Doorlock Sniper Raw");
  cv::destroyWindow("Doorlock Sniper ROI");
  cv::destroyWindow("Doorlock Sniper Static");
  cv::destroyWindow("Doorlock Sniper");
}

} // namespace doorlock_sniper

RCLCPP_COMPONENTS_REGISTER_NODE(doorlock_sniper::VideoEncoderNode)
