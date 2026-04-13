#ifndef DOORLOCK_SNIPER_VIDEO_ENCODER_NODE_HPP_
#define DOORLOCK_SNIPER_VIDEO_ENCODER_NODE_HPP_

#include <gst/gst.h>
#include <gst/app/gstappsink.h>
#include <gst/app/gstappsrc.h>
#include <opencv2/opencv.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <thread>
#include <mutex>
#include <atomic>
#include <vector>
#include <deque>
#include <array>

#include "doorlock_sniper/msg/video_packet.hpp"

namespace doorlock_sniper
{

class VideoEncoderNode : public rclcpp::Node
{
public:
  explicit VideoEncoderNode(const rclcpp::NodeOptions & options);
  ~VideoEncoderNode() override;

private:
  void initialize_gstreamer();
  void shutdown_gstreamer();

  // 原始 H.264 字节流串口发送
  void init_serial();
  void write_serial_chunk(const uint8_t * data, size_t data_len);
  int serial_fd_ = -1;
  
  void image_callback(const sensor_msgs::msg::Image::SharedPtr msg);
  cv::Mat preprocess_image(
    const cv::Mat & input,
    cv::Mat * roi_downsample = nullptr,
    cv::Mat * static_removed = nullptr);
  
  void push_frame_to_gstreamer(const cv::Mat & frame);
  void pull_stream_and_packetize();
  
  void display_loop();

  GstElement * pipeline_;
  GstElement * appsrc_;
  GstElement * appsink_;
  GstBus * bus_;
  
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr image_sub_;
  rclcpp::Publisher<doorlock_sniper::msg::VideoPacket>::SharedPtr packet_pub_;
  
  // 统计与状态（调整顺序，与初始化列表一致）
  uint64_t packet_sequence_id_ = 0;   // 移到这里，先声明
  uint32_t frame_count_ = 0;
  
  // 显示线程
  std::thread display_thread_;
  std::atomic<bool> display_running_;  // 后声明
  
  std::mutex frame_mutex_;
  cv::Mat display_raw_frame_;
  cv::Mat display_roi_frame_;
  cv::Mat display_static_frame_;
  cv::Mat display_frame_;
  
  // 流式分包缓冲区
  std::vector<uint8_t> stream_buffer_;
  std::deque<std::pair<int64_t, size_t>> sent_window_;
  std::deque<cv::Mat> motion_mask_history_;
  std::deque<cv::Mat> trail_frame_history_;
  size_t sent_window_bytes_ = 0;
  uint64_t dropped_bytes_ = 0;
  uint32_t dropped_events_ = 0;
  uint64_t serial_tx_bytes_total_ = 0;      // 记录成功写到 C 板串口的总字节数，用于确认码流是否真的出主机
  uint64_t serial_tx_chunk_count_ = 0;      // 记录成功写到 C 板串口的 chunk 数，用于确认“发送成功”而不是只在本地组包
  uint32_t serial_tx_fail_count_ = 0;       // 记录写串口失败次数，用于区分“没数据”与“有数据但串口发不出去”
  uint32_t serial_tx_not_open_count_ = 0;   // 记录串口未打开时被迫放弃发送的次数，用于快速确认设备文件是否真的接通
  uint32_t serial_tx_last_chunk_bytes_ = 0; // 记录最近一次成功发送的 chunk 大小，便于核对当前分片长度
  uint64_t last_logged_serial_tx_chunk_count_ = 0; // 记录上一次统计日志时的成功发送 chunk 总数，便于打印本周期是否有新发送
  uint32_t last_logged_serial_tx_fail_count_ = 0;  // 记录上一次统计日志时的失败总数，便于观察当前周期是否新增失败
  uint32_t last_logged_serial_tx_not_open_count_ = 0; // 记录上一次统计日志时的“串口未打开”总数，便于判断是否一直没接上设备
  int64_t last_serial_tx_success_ns_ = 0;   // 记录最近一次成功写串口的时间，便于判断链路是“刚断”还是“从未接通”
  int64_t last_serial_open_attempt_ns_ = 0; // 记录最近一次尝试打开串口的时间，便于缺设备时限频重连
  int64_t last_telemetry_ns_ = 0;
  std::mutex buffer_mutex_;

  // 帧率控制
  int64_t last_encode_stamp_ns_ = 0;
  uint64_t display_frame_counter_ = 0;
  cv::Mat background_gray_f32_;
  cv::Mat motion_erode_kernel_;
  cv::Mat motion_dilate_kernel_;
  
  // 参数
  int param_crop_size_ = 800;
  int param_output_size_ = 400;
  int param_output_fps_ = 60;
  int param_target_bitrate_ = 40;
  int param_packet_size_ = 150;
  bool param_static_simplify_ = true;
  int param_motion_threshold_ = 14;
  int param_motion_erode_px_ = 1;
  int param_motion_dilate_px_ = 2;
  int param_motion_trail_frames_ = 3;
  double param_trail_disable_motion_ratio_ = 0.30;
  double param_bg_update_alpha_ = 0.01;
  double param_bg_blur_sigma_ = 1.2;
  int param_center_clear_size_ = 100;
  bool param_force_monochrome_ = false;
  double param_bandwidth_limit_kbytes_ = 7.0;
  double param_bandwidth_window_s_ = 2.0;
  double param_max_tx_delay_s_ = 1.0;
  bool param_enable_display_ = true;
  bool param_debug_dump_enable_ = false;
  int param_debug_dump_every_n_frames_ = 20;
  bool param_debug_dump_save_raw_ = true;
  bool param_debug_dump_save_roi_ = true;
  bool param_debug_dump_save_static_ = true;
  bool param_debug_dump_save_final_ = true;
  std::string param_input_topic_;
  std::string param_x264_preset_ = "auto";
  std::string param_debug_dump_dir_ = "sniper_debug_imgs";
  std::string param_serial_port_ = "/dev/ttyACM0";
  int param_serial_baud_ = 921600;
};

} // namespace doorlock_sniper

#endif
