#pragma once

#include <string>

struct Config {
  struct Camera {
    double exposure_time = 12000.0;
    double gain = 10.0;
    bool fake = false;
  } camera;

  struct Encoder {
    int crop_size = 800;
    int output_size = 400;
    int output_fps = 60;
    int target_bitrate = 40;
    std::string x264_preset = "auto";
    bool static_simplify = true;
    int motion_threshold = 14;
    int motion_erode_px = 1;
    int motion_dilate_px = 2;
    int motion_trail_frames = 3;
    double trail_disable_motion_ratio = 0.30;
    double bg_update_alpha = 0.01;
    double bg_blur_sigma = 1.2;
    int center_clear_size = 100;
    bool force_monochrome = false;
  } encoder;

  struct Serial {
    std::string port = "/dev/ttyACM0";
    int baud_rate = 921600;
    int flush_interval_ms = 20;
    int reconnect_interval_ms = 1000;
    size_t max_backlog_bytes = 9216;
    bool fake = false;
  } serial;

  struct Bandwidth {
    double limit_kbytes_per_s = 7.0;
    double window_s = 2.0;
    double max_tx_delay_s = 1.0;
  } bandwidth;

  struct Display {
    bool enable = true;
  } display;

  struct Debug {
    bool dump_enable = false;
    int dump_every_n_frames = 20;
    std::string dump_dir = "sniper_debug_imgs";
    bool dump_save_raw = true;
    bool dump_save_roi = true;
    bool dump_save_static = true;
    bool dump_save_final = true;
  } debug;

  static Config load(int argc, char** argv);
  void validate();
};
