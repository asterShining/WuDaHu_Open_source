# 【RM2026】部署模式低带宽落点图传 - 五大湖联合大学

用于RoboMaster部署模式下英雄机器人观测落点用的低带宽图传。

[演示视频](https://www.bilibili.com/video/BV12aDMBcEob)

[RM社区 - 开源报告](https://bbs.robomaster.com/article/1883295) (如果加载不出来可能是在审核中)

<img width="502" height="323" alt="视频封面" src="https://github.com/user-attachments/assets/a72e1683-be42-44d2-a3ae-7686517728fd" />

## 架构

单进程 3 线程，纯 C++ + CMake，无 ROS2 依赖。

```
Thread 1: Camera         Thread 2: Pipeline           Thread 3: Display (可选)
  GXDQBuf (阻塞)           从 FrameSlot 读最新帧         从 DisplaySlot 读帧
  Bayer→BGR 转换            ROI裁剪 + 缩放                cv::imshow × 4
  写入 FrameSlot ────→     静态区域模糊 + 运动轨迹         debug dump
                            GStreamer x264 编码
                            直接分片为 288B 串口 payload
                            构建 300B 帧 (magic+seq+CRC)
                            阻塞写入串口 ──→ /dev/ttyACM0
```

**对比 ROS2 版本的改进：**

- 消除了 150 字节 `VideoPacket` 中间分片格式（GStreamer 直出 → 串口帧）
- 单进程替代双进程（无 DDS 序列化/反序列化开销）
- 64KB 环形缓冲区替代 `vector + memmove`
- SPSC 帧槽替代 ROS2 executor 调度（零抖动）
- 构建：`cmake && make` 替代 `colcon build`

**串口帧协议与接收端完全兼容。**

## 文件结构

```
standalone/
├── CMakeLists.txt              # 纯 CMake，支持 FAKE_ONLY 模式
├── config/
│   └── sniper.yaml             # 默认配置
├── src/
│   ├── main.cpp                # 入口：3 线程编排 + 信号处理
│   ├── camera.hpp/.cpp         # 大恒相机采集 / fake 合成帧
│   ├── pipeline.hpp/.cpp       # 图像处理 + GStreamer 编码 + 串口发送
│   ├── serial.hpp/.cpp         # 串口管理 / fake 内存队列
│   ├── display.hpp/.cpp        # 调试显示窗口
│   ├── fake_decoder.hpp        # 内置 H.264 解码回环（测试用）
│   ├── config.hpp/.cpp         # YAML 配置 + CLI 覆盖
│   ├── stream_buffer.hpp       # 64KB 环形缓冲区
│   ├── frame_slot.hpp          # SPSC 帧槽
│   ├── crc16.hpp               # CRC16-CCITT
│   ├── protocol.hpp            # 串口帧协议常量
│   └── log.hpp                 # 日志宏
└── decoder/
    ├── serial_decoder.py       # 串口直接解码显示
    ├── mqtt_decoder.py         # MQTT 解码显示
    ├── common.py               # 共享：chunk 解析、CRC、叠加
    └── requirements.txt
Galaxy_camera/                  # 大恒 Galaxy SDK（已包含）
```

## 环境要求

- Ubuntu Linux (22.04 / 24.04)
- 大恒相机 Galaxy SDK（仓库已包含 `Galaxy_camera/`）

## 安装依赖

```bash
sudo apt update
sudo apt install -y \
  build-essential cmake pkg-config \
  libopencv-dev libyaml-cpp-dev \
  libgstreamer1.0-dev libgstreamer-plugins-base1.0-dev \
  gstreamer1.0-plugins-good gstreamer1.0-plugins-ugly gstreamer1.0-libav
```

解码端 Python 依赖：

```bash
pip install av opencv-python pyserial paho-mqtt
```

如果目标机器还没有配置大恒 USB 运行环境，至少需要：
- 安装 udev 规则：`Galaxy_camera/config/99-galaxy-u3v.rules`
- 确认 `usbfs_memory_mb` 足够大：`Galaxy_camera/SetUSBStack.sh`

## 编译

```bash
cd standalone
mkdir build && cd build
cmake ..
make -j$(nproc)
```

无大恒 SDK 环境（仅测试用）：

```bash
cmake .. -DFAKE_ONLY=ON
make -j$(nproc)
```

## 运行

### 发送端（机器人上）

```bash
./doorlock_sniper --config ../config/sniper.yaml
```

可用 `--set key=value` 覆盖任意配置项：

```bash
./doorlock_sniper --config ../config/sniper.yaml \
  --set encoder.output_size=300 \
  --set serial.port=/dev/ttyACM1
```

### 接收端（操作手电脑）

串口直连：

```bash
python3 decoder/serial_decoder.py --port /dev/ttyACM0
```

MQTT（通过自定义客户端转发）：

```bash
python3 decoder/mqtt_decoder.py --broker 192.168.12.1 --mqtt-port 3333
```

### 无硬件测试

```bash
./doorlock_sniper --set camera.fake=true --set serial.fake=true
```

合成相机生成移动目标画面，内置解码器回环验证全链路（编码 → 分帧 → CRC → 解码）。

## 配置参数

详见 [`config/sniper.yaml`](standalone/config/sniper.yaml)，主要参数：

| 参数 | 默认值 | 说明 |
|------|--------|------|
| `encoder.output_size` | 300 | 编码分辨率（正方形） |
| `encoder.target_bitrate` | 80 | x264 目标码率 (kbps) |
| `encoder.x264_preset` | veryslow | x264 速度预设 |
| `bandwidth.limit_kbytes_per_s` | 14.0 | 串口发送带宽上限 (KB/s) |
| `serial.baud_rate` | 921600 | 串口波特率 |
| `camera.fake` | false | 使用合成测试图 |
| `serial.fake` | false | 使用内存回环（不需要真实串口） |

---

本工程仅为一个演示工程，开发过程中使用了LLM作为辅助。欢迎大家基于这个思路开发更好的自定义客户端。
