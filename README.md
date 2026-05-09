# Pacific Doorlock Sniper

单进程 3 线程视频采集编码传输系统，纯 C++17 + CMake，无 ROS2 依赖。

## 硬件概述

整个系统由三部分组成：

```
大恒 USB3 相机 ──USB3──▶ 上位机 (doorlock_sniper) ──USB CDC──▶ 下位机 (云台板)
                                                                    │
                                                              USB CDC (透传)
                                                                    │
                                                                    ▼
                                                            操作手电脑 (解码显示)
```

| 组件 | 说明 |
|------|------|
| **大恒 USB3 相机** | Galaxy 系列 USB3 Vision 相机，采集 Bayer 原始图像 |
| **上位机** | 运行 `doorlock_sniper` 的 Linux 板卡（如 Jetson / x86 工控机），负责采集、图像处理、H.264 编码、串口发送 |
| **下位机（云台板）** | 越路嵌入式 (YueLuEmbedded) 云台控制板，通过 USB CDC 接收 H.264 码流，桥接到自定义图传客户端 |
| **操作手电脑** | 接收端，可通过串口直连或 MQTT 解码显示 |

### 数据流

```
相机 Bayer → BGR 转换 → ROI 裁剪 + 缩放 → 静态区域模糊 + 运动轨迹保留彩色
→ GStreamer x264 编码 → raw H.264 Annex-B 字节流
→ 带宽限速 → USB CDC (/dev/ttyACM0) → 云台板自定义图像桥 → 操作手端解码
```

---

## 环境要求

- Ubuntu Linux (22.04 / 24.04)
- 大恒 Galaxy USB3 相机 + SDK（仓库已包含 `Galaxy_camera/`）
- 下位机：越路嵌入式云台板，USB CDC 连接

---

## 第一步：摄像头准备

### 1.1 安装大恒 Galaxy SDK udev 规则

将 udev 规则复制到系统目录，使普通用户有权限访问相机：

```bash
sudo cp Galaxy_camera/config/99-galaxy-u3v.rules /etc/udev/rules.d/
sudo udevadm control --reload-rules
sudo udevadm trigger
```

### 1.2 增大 USB 内存

大恒相机需要较大的 USB 帧缓冲，默认 Linux 的 16MB 不够用：

```bash
# 临时设置（重启后失效）
sudo bash Galaxy_camera/SetUSBStack.sh

# 永久设置：编辑 /etc/sysctl.conf 或创建 /etc/sysctl.d/99-usbfs.conf
echo '1000' | sudo tee /sys/module/usbcore/parameters/usbfs_memory_mb
```

建议值：1000（即 1000MB = 1GB），可根据实际相机分辨率调整。

### 1.3 设置 Socket Buffer（可选，GigE 相机用）

```bash
sudo bash Galaxy_camera/SetSocketBufferSize.sh
```

USB3 相机通常不需要此步骤，但 GigE 网口相机需要。

### 1.4 连接相机

将大恒相机通过 USB3 线缆连接到上位机的 USB3 接口。

验证相机是否被识别：

```bash
lsusb | grep 2ba2
# 应能看到 Daheng / Galaxy 设备

# 也可以运行 Galaxy SDK 自带的 GxViewer 验证相机正常出图
```

---

## 第二步：安装依赖

### 2.1 系统依赖

```bash
sudo apt update
sudo apt install -y \
  build-essential cmake pkg-config \
  libopencv-dev libyaml-cpp-dev \
  libgstreamer1.0-dev libgstreamer-plugins-base1.0-dev \
  gstreamer1.0-plugins-good gstreamer1.0-plugins-ugly gstreamer1.0-libav
```

### 2.2 解码端 Python 依赖（操作手电脑用）

```bash
pip install av opencv-python pyserial paho-mqtt
```

---

## 第三步：编译（上位机）

```bash
cd standalone
mkdir build-real && cd build-real
cmake ..
make -j$(nproc)
```

编译产物：`standalone/build-real/doorlock_sniper`

> **FAKE_ONLY 模式**（无相机 / 无 SDK 环境测试用）：
> ```bash
> cmake .. -DFAKE_ONLY=ON
> make -j$(nproc)
> ```
> 此模式下只能使用 `--set camera.fake=true`，无法驱动真实相机。

---

## 第四步：运行上位机

### 4.1 确认串口设备

下位机（云台板）通过 USB CDC 连接上位机，表现为一个串口设备。

先确认云台板已用 USB 线连接到上位机，然后检查可用串口：

```bash
# 查看所有串口设备
ls /dev/serial/by-id/
# 应看到类似：usb-YueLuEmbedded_Vision_Comm_port_XXXXXXXX-if00

# 或查看 ttyACM 设备
ls /dev/ttyACM*
```

### 4.2 启动命令

**推荐启动方式**（真相机 + 云台板串口）：

```bash
cd standalone/build-real

LD_LIBRARY_PATH=$(pwd)/../Galaxy_camera/lib/x86_64:$LD_LIBRARY_PATH \
./doorlock_sniper \
  --config ../config/sniper.yaml \
  --set serial.port=/dev/serial/by-id/usb-YueLuEmbedded_Vision_Comm_port_2078376B5948-if00 \
  --set serial.transport_mode=raw_h264 \
  --set display.enable=false
```

**带本机预览窗口**（调试用，需要有显示器）：

```bash
LD_LIBRARY_PATH=$(pwd)/../Galaxy_camera/lib/x86_64:$LD_LIBRARY_PATH \
./doorlock_sniper \
  --config ../config/sniper.yaml \
  --set serial.port=/dev/serial/by-id/usb-YueLuEmbedded_Vision_Comm_port_2078376B5948-if00 \
  --set serial.transport_mode=raw_h264 \
  --set display.enable=true
```

**便捷脚本**（推荐放入启动脚本）：

```bash
#!/bin/bash
# launch_sniper.sh
cd /home/aster/robomaster/Pacific_doorlock_sniper/standalone/build-real

# 自动查找云台板串口
SERIAL_PORT=$(ls /dev/serial/by-id/usb-YueLuEmbedded* 2>/dev/null | head -1)
if [ -z "$SERIAL_PORT" ]; then
  echo "ERROR: 未找到云台板串口！请检查 USB 连接。"
  exit 1
fi

export LD_LIBRARY_PATH=/home/aster/robomaster/Pacific_doorlock_sniper/Galaxy_camera/lib/x86_64:$LD_LIBRARY_PATH
exec ./doorlock_sniper \
  --config ../config/sniper.yaml \
  --set serial.port="$SERIAL_PORT" \
  --set serial.transport_mode=raw_h264 \
  --set display.enable=false
```

### 4.3 启动后正常日志

启动成功应至少包含以下日志：

```
Doorlock Sniper starting...
Loaded config from ../config/sniper.yaml
Found 1 Daheng camera(s)
Camera capture started
Serial port ready: /dev/serial/by-id/usb-YueLuEmbedded_Vision_Comm_port_...
Pipeline started: ... transport=raw_h264
System running. Press Ctrl+C to stop.
```

### 4.4 停止

按 `Ctrl+C` 优雅退出。所有线程会依次结束，串口和相机正常关闭。

---

## 第五步：下位机（云台板）说明

### 5.1 下位机是什么

下位机是越路嵌入式 (YueLuEmbedded) 云台控制板，负责：

1. **接收 H.264 码流**：通过 USB CDC 从上位机接收 raw H.264 Annex-B 字节流
2. **自定义图像桥接**：将收到的码流透传 / 桥接到自定义图传客户端（如 `0x0310` 等专有协议）
3. **云台控制**：控制云台电机运动

### 5.2 下位机连接

```
上位机 USB 口 ──USB 线──▶ 云台板 USB Device 口 (USB CDC ACM)
```

云台板上电后在 Linux 上枚举为串口设备，VID/PID 厂商为 `YueLuEmbedded`，设备描述为 `Vision_Comm_port`。

### 5.3 确认下位机工作正常

```bash
# 检查设备是否枚举
lsusb | grep YueLu

# 检查串口节点
ls /dev/serial/by-id/ | grep YueLu

# 检查串口通信（可选：用 minicom/picocom 确认有数据输出）
picocom -b 921600 /dev/serial/by-id/usb-YueLuEmbedded_Vision_Comm_port_*
```

### 5.4 协议说明

上位机支持两种串口传输模式，通过 `serial.transport_mode` 切换：

| 模式 | 说明 |
|------|------|
| `raw_h264` (默认) | 直接输出 raw H.264 Annex-B 字节流，对接云台板自定义图像桥 |
| `legacy_chunk_v1` | 旧版 300 字节内层分包 + CRC16 协议，兼容 `decoder/serial_decoder.py` |

---

## 第六步：接收端（操作手电脑）

### 6.1 串口直连解码（仅 legacy_chunk_v1 模式）

```bash
cd standalone/decoder
python3 serial_decoder.py \
  --port /dev/ttyACM0 \
  --baud 921600 \
  --width 300 --height 300 \
  --scale 2
```

### 6.2 MQTT 解码（通过自定义客户端转发）

```bash
python3 decoder/mqtt_decoder.py --broker 192.168.12.1 --mqtt-port 3333
```

---

## 第七步：无硬件测试

在没有相机和云台板的情况下，使用 Fake 模式验证全链路：

```bash
cd standalone/build  # 或 build-real

LD_LIBRARY_PATH=$(pwd)/../Galaxy_camera/lib/x86_64:$LD_LIBRARY_PATH \
./doorlock_sniper \
  --config ../config/sniper.yaml \
  --set camera.fake=true \
  --set serial.fake=true \
  --set display.enable=true
```

合成相机生成移动目标画面，内置解码器回环验证（编码 → 分帧 → CRC → 解码），同时显示编码前和解码后两个窗口。

---

## 完整启动清单

在实际部署环境中，按以下顺序操作：

1. **硬件连接**
   - [ ] 大恒相机 USB3 线连接到上位机
   - [ ] 云台板 USB Device 线连接到上位机
   - [ ] 上位机开机

2. **摄像头环境**
   - [ ] udev 规则已安装（`ls /etc/udev/rules.d/99-galaxy-u3v.rules`）
   - [ ] `usbfs_memory_mb` 已设为 1000（`cat /sys/module/usbcore/parameters/usbfs_memory_mb`）
   - [ ] 相机可被检测（`lsusb | grep 2ba2`）

3. **上位机程序**
   - [ ] 已编译（`ls standalone/build-real/doorlock_sniper`）
   - [ ] 配置文件存在（`ls standalone/config/sniper.yaml`）
   - [ ] 启动命令已填入正确的串口路径

4. **下位机程序**
   - [ ] 云台板已上电
   - [ ] 串口设备已枚举（`ls /dev/serial/by-id/usb-YueLuEmbedded*`）
   - [ ] 下位机固件正在运行

5. **启动**
   - [ ] 执行上位机启动命令
   - [ ] 确认日志输出正常（相机检测、串口就绪、Pipeline 启动）

6. **停止**
   - [ ] `Ctrl+C` 停止上位机
   - [ ] 下位机断电或保持运行

---

## 架构

单进程 3 线程，纯 C++ + CMake，无 ROS2 依赖。

```
Thread 1: Camera         Thread 2: Pipeline           Thread 3: Display (可选)
  GXDQBuf (阻塞)           从 FrameSlot 读最新帧         从 DisplaySlot 读帧
  Bayer→BGR 转换            ROI裁剪 + 缩放                cv::imshow × 4
  写入 FrameSlot ────→     静态区域模糊 + 运动轨迹         debug dump
                            GStreamer x264 编码
                            默认输出 raw H.264 Annex-B 字节流
                            阻塞写入 USB CDC ──→ /dev/ttyACM0 ──→ 云台板自定义图像桥
                            可选 legacy_chunk_v1 回退旧 300B 内层包协议
```

**对比 ROS2 版本的改进：**

- 消除了 150 字节 `VideoPacket` 中间分片格式（GStreamer 直出 → 串口帧）
- 单进程替代双进程（无 DDS 序列化/反序列化开销）
- 64KB 环形缓冲区替代 `vector + memmove`
- SPSC 帧槽替代 ROS2 executor 调度（零抖动）
- 构建：`cmake && make` 替代 `colcon build`

默认链路面向 `raw H.264 -> C板 USB CDC -> 0x0310 -> 自定义客户端`。
若仍需兼容仓库里的旧 `decoder/serial_decoder.py`，可切回 `serial.transport_mode=legacy_chunk_v1`。

---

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
├── decoder/
│   ├── serial_decoder.py       # 串口直接解码显示
│   ├── mqtt_decoder.py         # MQTT 解码显示
│   ├── common.py               # 共享：chunk 解析、CRC、叠加
│   └── requirements.txt        # Python 依赖
└── build-real/                 # 真相机构建输出（含 Galaxy SDK）
Galaxy_camera/                  # 大恒 Galaxy SDK（已包含）
```

---

## 配置参数

详见 [`config/sniper.yaml`](standalone/config/sniper.yaml)，主要参数：

### 相机

| 参数 | 默认值 | 说明 |
|------|--------|------|
| `camera.exposure_time` | 15000 | 曝光时间（微秒） |
| `camera.gain` | 10.0 | 模拟/数字增益 |
| `camera.gamma` | 1.25 | Gamma，优先提亮暗部不过分抬噪 |
| `camera.saturation` | 36 | 饱和度，默认压低到更自然的彩色观感 |
| `camera.contrast` | 0.90 | 对比度，默认轻微压低避免高光过炸 |
| `camera.fake` | false | 使用合成测试图 |

### 编码

| 参数 | 默认值 | 说明 |
|------|--------|------|
| `encoder.crop_size` | 800 | ROI 裁剪尺寸 |
| `encoder.output_size` | 300 | 编码输出分辨率（正方形） |
| `encoder.output_fps` | 30 | 输出帧率 |
| `encoder.target_bitrate` | 110 | x264 目标码率 (kbps) |
| `encoder.x264_preset` | veryslow | x264 速度预设 |
| `encoder.intra_only` | false | 是否全 I 帧 |
| `encoder.keyframe_interval` | 30 | 关键帧间隔 |
| `encoder.h264_slices` | 4 | H.264 slice 数量 |
| `encoder.slice_max_bytes` | 600 | 每 slice 最大字节数 |
| `encoder.static_simplify` | true | 静态背景灰度化+模糊 |
| `encoder.motion_threshold` | 20 | 运动检测阈值 |
| `encoder.motion_trail_frames` | 4 | 运动轨迹帧数 |
| `encoder.bg_update_alpha` | 0.006 | 背景更新速率 |
| `encoder.bg_blur_sigma` | 1.2 | 背景模糊 sigma |
| `encoder.center_clear_size` | 123 | 中心保彩区域大小 |
| `encoder.center_color_gate` | false | 中心区域色彩门控 |
| `encoder.center_color_min_saturation` | 78 | 中心区色彩最小饱和度 |
| `encoder.center_color_min_value` | 50 | 中心区色彩最小明度 |
| `encoder.force_monochrome` | false | 全局黑白 |

### 串口

| 参数 | 默认值 | 说明 |
|------|--------|------|
| `serial.port` | 按硬件路径 | 串口设备路径，推荐 `/dev/serial/by-id/...` |
| `serial.baud_rate` | 921600 | 波特率 |
| `serial.flush_interval_ms` | 20 | 刷新间隔 |
| `serial.reconnect_interval_ms` | 1000 | 断连重试间隔 |
| `serial.max_backlog_bytes` | 6000 | 最大积压字节数 |
| `serial.transport_mode` | raw_h264 | `raw_h264` 对接云台板；`legacy_chunk_v1` 旧串口分包 |
| `serial.fake` | false | 内存回环（不需要真实串口） |

### 带宽

| 参数 | 默认值 | 说明 |
|------|--------|------|
| `bandwidth.limit_kbytes_per_s` | 15.0 | 串口发送带宽上限 (KB/s) |
| `bandwidth.window_s` | 2.0 | 限速滑动窗口 |
| `bandwidth.max_tx_delay_s` | 0.45 | 最大发送延迟 |

### 显示

| 参数 | 默认值 | 说明 |
|------|--------|------|
| `display.enable` | true | 启用 cv::imshow 预览窗口 |

### 调试

| 参数 | 默认值 | 说明 |
|------|--------|------|
| `debug.dump_enable` | false | 启用帧 dump |
| `debug.dump_every_n_frames` | 1 | dump 间隔 |
| `debug.dump_dir` | sniper_debug_imgs | dump 输出目录 |

---

## 分辨率与颜色策略建议

- 当前链路优先使用 `300` 档做默认档
- 若现场颜色亮度已调顺、链路仍有余量，可抬到 `320`
- 对带宽约束链路，分辨率不是越高越好，先保稳定和彩色自然观感

颜色策略：

- 默认彩色模式是"中心动态保彩"
- 静态背景灰度化+模糊，减少低码率下的彩色脏块
- 中心区域内检测到动态的像素恢复彩色；静止时保持黑白
- 保留弹道、灯条和目标附近的颜色提示，同时避免轻微运动导致整块区域变成彩色脏块

---

## 常见故障排查

### 相机相关

| 现象 | 原因 | 解决 |
|------|------|------|
| `TL Error: The device has been open` | 相机被其他进程占用 | 关闭旧 `doorlock_sniper`、`GxViewer` 等程序后重试 |
| `No camera found` | 相机未连接或未识别 | 检查 USB 线、`lsusb \| grep 2ba2`、udev 规则 |
| 相机画面异常 | USB 带宽不足 | 增大 `usbfs_memory_mb`、降低相机分辨率或帧率 |

### 串口相关

| 现象 | 原因 | 解决 |
|------|------|------|
| `open(/dev/ttyACM*) failed: No such file or directory` | 云台板未连接或未上电 | 检查 USB 线、确认云台板已上电 |
| 串口设备漂移 (`ttyACM0` → `ttyACM1`) | 内核枚举顺序变化 | 改用 `/dev/serial/by-id/usb-YueLuEmbedded_*` |
| 串口写入失败 | 波特率不匹配或连接断开 | 检查波特率、检查物理连接 |

### 上位机相关

| 现象 | 原因 | 解决 |
|------|------|------|
| `libgxiapi.so: cannot open shared object file` | Galaxy SDK 库路径未设置 | 检查 `LD_LIBRARY_PATH` |
| `yaml-cpp: cannot open shared object file` | yaml-cpp 未安装 | `sudo apt install libyaml-cpp-dev` |
| 程序启动后立即退出 | 配置错误或依赖缺失 | 查看完整日志输出 |

---

本工程为一个演示工程，开发过程中使用了 LLM 作为辅助。欢迎大家基于这个思路开发更好的自定义客户端。
