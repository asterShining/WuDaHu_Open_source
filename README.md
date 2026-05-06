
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

### 实机推荐启动命令（真相机 + 云台板 USB CDC）

先进入真相机构建目录：

```bash
cd /home/aster/robomaster/Pacific_doorlock_sniper/standalone/build-real
```

推荐直接使用稳定串口路径启动：

```bash
D_LIBRARY_PATH=/home/aster/robomaster/Pacific_doorlock_sniper/Galaxy_camera/lib/x86_64:$LD_LIBRARY_PATH \
./doorlock_sniper \
  --config /home/aster/robomaster/Pacific_doorlock_sniper/standalone/config/sniper.yaml \
  --set display.enable=false \
  --set serial.port=/dev/serial/by-id/usb-YueLuEmbedded_Vision_Comm_port_2078376B5948-if00 \
  --set serial.transport_mode=raw_h264
```

若想同时看本机预览窗口，把 `display.enable=false` 改成 `true`：

```bash
LD_LIBRARY_PATH=/home/aster/robomaster/Pacific_doorlock_sniper/Galaxy_camera/lib/x86_64:$LD_LIBRARY_PATH \
./doorlock_sniper \
  --config /home/aster/robomaster/Pacific_doorlock_sniper/standalone/config/sniper.yaml \
  --set display.enable=true \
  --set serial.port=/dev/serial/by-id/usb-YueLuEmbedded_Vision_Comm_port_2078376B5948-if00 \
  --set serial.transport_mode=raw_h264
```

启动后正常日志应至少包含：

- `Found 1 Daheng camera(s)`
- `Camera capture started`
- `Serial port ready: /dev/serial/by-id/...`
- `Pipeline started: ... transport=raw_h264`

注意：

- 真相机必须使用 `standalone/build-real/doorlock_sniper`。  
  若使用 `standalone/build/doorlock_sniper`，可能是 `FAKE_ONLY` 版本，只能跑假相机。
- 推荐优先使用 `/dev/serial/by-id/...`，不要把 `/dev/ttyACM0`、`/dev/ttyACM1` 这类会漂移的节点写死进脚本。
- 若出现 `TL Error:The device has been open`，说明相机被别的进程占用。先关闭旧的 `doorlock_sniper`、`GxViewer/GalaxyView` 或其它相机调试程序再重启。
- 若出现 `open(/dev/ttyACM*) failed: No such file or directory`，优先检查当前实际存在的串口节点，或改回 `/dev/serial/by-id/...`。

### 发送端（机器人上）

```bash
./doorlock_sniper --config ../config/sniper.yaml
```

可用 `--set key=value` 覆盖任意配置项：

```bash
./doorlock_sniper --config ../config/sniper.yaml \
  --set encoder.output_size=224 \
  --set serial.port=/dev/ttyACM1
```

### 接收端（操作手电脑）

串口直连（仅 legacy_chunk_v1 旧内层包模式）：

```bash
python3 decoder/serLial_decoder.py --port /dev/ttyACM0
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
默认 `raw_h264` 模式验证“编码 -> raw H.264 字节流 -> 解码”；
若切到 `legacy_chunk_v1`，则继续验证“编码 -> 300B 分块 -> CRC -> 解码”。

## 配置参数

详见 [`config/sniper.yaml`](standalone/config/sniper.yaml)，主要参数：

| 参数 | 默认值 | 说明 |
|------|--------|------|
| `camera.exposure_time` | 15000 | 曝光时间（微秒），默认略提亮实机画面 |
| `camera.gain` | 10.0 | 相机模拟/数字增益 |
| `camera.gamma` | 1.25 | 相机侧 Gamma，优先提亮暗部而不过分抬噪 |
| `camera.saturation` | 36 | 相机侧饱和度，默认压低到更自然的彩色观感 |
| `camera.contrast` | 0.90 | 相机侧对比度，默认轻微压低以避免高光和色块过炸 |
| `encoder.output_size` | 160 | 编码分辨率（正方形） |
| `encoder.output_fps` | 14 | 输出帧率，默认按稳定彩色档限制在低带宽链路可承受范围内 |
| `encoder.target_bitrate` | 84 | x264 目标码率 (kbps) |
| `encoder.x264_preset` | veryslow | x264 速度预设 |
| `encoder.force_monochrome` | false | 默认保留局部彩色：静态背景灰度化，运动区域与中心区保持彩色 |
| `bandwidth.limit_kbytes_per_s` | 14.0 | 串口发送带宽上限 (KB/s) |
| `serial.baud_rate` | 921600 | 串口波特率 |
| `serial.transport_mode` | raw_h264 | `raw_h264` 对接云台板桥接；`legacy_chunk_v1` 保留旧串口分包 |
| `camera.fake` | false | 使用合成测试图 |
| `serial.fake` | false | 使用内存回环（不需要真实串口） |

分辨率建议：

- 当前这条链路优先使用 `160` 档做默认档。
- 若现场确认颜色和亮度都已调顺、链路仍有余量，再尝试抬到 `176`。
- 对 `0x0310` 这种强带宽约束链路来说，分辨率不是越高越好；先保稳定和彩色自然观感更重要。

颜色策略说明：

- 默认彩色模式不是“整帧全彩”，而是“中心动态保彩”。
- 静态背景会先做灰度化和模糊，减少低码率下的彩色脏块。
- 只有中心区域内检测到动态的像素才恢复彩色；中心区域静止时仍保持黑白。
- 这样可以尽量保留弹道、灯条和目标附近的颜色提示，同时避免主体整块区域因为轻微运动重新变成彩色脏块。

---

本工程仅为一个演示工程，开发过程中使用了LLM作为辅助。欢迎大家基于这个思路开发更好的自定义客户端。
