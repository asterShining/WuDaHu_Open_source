#include "DxImageProc.h"
#include "GxIAPI.h"
#include "GxPixelFormat.h"

#include <camera_info_manager/camera_info_manager.hpp>
#include <image_transport/image_transport.hpp>
#include <rclcpp/logging.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/image_encodings.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>

#include <opencv2/imgproc.hpp>

#include <chrono>
#include <cstdlib>
#include <cstdint>
#include <filesystem>
#include <functional>
#include <memory>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include <dlfcn.h>
#include <rcl_interfaces/msg/parameter_descriptor.hpp>
#include <rcl_interfaces/msg/set_parameters_result.hpp>

namespace daheng_camera
{
namespace
{
constexpr uint64_t kAcquisitionBufferNum = 5;
constexpr int64_t kUsbTransferSize = 64 * 1024;
constexpr int64_t kUsbTransferUrbNum = 64;

bool isNodeAccessible(GX_NODE_ACCESS_MODE mode)
{
  return mode == GX_NODE_ACCESS_MODE_RO || mode == GX_NODE_ACCESS_MODE_WO ||
         mode == GX_NODE_ACCESS_MODE_RW;
}

bool isNodeWritable(GX_NODE_ACCESS_MODE mode)
{
  return mode == GX_NODE_ACCESS_MODE_WO || mode == GX_NODE_ACCESS_MODE_RW;
}
}  // namespace

class DahengCameraNode : public rclcpp::Node
{
public:
  explicit DahengCameraNode(const rclcpp::NodeOptions & options)
  : Node("daheng_camera", options)
  {
    RCLCPP_INFO(this->get_logger(), "Starting DahengCameraNode");

    initLibrary();
    openDevice();
    configureDevice();
    initializePublisher();
    declareParameters();
    loadCameraInfo();

    throwIfError(GXStreamOn(device_handle_), "GXStreamOn");
    stream_on_ = true;

    running_ = true;
    capture_thread_ = std::thread(&DahengCameraNode::captureLoop, this);
  }

  ~DahengCameraNode() override
  {
    running_ = false;

    if (capture_thread_.joinable()) {
      capture_thread_.join();
    }

    if (stream_on_) {
      GXStreamOff(device_handle_);
      stream_on_ = false;
    }

    if (device_handle_ != nullptr) {
      GXCloseDevice(device_handle_);
      device_handle_ = nullptr;
    }

    if (library_initialized_) {
      GXCloseLib();
      library_initialized_ = false;
    }

    RCLCPP_INFO(this->get_logger(), "DahengCameraNode destroyed");
  }

private:
  void initLibrary()
  {
    configureGalaxyEnvironment();
    throwIfError(GXInitLib(), "GXInitLib");
    library_initialized_ = true;
  }

  void configureGalaxyEnvironment()
  {
    if (std::getenv("GENICAM_GENTL64_PATH") != nullptr) {
      return;
    }

    Dl_info lib_info = {};
    if (dladdr(reinterpret_cast<void *>(&GXInitLib), &lib_info) == 0 || lib_info.dli_fname == nullptr) {
      RCLCPP_WARN(this->get_logger(), "Failed to resolve libgxiapi path for GENICAM_GENTL64_PATH");
      return;
    }

    const auto gentl_dir = std::filesystem::path(lib_info.dli_fname).parent_path();
    if (!std::filesystem::exists(gentl_dir / "GxU3VTL.cti")) {
      RCLCPP_WARN(
        this->get_logger(),
        "GxU3VTL.cti not found beside libgxiapi.so: %s",
        gentl_dir.string().c_str());
      return;
    }

    setenv("GENICAM_GENTL64_PATH", gentl_dir.c_str(), 1);
    RCLCPP_INFO(
      this->get_logger(), "Set GENICAM_GENTL64_PATH=%s", gentl_dir.string().c_str());
  }

  void openDevice()
  {
    uint32_t device_count = 0;
    GX_STATUS status = GX_STATUS_SUCCESS;

    while (rclcpp::ok()) {
      status = GXUpdateAllDeviceList(&device_count, 1000);
      if (status == GX_STATUS_SUCCESS && device_count > 0) {
        break;
      }

      if (status != GX_STATUS_SUCCESS) {
        RCLCPP_WARN(
          this->get_logger(), "Failed to enumerate Daheng cameras: [%d] %s", status,
          lastErrorString(status).c_str());
      } else {
        RCLCPP_WARN(this->get_logger(), "No Daheng camera found, retrying...");
      }
      std::this_thread::sleep_for(std::chrono::seconds(1));
    }

    if (!rclcpp::ok()) {
      throw std::runtime_error("ROS shutdown while waiting for Daheng camera");
    }

    RCLCPP_INFO(this->get_logger(), "Found Daheng camera count = %u", device_count);

    throwIfError(GXOpenDeviceByIndex(1, &device_handle_), "GXOpenDeviceByIndex");

    logDeviceInfo();
    detectPixelColorFilter();
    refreshImageGeometry();
  }

  void configureDevice()
  {
    throwIfError(
      GXSetEnumValueByString(device_handle_, "AcquisitionMode", "Continuous"),
      "Set AcquisitionMode=Continuous");
    throwIfError(
      GXSetEnumValueByString(device_handle_, "TriggerMode", "Off"),
      "Set TriggerMode=Off");
    throwIfError(
      GXSetAcqusitionBufferNumber(device_handle_, kAcquisitionBufferNum),
      "GXSetAcqusitionBufferNumber");

    setOptionalIntNode("StreamTransferSize", kUsbTransferSize);
    setOptionalIntNode("StreamTransferNumberUrb", kUsbTransferUrbNum);

    if (is_color_camera_) {
      setOptionalEnumNode("BalanceWhiteAuto", "Once");
    }
  }

  void initializePublisher()
  {
    bool use_sensor_data_qos = this->declare_parameter("use_sensor_data_qos", true);
    auto qos = use_sensor_data_qos ? rmw_qos_profile_sensor_data : rmw_qos_profile_default;
    camera_pub_ = image_transport::create_camera_publisher(this, "image_raw", qos);

    image_msg_.encoding = sensor_msgs::image_encodings::BGR8;
    image_msg_.header.frame_id = "camera_optical_frame";
    ensureBuffers(image_width_, image_height_);
  }

  void declareParameters()
  {
    declareFloatParameter("exposure_time", "ExposureTime", 1000.0, "Exposure time in microseconds");
    declareFloatParameter("gain", "Gain", 0.0, "Analog gain");

    camera_name_ = this->declare_parameter("camera_name", std::string("daheng_camera"));
    camera_info_manager_ =
      std::make_unique<camera_info_manager::CameraInfoManager>(this, camera_name_);

    camera_info_url_ = this->declare_parameter("camera_info_url", std::string(""));

    params_callback_handle_ = this->add_on_set_parameters_callback(
      std::bind(&DahengCameraNode::parametersCallback, this, std::placeholders::_1));
  }

  void loadCameraInfo()
  {
    camera_info_msg_.width = static_cast<uint32_t>(image_width_);
    camera_info_msg_.height = static_cast<uint32_t>(image_height_);

    if (camera_info_url_.empty()) {
      RCLCPP_INFO(this->get_logger(), "camera_info_url is empty, skip loading calibration");
      return;
    }

    if (!camera_info_manager_->validateURL(camera_info_url_)) {
      RCLCPP_WARN(
        this->get_logger(), "Invalid camera info URL: %s", camera_info_url_.c_str());
      return;
    }

    if (!camera_info_manager_->loadCameraInfo(camera_info_url_)) {
      RCLCPP_WARN(
        this->get_logger(), "Failed to load camera info: %s", camera_info_url_.c_str());
      return;
    }

    camera_info_msg_ = camera_info_manager_->getCameraInfo();
    RCLCPP_INFO(this->get_logger(), "Loaded camera info from %s", camera_info_url_.c_str());
  }

  void captureLoop()
  {
    int fail_count = 0;

    RCLCPP_INFO(this->get_logger(), "Publishing Daheng camera images");

    while (running_ && rclcpp::ok()) {
      PGX_FRAME_BUFFER frame = nullptr;
      GX_STATUS status = GXDQBuf(device_handle_, &frame, 1000);

      if (!running_) {
        break;
      }

      if (status == GX_STATUS_TIMEOUT) {
        continue;
      }

      if (status != GX_STATUS_SUCCESS) {
        RCLCPP_WARN(
          this->get_logger(), "GXDQBuf failed: [%d] %s", status,
          lastErrorString(status).c_str());
        if (++fail_count > 5) {
          RCLCPP_FATAL(this->get_logger(), "Daheng camera acquisition failed repeatedly");
          rclcpp::shutdown();
          break;
        }
        continue;
      }

      if (frame == nullptr) {
        RCLCPP_WARN(this->get_logger(), "GXDQBuf returned a null frame");
        continue;
      }

      bool frame_ok = (frame->nStatus == GX_FRAME_STATUS_SUCCESS);
      if (!frame_ok) {
        RCLCPP_WARN(
          this->get_logger(), "Abnormal Daheng frame status: %d", frame->nStatus);
      } else {
        std::string conversion_error;
        ensureBuffers(frame->nWidth, frame->nHeight);
        frame_ok = convertFrameToBgr(*frame, &conversion_error);
        if (!frame_ok) {
          RCLCPP_ERROR(
            this->get_logger(), "Failed to convert Daheng frame: %s",
            conversion_error.c_str());
        }
      }

      status = GXQBuf(device_handle_, frame);
      if (status != GX_STATUS_SUCCESS) {
        RCLCPP_WARN(
          this->get_logger(), "GXQBuf failed: [%d] %s", status,
          lastErrorString(status).c_str());
        if (++fail_count > 5) {
          RCLCPP_FATAL(this->get_logger(), "Daheng camera buffer recycle failed repeatedly");
          rclcpp::shutdown();
          break;
        }
        continue;
      }

      if (!frame_ok) {
        if (++fail_count > 5) {
          RCLCPP_FATAL(this->get_logger(), "Daheng camera frame handling failed repeatedly");
          rclcpp::shutdown();
          break;
        }
        continue;
      }

      image_msg_.header.stamp = this->now();
      image_msg_.width = static_cast<uint32_t>(frame->nWidth);
      image_msg_.height = static_cast<uint32_t>(frame->nHeight);
      image_msg_.step = static_cast<sensor_msgs::msg::Image::_step_type>(frame->nWidth * 3);

      camera_info_msg_.header = image_msg_.header;
      camera_info_msg_.width = image_msg_.width;
      camera_info_msg_.height = image_msg_.height;
      camera_pub_.publish(image_msg_, camera_info_msg_);

      fail_count = 0;
    }
  }

  void logDeviceInfo()
  {
    GX_STRING_VALUE vendor_name = {};
    GX_STRING_VALUE model_name = {};
    GX_STRING_VALUE serial_number = {};

    if (GXGetStringValue(device_handle_, "DeviceVendorName", &vendor_name) == GX_STATUS_SUCCESS) {
      RCLCPP_INFO(this->get_logger(), "Vendor: %s", vendor_name.strCurValue);
    }
    if (GXGetStringValue(device_handle_, "DeviceModelName", &model_name) == GX_STATUS_SUCCESS) {
      RCLCPP_INFO(this->get_logger(), "Model: %s", model_name.strCurValue);
    }
    if (GXGetStringValue(device_handle_, "DeviceSerialNumber", &serial_number) == GX_STATUS_SUCCESS) {
      RCLCPP_INFO(this->get_logger(), "Serial: %s", serial_number.strCurValue);
    }
  }

  void detectPixelColorFilter()
  {
    GX_NODE_ACCESS_MODE access_mode = GX_NODE_ACCESS_MODE_NI;
    GX_STATUS status = GXGetNodeAccessMode(device_handle_, "PixelColorFilter", &access_mode);
    if (status != GX_STATUS_SUCCESS || !isNodeAccessible(access_mode)) {
      is_color_camera_ = false;
      color_filter_ = GX_COLOR_FILTER_NONE;
      RCLCPP_INFO(this->get_logger(), "Treat camera as monochrome");
      return;
    }

    GX_ENUM_VALUE pixel_filter = {};
    throwIfError(GXGetEnumValue(device_handle_, "PixelColorFilter", &pixel_filter), "GXGetEnumValue(PixelColorFilter)");
    color_filter_ = pixel_filter.stCurValue.nCurValue;
    is_color_camera_ = (color_filter_ != GX_COLOR_FILTER_NONE);

    RCLCPP_INFO(
      this->get_logger(), "PixelColorFilter: %s (%ld)",
      pixel_filter.stCurValue.strCurSymbolic, color_filter_);
  }

  void refreshImageGeometry()
  {
    GX_INT_VALUE width_value = {};
    GX_INT_VALUE height_value = {};
    throwIfError(GXGetIntValue(device_handle_, "Width", &width_value), "GXGetIntValue(Width)");
    throwIfError(GXGetIntValue(device_handle_, "Height", &height_value), "GXGetIntValue(Height)");

    image_width_ = static_cast<int>(width_value.nCurValue);
    image_height_ = static_cast<int>(height_value.nCurValue);

    RCLCPP_INFO(
      this->get_logger(), "Image size: (%d x %d)", image_width_, image_height_);
  }

  void ensureBuffers(int width, int height)
  {
    const size_t pixel_count = static_cast<size_t>(width) * static_cast<size_t>(height);
    const size_t bgr_size = pixel_count * 3;
    if (image_msg_.data.size() != bgr_size) {
      image_msg_.data.resize(bgr_size);
    }
    if (raw8_buffer_.size() != pixel_count) {
      raw8_buffer_.resize(pixel_count);
    }
    if (raw16_buffer_.size() != pixel_count * 2) {
      raw16_buffer_.resize(pixel_count * 2);
    }
  }

  void declareFloatParameter(
    const std::string & parameter_name, const char * feature_name, double fallback_value,
    const std::string & description)
  {
    rcl_interfaces::msg::ParameterDescriptor descriptor;
    descriptor.description = description;

    GX_FLOAT_VALUE value = {};
    double initial_value = fallback_value;

    if (GXGetFloatValue(device_handle_, feature_name, &value) == GX_STATUS_SUCCESS) {
      initial_value = value.dCurValue;
      descriptor.floating_point_range.resize(1);
      descriptor.floating_point_range[0].from_value = value.dMin;
      descriptor.floating_point_range[0].to_value = value.dMax;
      descriptor.floating_point_range[0].step = value.bIncIsValid ? value.dInc : 0.0;
    } else {
      RCLCPP_WARN(
        this->get_logger(), "Failed to query %s range, fallback to %.3f",
        feature_name, fallback_value);
    }

    const double configured_value =
      this->declare_parameter(parameter_name, initial_value, descriptor);
    const GX_STATUS status = GXSetFloatValue(device_handle_, feature_name, configured_value);
    if (status != GX_STATUS_SUCCESS) {
      RCLCPP_WARN(
        this->get_logger(), "Failed to set %s to %.3f: [%d] %s",
        feature_name, configured_value, status, lastErrorString(status).c_str());
    }
  }

  void setOptionalIntNode(const char * feature_name, int64_t value)
  {
    GX_NODE_ACCESS_MODE access_mode = GX_NODE_ACCESS_MODE_NI;
    GX_STATUS status = GXGetNodeAccessMode(device_handle_, feature_name, &access_mode);
    if (status != GX_STATUS_SUCCESS || !isNodeWritable(access_mode)) {
      return;
    }

    status = GXSetIntValue(device_handle_, feature_name, value);
    if (status != GX_STATUS_SUCCESS) {
      RCLCPP_WARN(
        this->get_logger(), "Failed to set %s=%ld: [%d] %s",
        feature_name, value, status, lastErrorString(status).c_str());
    }
  }

  void setOptionalEnumNode(const char * feature_name, const char * value)
  {
    GX_NODE_ACCESS_MODE access_mode = GX_NODE_ACCESS_MODE_NI;
    GX_STATUS status = GXGetNodeAccessMode(device_handle_, feature_name, &access_mode);
    if (status != GX_STATUS_SUCCESS || !isNodeWritable(access_mode)) {
      return;
    }

    status = GXSetEnumValueByString(device_handle_, feature_name, value);
    if (status != GX_STATUS_SUCCESS) {
      RCLCPP_WARN(
        this->get_logger(), "Failed to set %s=%s: [%d] %s",
        feature_name, value, status, lastErrorString(status).c_str());
    }
  }

  rcl_interfaces::msg::SetParametersResult parametersCallback(
    const std::vector<rclcpp::Parameter> & parameters)
  {
    rcl_interfaces::msg::SetParametersResult result;
    result.successful = true;

    for (const auto & parameter : parameters) {
      GX_STATUS status = GX_STATUS_SUCCESS;

      if (parameter.get_name() == "exposure_time") {
        status = GXSetFloatValue(device_handle_, "ExposureTime", parameter.as_double());
      } else if (parameter.get_name() == "gain") {
        status = GXSetFloatValue(device_handle_, "Gain", parameter.as_double());
      } else {
        result.successful = false;
        result.reason = "Runtime update not supported for parameter: " + parameter.get_name();
        return result;
      }

      if (status != GX_STATUS_SUCCESS) {
        result.successful = false;
        result.reason =
          "Failed to set " + parameter.get_name() + ": " + lastErrorString(status);
        return result;
      }
    }

    return result;
  }

  bool convertFrameToBgr(const GX_FRAME_BUFFER & frame, std::string * error)
  {
    switch (frame.nPixelFormat) {
      case GX_PIXEL_FORMAT_MONO8:
      case GX_PIXEL_FORMAT_MONO8_SIGNED:
        return convertMono8ToBgr(
          static_cast<const uint8_t *>(frame.pImgBuf), frame.nWidth, frame.nHeight, error);
      case GX_PIXEL_FORMAT_BAYER_GR8:
      case GX_PIXEL_FORMAT_BAYER_RG8:
      case GX_PIXEL_FORMAT_BAYER_GB8:
      case GX_PIXEL_FORMAT_BAYER_BG8:
        return convertRaw8ColorToBgr(
          static_cast<const uint8_t *>(frame.pImgBuf), frame.nWidth, frame.nHeight, error);
      case GX_PIXEL_FORMAT_MONO10:
        return convertRaw16FrameToBgr(
          static_cast<const uint8_t *>(frame.pImgBuf), frame.nWidth, frame.nHeight, false,
          DX_BIT_2_9, error);
      case GX_PIXEL_FORMAT_BAYER_GR10:
      case GX_PIXEL_FORMAT_BAYER_RG10:
      case GX_PIXEL_FORMAT_BAYER_GB10:
      case GX_PIXEL_FORMAT_BAYER_BG10:
        return convertRaw16FrameToBgr(
          static_cast<const uint8_t *>(frame.pImgBuf), frame.nWidth, frame.nHeight, true,
          DX_BIT_2_9, error);
      case GX_PIXEL_FORMAT_MONO12:
        return convertRaw16FrameToBgr(
          static_cast<const uint8_t *>(frame.pImgBuf), frame.nWidth, frame.nHeight, false,
          DX_BIT_4_11, error);
      case GX_PIXEL_FORMAT_BAYER_GR12:
      case GX_PIXEL_FORMAT_BAYER_RG12:
      case GX_PIXEL_FORMAT_BAYER_GB12:
      case GX_PIXEL_FORMAT_BAYER_BG12:
        return convertRaw16FrameToBgr(
          static_cast<const uint8_t *>(frame.pImgBuf), frame.nWidth, frame.nHeight, true,
          DX_BIT_4_11, error);
      case GX_PIXEL_FORMAT_MONO10_P:
      case GX_PIXEL_FORMAT_MONO10_PACKED:
        return convertPackedFrameToBgr(frame, false, true, error);
      case GX_PIXEL_FORMAT_MONO12_P:
      case GX_PIXEL_FORMAT_MONO12_PACKED:
        return convertPackedFrameToBgr(frame, false, false, error);
      case GX_PIXEL_FORMAT_BAYER_GR10_P:
      case GX_PIXEL_FORMAT_BAYER_RG10_P:
      case GX_PIXEL_FORMAT_BAYER_GB10_P:
      case GX_PIXEL_FORMAT_BAYER_BG10_P:
      case GX_PIXEL_FORMAT_BAYER_GR10_PACKED:
      case GX_PIXEL_FORMAT_BAYER_RG10_PACKED:
      case GX_PIXEL_FORMAT_BAYER_GB10_PACKED:
      case GX_PIXEL_FORMAT_BAYER_BG10_PACKED:
        return convertPackedFrameToBgr(frame, true, true, error);
      case GX_PIXEL_FORMAT_BAYER_GR12_P:
      case GX_PIXEL_FORMAT_BAYER_RG12_P:
      case GX_PIXEL_FORMAT_BAYER_GB12_P:
      case GX_PIXEL_FORMAT_BAYER_BG12_P:
      case GX_PIXEL_FORMAT_BAYER_GR12_PACKED:
      case GX_PIXEL_FORMAT_BAYER_RG12_PACKED:
      case GX_PIXEL_FORMAT_BAYER_GB12_PACKED:
      case GX_PIXEL_FORMAT_BAYER_BG12_PACKED:
        return convertPackedFrameToBgr(frame, true, false, error);
      default:
        *error = "Unsupported pixel format: " + std::to_string(frame.nPixelFormat);
        return false;
    }
  }

  bool convertPackedFrameToBgr(
    const GX_FRAME_BUFFER & frame, bool color, bool ten_bit, std::string * error)
  {
    VxInt32 dx_status = DX_OK;
    if (ten_bit) {
      dx_status = DxRaw10PackedToRaw16(
        frame.pImgBuf, raw16_buffer_.data(),
        static_cast<VxUint32>(frame.nWidth), static_cast<VxUint32>(frame.nHeight));
    } else {
      dx_status = DxRaw12PackedToRaw16(
        frame.pImgBuf, raw16_buffer_.data(),
        static_cast<VxUint32>(frame.nWidth), static_cast<VxUint32>(frame.nHeight));
    }

    if (dx_status != DX_OK) {
      *error = "Packed raw conversion failed, code " + std::to_string(dx_status);
      return false;
    }

    return convertRaw16FrameToBgr(
      raw16_buffer_.data(), frame.nWidth, frame.nHeight, color,
      ten_bit ? DX_BIT_2_9 : DX_BIT_4_11, error);
  }

  bool convertRaw16FrameToBgr(
    const uint8_t * raw16_source, int width, int height, bool color, DX_VALID_BIT valid_bit,
    std::string * error)
  {
    const VxInt32 dx_status = DxRaw16toRaw8(
      const_cast<uint8_t *>(raw16_source), raw8_buffer_.data(),
      static_cast<VxUint32>(width), static_cast<VxUint32>(height), valid_bit);
    if (dx_status != DX_OK) {
      *error = "DxRaw16toRaw8 failed, code " + std::to_string(dx_status);
      return false;
    }

    if (color) {
      return convertRaw8ColorToBgr(raw8_buffer_.data(), width, height, error);
    }

    return convertMono8ToBgr(raw8_buffer_.data(), width, height, error);
  }

  bool convertRaw8ColorToBgr(
    const uint8_t * raw8_source, int width, int height, std::string * error)
  {
    const VxInt32 dx_status = DxRaw8toRGB24Ex(
      const_cast<uint8_t *>(raw8_source), image_msg_.data.data(),
      static_cast<VxUint32>(width), static_cast<VxUint32>(height),
      RAW2RGB_NEIGHBOUR, static_cast<DX_PIXEL_COLOR_FILTER>(color_filter_), false,
      DX_ORDER_BGR);
    if (dx_status != DX_OK) {
      *error = "DxRaw8toRGB24Ex failed, code " + std::to_string(dx_status);
      return false;
    }

    return true;
  }

  bool convertMono8ToBgr(
    const uint8_t * mono_source, int width, int height, std::string * error)
  {
    cv::Mat mono(
      height, width, CV_8UC1, const_cast<uint8_t *>(mono_source));
    cv::Mat bgr(
      height, width, CV_8UC3, image_msg_.data.data());
    cv::cvtColor(mono, bgr, cv::COLOR_GRAY2BGR);
    if (bgr.empty()) {
      *error = "OpenCV cvtColor returned an empty BGR image";
      return false;
    }
    return true;
  }

  void throwIfError(GX_STATUS status, const std::string & action)
  {
    if (status == GX_STATUS_SUCCESS) {
      return;
    }

    throw std::runtime_error(
      action + " failed: [" + std::to_string(status) + "] " + lastErrorString(status));
  }

  std::string lastErrorString(GX_STATUS status) const
  {
    GX_STATUS queried_status = status;
    size_t size = 0;
    if (GXGetLastError(&queried_status, nullptr, &size) != GX_STATUS_SUCCESS || size == 0) {
      return "No SDK error message available";
    }

    std::string message(size, '\0');
    if (GXGetLastError(&queried_status, message.data(), &size) != GX_STATUS_SUCCESS) {
      return "Failed to query SDK error message";
    }

    if (!message.empty() && message.back() == '\0') {
      message.pop_back();
    }
    return message;
  }

  sensor_msgs::msg::Image image_msg_;
  sensor_msgs::msg::CameraInfo camera_info_msg_;
  image_transport::CameraPublisher camera_pub_;

  GX_DEV_HANDLE device_handle_ = nullptr;
  bool library_initialized_ = false;
  bool stream_on_ = false;
  bool running_ = false;
  bool is_color_camera_ = false;
  int64_t color_filter_ = GX_COLOR_FILTER_NONE;
  int image_width_ = 0;
  int image_height_ = 0;

  std::vector<uint8_t> raw8_buffer_;
  std::vector<uint8_t> raw16_buffer_;

  std::string camera_name_;
  std::string camera_info_url_;
  std::unique_ptr<camera_info_manager::CameraInfoManager> camera_info_manager_;

  std::thread capture_thread_;
  OnSetParametersCallbackHandle::SharedPtr params_callback_handle_;
};

}  // namespace daheng_camera

#include <rclcpp_components/register_node_macro.hpp>

RCLCPP_COMPONENTS_REGISTER_NODE(daheng_camera::DahengCameraNode)
