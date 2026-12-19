#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#if __has_include(<cv_bridge/cv_bridge.hpp>)
#include <cv_bridge/cv_bridge.hpp>
#else
#include <cv_bridge/cv_bridge.h>
#endif
#include <opencv2/opencv.hpp>
#include <thread>
#include <atomic>
#include <cstring>
#include "MvCameraControl.h"

class HikCameraNode : public rclcpp::Node {
public:
    HikCameraNode() : Node("camera_publisher"), handle_(nullptr) {
        publisher_ = this->create_publisher<sensor_msgs::msg::Image>(
            "image_raw", rclcpp::QoS(rclcpp::KeepLast(10)).reliable());

        this->declare_parameter<std::string>("pixel_format", "rgb8");
        pixel_format_ = this->get_parameter("pixel_format").as_string();
        this->declare_parameter<int>("exposure_auto", 2);
        this->declare_parameter<double>("exposure_time_us", 20000.0);
        this->declare_parameter<double>("gain_db", 10.0);
        exposure_auto_ = this->get_parameter("exposure_auto").as_int();
        exposure_time_us_ = this->get_parameter("exposure_time_us").as_double();
        gain_db_ = this->get_parameter("gain_db").as_double();
        if (MV_CC_Initialize() != MV_OK) {
            RCLCPP_ERROR(this->get_logger(), "MV_CC_Initialize failed!");
            return;
        }
        if (!init_camera()) {
            RCLCPP_ERROR(this->get_logger(), "Camera init failed!");
            return;
        }
        RCLCPP_INFO(this->get_logger(), "Camera started!");
        grab_thread_ = std::thread(&HikCameraNode::grab_loop, this);
    }

    ~HikCameraNode() {
        running_ = false;
        if (grab_thread_.joinable()) grab_thread_.join();
        if (handle_) {
            MV_CC_StopGrabbing(handle_);
            MV_CC_CloseDevice(handle_);
            MV_CC_DestroyHandle(handle_);
            handle_ = nullptr;
        }
        MV_CC_Finalize();
    }

private:
    bool init_camera() {
        MV_CC_DEVICE_INFO_LIST list;
        memset(&list, 0, sizeof(list));
        if (MV_CC_EnumDevices(MV_GIGE_DEVICE | MV_USB_DEVICE, &list) != MV_OK
            || list.nDeviceNum == 0) return false;
        if (MV_CC_CreateHandle(&handle_, list.pDeviceInfo[0]) != MV_OK) return false;
        if (MV_CC_OpenDevice(handle_) != MV_OK) {
            MV_CC_DestroyHandle(handle_);
            handle_ = nullptr;
            return false;
        }
        MV_CC_SetEnumValue(handle_, "TriggerMode", 0);
        MV_CC_SetEnumValue(handle_, "ExposureAuto", static_cast<unsigned int>(exposure_auto_));
        if (exposure_auto_ == 0) {
            MV_CC_SetFloatValue(handle_, "ExposureTime", static_cast<float>(exposure_time_us_));
            MV_CC_SetFloatValue(handle_, "Gain", static_cast<float>(gain_db_));
        }
        RCLCPP_INFO(this->get_logger(), "exposure_auto=%d time=%.0fus gain=%.1fdB",
                    exposure_auto_, exposure_time_us_, gain_db_);
        int ret = MV_OK;
        if (pixel_format_ == "bayer") {
            ret = MV_CC_SetEnumValue(handle_, "PixelFormat", PixelType_Gvsp_BayerRG8);
            RCLCPP_INFO(this->get_logger(), "pixel_format=bayer");
        } else {
            ret = MV_CC_SetEnumValue(handle_, "PixelFormat", PixelType_Gvsp_RGB8_Packed);
            if (ret != MV_OK)
                ret = MV_CC_SetEnumValue(handle_, "PixelFormat", PixelType_Gvsp_BayerRG8);
        }
        if (ret != MV_OK) {
            MV_CC_CloseDevice(handle_);
            MV_CC_DestroyHandle(handle_);
            handle_ = nullptr;
            return false;
        }
        if (MV_CC_StartGrabbing(handle_) != MV_OK) {
            MV_CC_CloseDevice(handle_);
            MV_CC_DestroyHandle(handle_);
            handle_ = nullptr;
            return false;
        }
        return true;
    }

    void grab_loop() {
        MV_FRAME_OUT out;
        memset(&out, 0, sizeof(out));
        while (rclcpp::ok() && running_) {
            if (MV_CC_GetImageBuffer(handle_, &out, 1000) != MV_OK) continue;
            const int w = out.stFrameInfo.nWidth;
            const int h = out.stFrameInfo.nHeight;
            const size_t px = (size_t)w * h;
            const size_t len = out.stFrameInfo.nFrameLen;
            cv::Mat bgr;
            if (out.stFrameInfo.enPixelType == PixelType_Gvsp_RGB8_Packed && len >= px * 3) {
                cv::Mat rgb(h, w, CV_8UC3, out.pBufAddr);
                cv::cvtColor(rgb, bgr, cv::COLOR_RGB2BGR);
            } else if (out.stFrameInfo.enPixelType == PixelType_Gvsp_BayerRG8 && len >= px) {
                cv::Mat bayer(h, w, CV_8UC1, out.pBufAddr);
                cv::cvtColor(bayer, bgr, cv::COLOR_BayerRG2BGR);
            }
            MV_CC_FreeImageBuffer(handle_, &out);
            if (bgr.empty()) continue;
            std_msgs::msg::Header header;
            header.stamp = this->now();
            header.frame_id = "camera_link";
            publisher_->publish(*cv_bridge::CvImage(header, "bgr8", bgr).toImageMsg());
        }
    }

    std::string pixel_format_{"rgb8"};
    int exposure_auto_{2};
    double exposure_time_us_{20000.0};
    double gain_db_{10.0};
    void * handle_;
    std::atomic<bool> running_{true};
    rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr publisher_;
    std::thread grab_thread_;
};

int main(int argc, char ** argv) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<HikCameraNode>());
    rclcpp::shutdown();
    return 0;
}
