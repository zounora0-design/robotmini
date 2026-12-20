// 第三/四题：从仿真相机识别待激活靶，解算靶的位姿，并计算云台瞄准角度。
//
// 程序只依赖相机图像、相机内参和云台反馈，不读取 /rune/state。
// 已加入重力弹道补偿；默认 command_mode=1（只控制云台、不开火），
// 确认瞄准无误后可改成 2 做击打测试。

#include "ballistic.hpp"
#include "lamp.hpp"

#include <opencv2/calib3d.hpp>
#include <opencv2/core.hpp>
#include <opencv2/imgproc.hpp>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <robomini_interfaces/msg/gimbal_to_vision.hpp>
#include <robomini_interfaces/msg/vision_to_gimbal.hpp>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <exception>
#include <mutex>
#include <stdexcept>
#include <string>
#include <vector>

namespace {
using Image = sensor_msgs::msg::Image;
using CameraInfo = sensor_msgs::msg::CameraInfo;
using GimbalToVision = robomini_interfaces::msg::GimbalToVision;
using VisionToGimbal = robomini_interfaces::msg::VisionToGimbal;
using Clock = std::chrono::steady_clock;

// 将 ROS 图像消息转换为 OpenCV 常用的 BGR 格式。
cv::Mat toBGR(const Image& m) {
    const auto& enc = m.encoding;
    const bool alpha = enc == "rgba8" || enc == "bgra8";
    if (!alpha && enc != "rgb8" && enc != "bgr8" && enc != "rgba8" && enc != "bgra8")
        throw std::runtime_error("Unsupported image encoding: " + enc);
    if (!m.width || !m.height || m.step < m.width * (alpha ? 4u : 3u) ||
        m.data.size() < static_cast<std::size_t>(m.step) * m.height)
        throw std::runtime_error("Incomplete image message");

    cv::Mat input(int(m.height), int(m.width), alpha ? CV_8UC4 : CV_8UC3,
                  const_cast<unsigned char*>(m.data.data()), m.step);
    if (enc == "bgr8") return input.clone();

    cv::Mat bgr;
    if (enc == "rgb8") cv::cvtColor(input, bgr, cv::COLOR_RGB2BGR);
    else if (enc == "rgba8") cv::cvtColor(input, bgr, cv::COLOR_RGBA2BGR);
    else cv::cvtColor(input, bgr, cv::COLOR_BGRA2BGR);
    return bgr;
}
}  // namespace

class LampAimNode : public rclcpp::Node {
public:
    LampAimNode() : Node("lamp_aim") {
        target_light_radius_ = declare_parameter<double>("target_light_radius", 0.0475);
        camera_offset_forward_ = declare_parameter<double>("camera_offset_forward", 0.036);
        camera_offset_up_ = declare_parameter<double>("camera_offset_up", 0.075);
        muzzle_offset_forward_ = declare_parameter<double>("muzzle_offset_forward", 0.095);
        default_bullet_speed_ = declare_parameter<double>("default_bullet_speed", 12.0);
        gravity_ = declare_parameter<double>("gravity", 9.81);
        bullet_speed_ = default_bullet_speed_;
        if (!(gravity_ >= 0.0) || !std::isfinite(gravity_)) {
            throw std::runtime_error("gravity must be a finite non-negative value");
        }
        if (!(default_bullet_speed_ > 0.0) || !std::isfinite(default_bullet_speed_)) {
            throw std::runtime_error("default_bullet_speed must be positive");
        }
        // 失去目标时回到“能看到整圈靶”的搜索姿态，避免云台停在高处看不到低处的待激活靶。
        search_enabled_ = declare_parameter<bool>("search_enabled", true);
        search_yaw_ = declare_parameter<double>("search_yaw", 0.0);
        search_pitch_ = declare_parameter<double>("search_pitch", 0.22);
        if (!std::isfinite(search_yaw_) || !std::isfinite(search_pitch_)) {
            throw std::runtime_error("search_yaw/search_pitch must be finite");
        }
        max_reprojection_error_ = declare_parameter<double>("max_reprojection_error", 5.0);
        target_timeout_sec_ = declare_parameter<double>("target_timeout_sec", 2.0);
        yaw_limit_ = declare_parameter<double>("yaw_limit", 1.5707963267948966);
        pitch_min_ = declare_parameter<double>("pitch_min", -0.17453292519943295);
        pitch_max_ = declare_parameter<double>("pitch_max", 0.7853981633974483);

        dry_run_ = declare_parameter<bool>("dry_run", false);
        const int mode = declare_parameter<int>("command_mode", 1);
        if (mode < 0 || mode > 2) {
            throw std::runtime_error("command_mode must be 0, 1 or 2");
        }
        command_mode_ = static_cast<std::uint8_t>(mode);

        auto image_qos = rclcpp::SensorDataQoS().keep_last(1);
        image_sub_ = create_subscription<Image>(
            "/camera/image_raw", image_qos,
            std::bind(&LampAimNode::onImage, this, std::placeholders::_1));
        info_sub_ = create_subscription<CameraInfo>(
            "/camera/camera_info", image_qos,
            std::bind(&LampAimNode::onCameraInfo, this, std::placeholders::_1));
        gimbal_sub_ = create_subscription<GimbalToVision>(
            "/gimbal_to_vision", 10,
            std::bind(&LampAimNode::onGimbal, this, std::placeholders::_1));
        command_pub_ = create_publisher<VisionToGimbal>("/vision_to_gimbal", 10);
        timer_ = create_wall_timer(
            std::chrono::milliseconds(50),
            std::bind(&LampAimNode::onTimer, this));

        RCLCPP_INFO(get_logger(),
                    "lamp_aim started: command_mode=%u dry_run=%s. "
                    "Waiting for /camera/image_raw, /camera/camera_info and /gimbal_to_vision.",
                    unsigned(command_mode_), dry_run_ ? "true" : "false");
    }

private:
    void onCameraInfo(const CameraInfo::SharedPtr msg) {
        if (msg->k.size() != 9 || msg->d.size() > 100) {
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                                 "Ignoring invalid camera_info");
            return;
        }

        cv::Mat K(3, 3, CV_64F);
        for (int r = 0; r < 3; ++r) {
            for (int c = 0; c < 3; ++c) {
                K.at<double>(r, c) = msg->k[3 * r + c];
            }
        }
        cv::Mat D(1, static_cast<int>(msg->d.size()), CV_64F);
        for (std::size_t i = 0; i < msg->d.size(); ++i) {
            D.at<double>(0, static_cast<int>(i)) = msg->d[i];
        }

        std::lock_guard<std::mutex> lock(mutex_);
        camera_k_ = K;
        camera_d_ = D;
        have_camera_info_ = true;
    }

    void onGimbal(const GimbalToVision::SharedPtr msg) {
        std::lock_guard<std::mutex> lock(mutex_);
        gimbal_yaw_ = msg->yaw;
        gimbal_pitch_ = msg->pitch;
        if (msg->bullet_speed > 0.0 && std::isfinite(msg->bullet_speed)) {
            bullet_speed_ = msg->bullet_speed;
        }
        have_gimbal_ = true;
    }

    void invalidateTarget() {
        std::lock_guard<std::mutex> lock(mutex_);
        target_valid_ = false;
    }

    void onImage(const Image::SharedPtr msg) {
        cv::Mat bgr;
        try {
            bgr = toBGR(*msg);
        } catch (const std::exception& e) {
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                                 "Image conversion failed: %s", e.what());
            invalidateTarget();
            return;
        }
        if (bgr.empty()) {
            invalidateTarget();
            return;
        }

        const lamp::Frame frame{
            bgr.data, bgr.cols, bgr.rows, static_cast<std::size_t>(bgr.step[0])};
        const auto boards = lamp::detect(frame);

        // 只选择四灯待激活靶；如果同时出现多块，取图像中最大的一块。
        const lamp::Board* pending = nullptr;
        for (const auto& board : boards) {
            if (board.count != 4 || board.lights.size() != 4) continue;
            if (pending == nullptr || board.radius > pending->radius) pending = &board;
        }
        if (pending == nullptr) {
            invalidateTarget();
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                                 "No pending (4-light) target in current image");
            return;
        }

        cv::Mat K, D;
        double current_yaw = 0.0;
        double current_pitch = 0.0;
        double current_bullet_speed = default_bullet_speed_;
        {
            std::lock_guard<std::mutex> lock(mutex_);
            if (!have_camera_info_ || !have_gimbal_) {
                target_valid_ = false;
                return;
            }
            K = camera_k_.clone();
            D = camera_d_.clone();
            current_yaw = gimbal_yaw_;
            current_pitch = gimbal_pitch_;
            current_bullet_speed = bullet_speed_;
        }

        // 四个灯心按围绕中心的极角排序，作为 PnP 的图像点。
        std::vector<cv::Point2f> image_points;
        image_points.reserve(4);
        double cx = 0.0, cy = 0.0;
        for (const auto& light : pending->lights) {
            image_points.emplace_back(static_cast<float>(light.x), static_cast<float>(light.y));
            cx += light.x;
            cy += light.y;
        }
        cx /= 4.0;
        cy /= 4.0;
        std::sort(image_points.begin(), image_points.end(),
                  [cx, cy](const cv::Point2f& a, const cv::Point2f& b) {
                      return std::atan2(a.y - cy, a.x - cx) <
                             std::atan2(b.y - cy, b.x - cx);
                  });

        // 能量机关靶板四个灯心构成正方形。以下坐标从 energy_rune/model.sdf 量得：
        // 灯心到靶心约 0.0475 m。物坐标系原点放在靶心，z=0 为灯心平面。
        const double r = target_light_radius_;
        const std::vector<cv::Point3f> object_points = {
            {static_cast<float>(r), 0.0f, 0.0f},
            {0.0f, static_cast<float>(r), 0.0f},
            {-static_cast<float>(r), 0.0f, 0.0f},
            {0.0f, -static_cast<float>(r), 0.0f}};

        cv::Mat rvec, tvec;
        if (!cv::solvePnP(object_points, image_points, K, D, rvec, tvec,
                          false, cv::SOLVEPNP_IPPE)) {
            invalidateTarget();
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                                 "solvePnP failed");
            return;
        }

        if (tvec.at<double>(2) <= 0.0) {
            invalidateTarget();
            return;
        }

        std::vector<cv::Point2f> projected;
        cv::projectPoints(object_points, rvec, tvec, K, D, projected);
        double reprojection = 0.0;
        for (std::size_t i = 0; i < image_points.size(); ++i) {
            reprojection += std::hypot(projected[i].x - image_points[i].x,
                                       projected[i].y - image_points[i].y);
        }
        reprojection /= static_cast<double>(image_points.size());
        if (!std::isfinite(reprojection) || reprojection > max_reprojection_error_) {
            invalidateTarget();
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                                 "Rejected PnP result: reprojection=%.2f px",
                                 reprojection);
            return;
        }

        // PnP 得到的是相机坐标系下的靶心位置：
        // x 向右、y 向下、z 向前。相机光轴与枪管同向，相机相对 pitch_link
        // 的安装位置为前 0.036 m、上 0.075 m（见 launcher/model.sdf）。
        // 先把靶心方向转换到 pitch_link 坐标：x 向右、y 向前、z 向上。
        const double tx = tvec.at<double>(0);
        const double ty = tvec.at<double>(1);
        const double tz = tvec.at<double>(2);
        const cv::Vec3d p_pitch(
            tx,
            camera_offset_forward_ + tz,
            camera_offset_up_ - ty);

        // pitch_link 的原点在俯仰关节处，枪口相对它向前 0.095 m。
        // 弹道补偿必须从炮口出发，所以把目标向量平移到炮口。
        const cv::Vec3d p_from_muzzle(
            p_pitch[0],
            p_pitch[1] - muzzle_offset_forward_,
            p_pitch[2]);

        // 当前 pitch_link 相对 yaw_link 的俯仰为 current_pitch。
        // 将炮口到目标的向量转到 yaw_link 坐标，求绝对 yaw 和弹道 pitch。
        const double cp = std::cos(current_pitch);
        const double sp = std::sin(current_pitch);
        const cv::Vec3d p_yaw(
            p_from_muzzle[0],
            cp * p_from_muzzle[1] - sp * p_from_muzzle[2],
            sp * p_from_muzzle[1] + cp * p_from_muzzle[2]);

        const double horizontal = std::hypot(p_yaw[0], p_yaw[1]);
        const double line_of_sight_pitch = std::atan2(p_yaw[2], horizontal);
        double goal_yaw = current_yaw + std::atan2(-p_yaw[0], p_yaw[1]);
        double goal_pitch = lamp::solveBallisticPitch(
            horizontal, p_yaw[2], current_bullet_speed, gravity_,
            pitch_min_, pitch_max_);

        const double clamped_yaw = std::clamp(goal_yaw, -yaw_limit_, yaw_limit_);
        const double clamped_pitch = std::clamp(goal_pitch, pitch_min_, pitch_max_);
        if (clamped_yaw != goal_yaw || clamped_pitch != goal_pitch) {
            RCLCPP_WARN_THROTTLE(
                get_logger(), *get_clock(), 2000,
                "Target outside gimbal limits: yaw %.3f -> %.3f, pitch %.3f -> %.3f",
                goal_yaw, clamped_yaw, goal_pitch, clamped_pitch);
        }

        {
            std::lock_guard<std::mutex> lock(mutex_);
            goal_yaw_ = clamped_yaw;
            goal_pitch_ = clamped_pitch;
            target_valid_ = true;
            target_time_ = Clock::now();
        }

        RCLCPP_INFO_THROTTLE(
            get_logger(), *get_clock(), 1000,
            "Pending target: t_cam=(%.3f, %.3f, %.3f) m, rvec=(%.3f, %.3f, %.3f), "
            "reproj=%.2f px; yaw %.3f -> %.3f, pitch %.3f -> %.3f "
            "(LOS %.3f, ballistic %.3f, v=%.2f m/s)",
            tx, ty, tz,
            rvec.at<double>(0), rvec.at<double>(1), rvec.at<double>(2),
            reprojection, current_yaw, clamped_yaw, current_pitch, clamped_pitch,
            line_of_sight_pitch, goal_pitch, current_bullet_speed);
    }

    void onTimer() {
        bool valid = false;
        double yaw = 0.0;
        double pitch = 0.0;
        {
            std::lock_guard<std::mutex> lock(mutex_);
            valid = target_valid_ &&
                    (Clock::now() - target_time_ <
                     std::chrono::duration<double>(target_timeout_sec_));
            if (valid) {
                yaw = goal_yaw_;
                pitch = goal_pitch_;
            }
        }

        if (dry_run_) return;

        if (valid) {
            publishCommand(command_mode_, yaw, pitch);
            sent_control_ = true;
        } else if (search_enabled_ && command_mode_ != 0) {
            // 看不到待激活靶时，回到能覆盖整圈靶的中央视角。
            // 这里只发 mode=1，不开火，避免无意射击。
            publishCommand(1, search_yaw_, search_pitch_);
            sent_control_ = true;
        } else if (sent_control_) {
            // 搜索关闭时才回空闲。
            publishCommand(0, 0.0, 0.0);
            sent_control_ = false;
        }
    }

    void publishCommand(std::uint8_t mode, double yaw, double pitch) {
        VisionToGimbal msg;
        msg.mode = mode;
        msg.yaw = yaw;
        msg.yaw_vel = 0.0;
        msg.yaw_acc = 0.0;
        msg.pitch = pitch;
        msg.pitch_vel = 0.0;
        msg.pitch_acc = 0.0;
        command_pub_->publish(msg);
    }

    double target_light_radius_{0.0475};
    double camera_offset_forward_{0.036};
    double camera_offset_up_{0.075};
    double muzzle_offset_forward_{0.095};
    double default_bullet_speed_{12.0};
    double gravity_{9.81};
    bool search_enabled_{true};
    double search_yaw_{0.0};
    double search_pitch_{0.22};
    double max_reprojection_error_{5.0};
    double target_timeout_sec_{2.0};
    double yaw_limit_{1.5707963267948966};
    double pitch_min_{-0.17453292519943295};
    double pitch_max_{0.7853981633974483};
    bool dry_run_{false};
    std::uint8_t command_mode_{1};

    std::mutex mutex_;
    cv::Mat camera_k_;
    cv::Mat camera_d_;
    bool have_camera_info_{false};
    bool have_gimbal_{false};
    double gimbal_yaw_{0.0};
    double gimbal_pitch_{0.0};
    double bullet_speed_{12.0};
    double goal_yaw_{0.0};
    double goal_pitch_{0.0};
    bool target_valid_{false};
    Clock::time_point target_time_{};

    bool sent_control_{false};

    rclcpp::Subscription<Image>::SharedPtr image_sub_;
    rclcpp::Subscription<CameraInfo>::SharedPtr info_sub_;
    rclcpp::Subscription<GimbalToVision>::SharedPtr gimbal_sub_;
    rclcpp::Publisher<VisionToGimbal>::SharedPtr command_pub_;
    rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    auto node = std::make_shared<LampAimNode>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
