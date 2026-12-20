// 机甲杯算法组练习。订阅仿真相机，按 S 保存原图和带标注的结果。
#include <opencv2/core.hpp>
#include <opencv2/highgui.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <chrono>
#include <filesystem>
#include <iostream>
#include <memory>
#include <stdexcept>
#include <string>
#include <utility>
#include "overlay.hpp"

using Image=sensor_msgs::msg::Image;
using Clock=std::chrono::steady_clock;

// ROS 图片可能按照 RGB 或 BGR 排列。统一转换成 OpenCV 常用的 BGR 三通道。
cv::Mat toBGR(const Image& m) {
    const auto& enc=m.encoding;
    const bool alpha=enc=="rgba8" || enc=="bgra8";
    if (!alpha && enc!="rgb8" && enc!="bgr8")
        throw std::runtime_error("Unsupported image encoding: "+enc);
    if (!m.width || !m.height || m.step<m.width*(alpha?4u:3u) ||
        m.data.size()<static_cast<std::size_t>(m.step)*m.height)
        throw std::runtime_error("Incomplete image message");
    cv::Mat input(int(m.height),int(m.width),alpha?CV_8UC4:CV_8UC3,
                  const_cast<unsigned char*>(m.data.data()),m.step);
    if (enc=="bgr8") return input.clone();
    cv::Mat bgr;
    cv::cvtColor(input,bgr,enc=="rgb8" ? cv::COLOR_RGB2BGR :
                          enc=="rgba8" ? cv::COLOR_RGBA2BGR : cv::COLOR_BGRA2BGR);
    return bgr;
}

void savePair(const cv::Mat& input,const cv::Mat& output,const std::string& source) {
    namespace fs=std::filesystem;
    const auto time=std::chrono::system_clock::now().time_since_epoch();
    auto id=std::chrono::duration_cast<std::chrono::milliseconds>(time).count();
    const auto dir=fs::path("shots")/(source+"_"+std::to_string(id));
    if (!fs::create_directories(dir)) throw std::runtime_error("Output directory already exists");
    if (!cv::imwrite((dir/"raw.png").string(),input) ||
        !cv::imwrite((dir/"result.png").string(),output))
        throw std::runtime_error("Could not save both PNG files");
    std::cout<<"Saved raw.png + result.png in "<<fs::absolute(dir)<<std::endl;
}

int main(int argc,char** argv) {
    rclcpp::init(argc,argv);
    int status=0;
    try {
        auto node=std::make_shared<rclcpp::Node>("robomini_lamp_viewer");
        Image::ConstSharedPtr latest;
        auto qos=rclcpp::SensorDataQoS();
        qos.keep_last(1);
        auto sub=node->create_subscription<Image>("/camera/image_raw",qos,
            [&](Image::ConstSharedPtr msg){ latest=std::move(msg); });
        rclcpp::executors::SingleThreadedExecutor executor;
        executor.add_node(node);

        const std::string win="RoboMini Lamp   |   S save   0 live   1/2 examples   Esc exit";
        cv::namedWindow(win,cv::WINDOW_NORMAL | cv::WINDOW_KEEPRATIO);
        cv::resizeWindow(win,960,540);
        std::cout<<"Listening to /camera/image_raw. Click the preview to use the keys.\n"
                 <<"S: save pair   0: live   1: screenshot   2: practice   Esc: quit"<<std::endl;

        cv::Mat original,marked;
        int mode=0;
        bool changed=true, waiting=false;
        auto last=Clock::now();
        std::string source="live";
        while (rclcpp::ok()) {
            executor.spin_some(std::chrono::milliseconds(6));
            bool fresh=false;
            if (mode==0 && latest) {
                original=toBGR(*latest);
                latest.reset();
                fresh=true;
                last=Clock::now();
            } else if (mode!=0 && changed) {
                const auto* path=mode==1 ? "examples/sim_pending.png" : "examples/lights_test.png";
                original=cv::imread(path);
                if (original.empty()) throw std::runtime_error(std::string("Cannot load ")+path);
                fresh=true;
            }
            if (fresh) {
                waiting=false;
                const lamp::Frame view{original.data,original.cols,original.rows,original.step[0]};
                const auto boards=lamp::detect(view);
                marked=original.clone();
                for (const auto& board:boards) drawBoard(marked,board);
                cv::Mat display=marked.clone();
                const auto title=mode==0 ? "LIVE" : mode==1 ? "SCREENSHOT" : "PRACTICE";
                const auto note=std::string(title)+"  |  "+std::to_string(boards.size())+" marked";
                cv::rectangle(display,{0,0},{185,21},cv::Scalar(43,32,21),cv::FILLED);
                cv::putText(display,note,{5,15},cv::FONT_HERSHEY_SIMPLEX,
                            0.45,cv::Scalar(248,248,248),1,cv::LINE_AA);
                cv::imshow(win,display);
            } else if (mode==0 && !waiting &&
                       (changed || Clock::now()-last>std::chrono::seconds(4))) {
                waiting=true;
                original.release(); marked.release();
                cv::Mat splash(360,640,CV_8UC3,cv::Scalar(43,32,21));
                cv::putText(splash,"Waiting for /camera/image_raw",{36,160},cv::FONT_HERSHEY_SIMPLEX,
                            0.88,cv::Scalar(255,255,255),2,cv::LINE_AA);
                cv::putText(splash,"Keep the simulator running. Press 1 or 2 to test examples.",
                            {36,205},cv::FONT_HERSHEY_SIMPLEX,0.55,cv::Scalar(170,220,230),1,cv::LINE_AA);
                cv::imshow(win,splash);
            }
            changed=false;
            int key=cv::waitKey(15);
            if (key==27 || cv::getWindowProperty(win,cv::WND_PROP_VISIBLE)==0) break;
            if (key>='0' && key<='2') {
                mode=key-'0';
                source=mode==0 ? "live" : mode==1 ? "screenshot" : "practice";
                changed=true; waiting=false;
                latest.reset();
            }
            if ((key=='s' || key=='S') && !original.empty() && !marked.empty()) {
                try { savePair(original,marked,source); }
                catch (const std::exception& e) { std::cerr<<"Save error: "<<e.what()<<std::endl; }
            }
        }
        cv::destroyAllWindows();
    } catch (const std::exception& e) {
        std::cerr<<"Viewer error: "<<e.what()<<std::endl; status=1;
    }
    rclcpp::shutdown();
    return status;
}
