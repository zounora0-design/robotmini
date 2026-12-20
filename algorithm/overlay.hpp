#pragma once
#include "lamp.hpp"
#include <algorithm>
#include <string>

// 只在图像副本上标注，便于对照相同一帧的原图和处理结果。
inline void drawBoard(cv::Mat& dst, const lamp::Board& b) {
    const int w=dst.cols, h=dst.rows;
    const int pen = w>=960 ? 3 : 2;
    const double scale=std::clamp(w/1650.0,0.43,0.92);
    const int thick = scale>0.64 ? 2 : 1;
    const cv::Scalar accent = b.count==4 ? cv::Scalar(70,226,155) : cv::Scalar(60,192,255);
    const std::string label=std::string(b.name())+" ("+std::to_string(b.count)+")";
    int base=0;
    const auto size=cv::getTextSize(label,cv::FONT_HERSHEY_SIMPLEX,scale,thick,&base);
    const int pad=pen+3, tw=size.width+2*pad, th=size.height+base+2*pad;
    const int left=b.x-b.radius, right=b.x+b.radius, top=b.y-b.radius, bottom=b.y+b.radius;
    int tx=right+pad, ty=b.y-th/2;
    if (tx+tw>w) {
        tx=std::clamp(b.x-tw/2,0,std::max(0,w-tw));
        ty=(top>=th+pad) ? top-th-pad : bottom+pad;
    }
    ty=std::clamp(ty,0,std::max(0,h-th));
    cv::rectangle(dst,{left,top},{right,bottom},cv::Scalar(32,29,21),pen+2,cv::LINE_AA);
    cv::rectangle(dst,{left,top},{right,bottom},accent,pen,cv::LINE_AA);
    cv::rectangle(dst,{tx,ty},{tx+tw,ty+th},cv::Scalar(43,32,21),cv::FILLED);
    cv::rectangle(dst,{tx,ty},{tx+pen,ty+th},accent,cv::FILLED);
    cv::putText(dst,label,{tx+pad+1,ty+pad+size.height},cv::FONT_HERSHEY_SIMPLEX,
                scale,cv::Scalar(250,250,250),thick,cv::LINE_AA);
}
