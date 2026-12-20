#pragma once
// 输入为 BGR 画面，只使用图像像素，不读取仿真状态或设置固定的灯板坐标。
#include <algorithm>
#include <cmath>
#include <cstddef>
#include <vector>

namespace lamp {
struct Frame {
    const unsigned char* data;
    int w, h;
    std::size_t step;
    const unsigned char* pixel(int x, int y) const { return data + y * step + x * 3; }
};
struct Light {
    double x, y;
    int area, color;
};
struct Board {
    int x, y, radius, count, color;
    std::vector<Light> lights;
    const char* name() const { return count == 4 ? "Pending" : "Activated"; }
};

// 1. 蓝灯在仿真中偏青。用通道差判断颜色，允许绿色值高于早期练习图。
inline int colorOf(const unsigned char* p) {
    const int b = p[0], g = p[1], r = p[2];
    if (b >= 125 && b - r >= 65 && b + 6 >= g) return 1;
    if (r >= 135 && r - b >= 65 && r - g >= 25) return 2;
    return 0;
}

// 2. 在八邻域内合并连续同色像素。排除地面长线、极小噪声和截断的色块。
inline std::vector<Light> findLights(const Frame& f) {
    const int w = f.w, h = f.h;
    std::vector<unsigned char> mask(w*h);
    for (int y = 0; y < h; ++y)
        for (int x = 0; x < w; ++x)
            mask[y*w+x] = static_cast<unsigned char>(colorOf(f.pixel(x, y)));

    std::vector<Light> result;
    std::vector<int> q;
    for (int i = 0; i < w*h; ++i) {
        const int color = mask[i];
        if (!color) continue;
        int x0=w, y0=h, x1=0, y1=0;
        double sx=0, sy=0;
        q.clear(); q.push_back(i); mask[i]=0;
        for (std::size_t k=0; k<q.size(); ++k) {
            const int x=q[k]%w, y=q[k]/w;
            x0=std::min(x0,x); x1=std::max(x1,x);
            y0=std::min(y0,y); y1=std::max(y1,y);
            sx+=x; sy+=y;
            for (int yy=std::max(0,y-1); yy<=std::min(h-1,y+1); ++yy)
                for (int xx=std::max(0,x-1); xx<=std::min(w-1,x+1); ++xx) {
                    const int j=yy*w+xx;
                    if (mask[j]==color) { mask[j]=0; q.push_back(j); }
                }
        }
        const int n=static_cast<int>(q.size()), bw=x1-x0+1, bh=y1-y0+1;
        if (x0==0 || y0==0 || x1==w-1 || y1==h-1) continue;
        if (n<std::max(5,w*h/120000) || n>w*h/55 || n*4<bw*bh) continue;
        if (std::max(bw,bh)>5*std::min(bw,bh)) continue;
        result.push_back({sx/n,sy/n,n,color});
    }
    return result;
}

// 3. 以相对灯条的中点为候选中心。在外围采样一圈，验证灯条位于深色板内。
inline bool darkPlate(const Frame& f, double x, double y, double d) {
    if (x-1.11*d<0 || y-1.11*d<0 || x+1.11*d>=f.w || y+1.11*d>=f.h) return false;
    auto dark = [&](double u, double v) {
        const auto* p = f.pixel(static_cast<int>(std::lround(u)),static_cast<int>(std::lround(v)));
        return 3*p[2]+6*p[1]+p[0] < 950;
    };
    if (!dark(x,y)) return false;
    int inside=0, outside=0;
    for (int k=0; k<24; ++k) {
        const double angle=6.283185307179586*k/24.0;
        double dx=d*std::cos(angle), dy=d*std::sin(angle);
        if (dark(x+0.81*dx,y+0.81*dy)) ++inside;
        double u=x+1.27*dx, v=y+1.27*dy;
        if (u>=0 && v>=0 && u<f.w-1 && v<f.h-1 && !dark(u,v)) ++outside;
    }
    return inside>=17 && outside>=9;
}

// 4. 不假定十字朝向。以某对灯为轴，在其垂线两端寻找另外两条灯。
// 只接受完整、对称、同色的两条或四条。缺一条、几何不符或裁切时不报结果。
inline std::vector<Board> detect(const Frame& f) {
    const auto lights=findLights(f);
    std::vector<Board> out;
    for (std::size_t i=0; i<lights.size(); ++i) {
        const auto& a=lights[i];
        for (std::size_t j=i+1; j<lights.size(); ++j) {
            const auto& b=lights[j];
            if (a.color!=b.color || std::max(a.area,b.area)>2.5*std::min(a.area,b.area)) continue;
            const double dx=b.x-a.x, dy=b.y-a.y, d=std::hypot(dx,dy);
            if (d<7 || d>0.46*std::min(f.w,f.h)) continue;
            double fill=(a.area+b.area)/(2*d*d);
            if (fill<0.018 || fill>0.155) continue;
            const double x=(a.x+b.x)*0.5, y=(a.y+b.y)*0.5;
            if (!darkPlate(f,x,y,d)) continue;
            int plus=0, minus=0;
            bool unclear=false;
           std::vector<Light> extra;
            for (std::size_t k=0; k<lights.size(); ++k) {
                if (k==i || k==j) continue;
                const auto& c=lights[k];
                const double u=c.x-x, v=c.y-y;
                if (u*u+v*v>1.27*1.27*d*d || c.area<0.10*std::min(a.area,b.area)) continue;
                if (c.color!=a.color || c.area<0.32*std::min(a.area,b.area) ||
                    c.area>2.5*std::max(a.area,b.area)) { unclear=true; break; }
                if (std::hypot(u+dy*0.5,v-dx*0.5)<0.21*d) {
                    ++plus;
                    extra.push_back(c);
                } else if (std::hypot(u-dy*0.5,v+dx*0.5)<0.21*d) {
                    ++minus;
                    extra.push_back(c);
                } else {
                    unclear=true;
                    break;
                }
            }
            if (unclear || plus!=minus || plus>1) continue;
            const int count=2+plus+minus;
            std::vector<Light> members;
            members.push_back(a);
            members.push_back(b);
            members.insert(members.end(), extra.begin(), extra.end());
            bool duplicate=false;
            for (const auto& old: out)
                if (std::hypot(old.x-x,old.y-y)<0.60*d) duplicate=true;
            if (!duplicate) out.push_back({int(std::lround(x)),int(std::lround(y)),
                                           int(std::ceil(1.11*d)),count,a.color,members});
        }
    }
    return out;
}
} // namespace lamp
