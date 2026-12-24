
#include <algorithm>
#include <limits>
#include "our_gl.h"
#include <vector>

mat<4, 4> ModelView, Viewport, Perspective; // "OpenGL" state matrices
std::vector<double> zbuffer;               // depth buffer
void lookat(const Vec3f eye, const Vec3f center, const Vec3f up) {//这里只有单个模型 所以只需要进行一个数学公式的变换就行
    Vec3f n = normalized(eye - center); // 相机Z轴（从目标指向相机）
    Vec3f l = normalized(cross(up, n)); // 相机X轴（右方向）
    Vec3f m = normalized(cross(n, l));  // 相机Y轴（正交上方向）
    ModelView = mat<4, 4>{ {{l.x, l.y, l.z, 0}, {m.x, m.y, m.z, 0}, {n.x, n.y, n.z, 0}, {0, 0, 0, 1}} } *
        mat<4, 4>{ {{1, 0, 0, -center.x}, { 0, 1, 0, -center.y }, { 0, 0, 1, -center.z }, { 0, 0, 0, 1 }} };
}
void perspective(const double f) {//到二维平面的透视
    Perspective = { {{1,0,0,0}, {0,1,0,0}, {0,0,1,0}, {0,0, -1 / f,1}} };
}

void viewport(const int x, const int y, const int w, const int h) {//将坐标移变换到屏幕中心
    Viewport = { {{w / 2., 0, 0, x + w / 2.}, {0, h / 2., 0, y + h / 2.}, {0,0,1,0}, {0,0,0,1}} };
}
void init_zbuffer(const int width, const int height) {
    zbuffer = std::vector(width * height, -std::numeric_limits<double>::infinity());
}
void rasterize(const Triangle& clip, const IShader& shader, TGAImage& framebuffer) {
    Vec4f ndc[3] = { clip[0] / clip[0].w, clip[1] / clip[1].w, clip[2] / clip[2].w };         // 透视除法 -> NDC坐标
    // 视口变换 -> 屏幕坐标
    Vec2f screen[3] = { (Viewport * ndc[0]).xy(), (Viewport * ndc[1]).xy(), (Viewport * ndc[2]).xy() };

    mat<3, 3> ABC = { {{screen[0].x, screen[0].y, 1.}, {screen[1].x, screen[1].y, 1.}, {screen[2].x, screen[2].y, 1.}} };
    if (ABC.det() < 1) return; // 背面剔除 + 丢弃面积小于1像素的退化三角形

    auto [bbminx, bbmaxx] = std::minmax({ screen[0].x, screen[1].x, screen[2].x }); // 三角形包围盒
    auto [bbminy, bbmaxy] = std::minmax({ screen[0].y, screen[1].y, screen[2].y });
    mat<3, 3> ABC_inv_t = ABC.invert_transpose(); // 预先计算逆转置矩阵用于求重心坐标

#pragma omp parallel for
    for (int x = std::max<int>(static_cast<int>(bbminx), 0); x <= std::min<int>(static_cast<int>(bbmaxx), framebuffer.get_width() - 1); x++) {
        for (int y = std::max<int>(static_cast<int>(bbminy), 0); y <= std::min<int>(static_cast<int>(bbmaxy), framebuffer.get_height() - 1); y++) {
            Vec3f bc = ABC_inv_t * Vec3f(static_cast<float>(x), static_cast<float>(y), 1.f); // 计算当前像素相对于三角形的屏幕空间重心坐标
            if (bc.x < 0 || bc.y < 0 || bc.z < 0) continue; // 重心坐标为负 => 像素在三角形外部
            double z = bc * Vec3f(ndc[0].z, ndc[1].z, ndc[2].z); // 用屏幕重心坐标插值NDC深度
            if (z <= zbuffer[x + y * framebuffer.get_width()]) continue; // 深度测试，被遮挡就跳过
            // 透视校正重心坐标：消除大面积底板（floor）在透视投影下的纹理与阴影对角线扭曲
            Vec3f bc_clip(bc.x / clip[0].w, bc.y / clip[1].w, bc.z / clip[2].w);
            bc_clip = bc_clip * (1.f / (bc_clip.x + bc_clip.y + bc_clip.z));
            auto [discard, color] = shader.fragment(x,y,bc_clip);//逐像素进行着色
            if (discard) continue;                                 // fragment shader can discard current fragment
            //zbuffer[x + y * framebuffer.width()] = z;                  // update the z-buffer
            //framebuffer.set(x, y, color);
            zbuffer[x + y * framebuffer.get_width()] = z;
            framebuffer.set(x, y, color);
        }
    }
}