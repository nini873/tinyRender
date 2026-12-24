#include "tgaimage.h"
#include "geometry.h"

void lookat(const Vec3f eye, const Vec3f center, const Vec3f up);//模型和视角变换
void perspective(const double f);//简单的透视变换
void viewport(const int x, const int y, const int w, const int h);//视口变换
void init_zbuffer(const int width, const int height);//初始化深度值

struct IShader {//虚类
    virtual std::pair<bool, TGAColor> fragment(const int x, const int y, const Vec3f bar) const = 0;//纯虚函数 用来实现子类的堕胎
};

typedef Vec4f Triangle[3]; //用来储存三角形的三个顶点
void rasterize(const Triangle& clip, const IShader& shader, TGAImage& framebuffer);

