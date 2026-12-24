#include <vector>
#include <cmath>
#include <limits>
#include <algorithm>
#include <tuple>
#include <string>
#include "our_gl.h"
#include "tgaimage.h"   //tga画图库
#include "model.h"      //模型类，主要实现模型的读取
#include "geometry.h"   //几何库，主要定义了Vec2和Vec3类型
#define M_PI 3.14159265358979323846  
using namespace std;
//定义颜色
const TGAColor white = TGAColor(255, 255, 255, 255);
const TGAColor red = TGAColor(255, 0, 0, 255);
Model* model = NULL;
//定义宽度高度（多方向AO需要循环采样64次，使用1000x1000兼顾高清与渲染速度）
const int width = 1000;
const int height = 1000;

extern mat<4, 4> ModelView, Viewport, Perspective; /* 全局MVP与视口变换矩阵 */
extern std::vector<double> zbuffer;

struct DepthShader:IShader
{
    const Model& model;
    DepthShader(const Model& m) : model(m) {}

    // 顶点阶段：只把顶点变到当前视角（光源视角）的裁剪空间
    virtual Vec4f vertex(const int face, const int vert) {
        return Perspective * ModelView * model.vert(face, vert);
    }

    // 片元阶段：our_gl.cpp 的 rasterize 内部已经自动帮你写全局 zbuffer 了
    virtual std::pair<bool, TGAColor> fragment(const int x,const int y,const Vec3f bar) const {
        return { false, white };
    }
};

/* 相机基准 G-Buffer 着色器：一次光栅化同步记录每个相机像素的世界坐标、世界法线以及是否为底板 */
struct GBufferShader : IShader
{
    const Model& model;
    bool is_floor_flag;
    Vec3f world_tri[3];
    Vec3f world_norm[3];
    std::vector<Vec3f>& out_pos;
    std::vector<Vec3f>& out_norm;
    std::vector<unsigned char>& out_is_floor;

    GBufferShader(const Model& m, bool is_floor,
                  std::vector<Vec3f>& pos_buf,
                  std::vector<Vec3f>& norm_buf,
                  std::vector<unsigned char>& floor_buf)
        : model(m), is_floor_flag(is_floor),
          out_pos(pos_buf), out_norm(norm_buf), out_is_floor(floor_buf) {}

    virtual Vec4f vertex(const int face, const int vert) {
        Vec4f v = model.vert(face, vert);
        world_tri[vert] = v.xyz();
        world_norm[vert] = normalized(model.normal(face, vert).xyz());
        return Perspective * ModelView * v;
    }

    virtual std::pair<bool, TGAColor> fragment(const int x, const int y, const Vec3f bar) const {
        int idx = x + y * width;
        out_pos[idx] = world_tri[0] * bar.x + world_tri[1] * bar.y + world_tri[2] * bar.z;
        out_norm[idx] = normalized(world_norm[0] * bar.x + world_norm[1] * bar.y + world_norm[2] * bar.z);
        out_is_floor[idx] = is_floor_flag ? 1 : 0;
        return { false, white };
    }
};
struct  PhongShader:IShader
{
    const Model &model;
    TGAColor color = {};
    Vec3f tri[3];
    //Vec3f l;//光线方向
    Vec3f normal[3];//用来存储每个顶点的法向量
    Vec4f l;                   /* 观察空间下的光线方向 (w=0) */
    Vec2f varying_uv[3];       /* 暂存三角形三个顶点的UV纹理坐标 */
    mat<4, 4> ModelView_inv_t; /* 预计算ModelView的逆转置矩阵，避免逐像素重复求逆 */
    mat<4, 4> M_shadow;        /* 预计算：从当前相机观察空间 -> 光源屏幕与深度空间的变换矩阵 */
    const std::vector<double>& shadowbuffer; /* 第一趟生成的光源深度缓冲引用 */
    const std::vector<double>& ao_buffer;

    PhongShader(const Vec3f light, const Model& m, const mat<4, 4>& m_light, const std::vector<double>& sb,const std::vector<double>& ao)
        : model(m), shadowbuffer(sb),ao_buffer(ao) {
        l = normalized(ModelView * Vec4f(light.x, light.y, light.z, 0.f)); // 光线变换到观察空间
        ModelView_inv_t = ModelView.invert_transpose();
        M_shadow = m_light * ModelView.invert(); // 预计算好相机空间到光源屏幕空间的矩阵
    }
    virtual Vec4f vertex(const int face, const int vert) {//对每一个顶点进行操作
       Vec4f n = model.normal(face, vert);//获取当前顶点的法向量 (Vec4f, w=0)
       normal[vert] = normalized((ModelView_inv_t * n).xyz());//变换到观察空间并存为Vec3f
       varying_uv[vert] = model.uv(face, vert);//获取当前顶点的Uv坐标
       Vec4f gl_Position = ModelView * model.vert(face, vert);
       tri[vert] = gl_Position.xyz(); // 保存观察空间下的三维顶点坐标，供fragment构建TBN使用
       return Perspective * gl_Position;
    }
    virtual std::pair<bool, TGAColor> fragment(const int x,const int y,const Vec3f bar)const { 
        TGAColor gl_FragColor = { 255, 255, 255, 255 };//自定义纯白的颜色固定值
        //Vec3f n = normalized(cross((tri[1] - tri[0]), (tri[2] - tri[1])));//逐个计算三角形面片的法线
        //当前的像素在相机视角下的三维坐标
        Vec3f p_eye = tri[0] * bar.x + tri[1] * bar.y + tri[2] * bar.z;
        Vec4f sb_p = M_shadow * Vec4f(p_eye.x, p_eye.y, p_eye.z, 1.f);//将视角转换到光源空间下的位置
        sb_p = sb_p / sb_p.w;
        // 1. 两条三维空间边 (Vec3f) 和两条 UV 边 (Vec2f)
        Vec3f e1 = tri[1] - tri[0];
        Vec3f e2 = tri[2] - tri[0];
        Vec2f duv1 = varying_uv[1] - varying_uv[0];
        Vec2f duv2 = varying_uv[2] - varying_uv[0];

        // 2. 构建 3x2 空间边矩阵 E（第0列是e1，第1列是e2）
        mat<3, 2> E = { {   {e1.x,e2.x},
                            {e1.y,e2.y},
                            {e1.z,e2.z},} };
        // 3. 构建 2x2 UV边矩阵 U（第0列是duv1，第1列是duv2）
        mat<2, 2> U = { {{duv1.x, duv2.x},
                         {duv1.y, duv2.y}} };
       
        // 4. 空间边矩阵 * UV边矩阵的逆 -> 得到 3x2 的 [T, B] 矩阵
        mat<3, 2> TB = E * U.invert();

        // 从第 0 列取出切向量 T，从第 1 列取出副切向量 B（注意 B 取负号抵消之前读取 vt 时的 1 - uv.y 翻转）
        Vec3f T = normalized(Vec3f(static_cast<float>(TB[0][0]), static_cast<float>(TB[1][0]), static_cast<float>(TB[2][0])));
        Vec3f B = normalized(Vec3f(static_cast<float>(-TB[0][1]), static_cast<float>(-TB[1][1]), static_cast<float>(-TB[2][1])));

        //来插值计算世界坐标下的顶点法向量
        Vec3f tn = normalized(normal[0] * bar.x + normal[1] * bar.y + normal[2] * bar.z); // 用重心坐标的三个分量分别加权三个顶点法线
        // （可选：施密特正交化，让 T 和插值法线 tn 严格垂直）
        T = normalized(T - tn * (T * tn));

        // 5. 把 T、B、tn 竖着作为 3 列，构建 4x4 的 TBN 切空间基矩阵
        mat<4, 4> TBN = { {{T.x, B.x, tn.x, 0},
                   {T.y, B.y, tn.y, 0},
                   {T.z, B.z, tn.z, 0},
                   {0,   0,   0,    1}} };

        Vec2f uv = varying_uv[0] * bar.x + varying_uv[1] * bar.y + varying_uv[2] * bar.z;
        //直接采样世界法线贴图的方法
        //Vec4f n = normalized(ModelView_inv_t * model.normal(uv));
        //采样切线空间法线贴图
        //然后使用TBN坐标基进行变换
        Vec4f n = normalized( TBN*model.normal(uv));
        gl_FragColor = model.diff(uv);
        Vec4f r = normalized(n * (n * l) * 2.f - l);                 // 反射光线方向
        double ambient = 0.6;//环境光反射率
        double diff = std::max(0.0, static_cast<double>(n * l));//漫反射反射率
        double spec = pow(max(static_cast<double>(r.z),0.0), 128)*model.spec(uv);//高光是反射向量点乘视线方向
        //一般规定v=(0.0.1)是视线方向   r*v=r.z;
        int sx = static_cast<int>(sb_p.x);
        int sy = static_cast<int>(sb_p.y);
        double shadow = 1.0;
        //double ao = ao_buffer[sx + sy * width];这里的sx,sy是光源视角 我们要使用相机视角来查ao值
        double ao = ao_buffer[x + y * width];
        if (sx >= 0 && sx < width && sy >= 0 && sy < height) {
            if (shadowbuffer[sx + sy * width] > sb_p.z + 0.03) {
                shadow = 0.1; // 处于阴影中，保留少量直射光或仅留环境光
            }
        }
        for (int channel : {0, 1, 2}) {
            gl_FragColor.raw[channel] = static_cast<unsigned char>(std::min(255.0,
                gl_FragColor.raw[channel] * (ambient*ao + 0.65 * diff * shadow) + 255.0 * spec*shadow
            ));
        }
        return { false, gl_FragColor };
    }
    
};
Vec3f rand_up_hemisphere() {//用来在上半球随机采一个方向向量作为光源方向
    while (true) {
        // 生成 [-1, 1] 之间的随机 x, y, z
        float x = (std::rand() / (float)RAND_MAX) * 2.f - 1.f;
        float y = (std::rand() / (float)RAND_MAX);// 直接只在 [0, 1] 采样，保证 y >= 0（上半球）
        float z = (std::rand() / (float)RAND_MAX) * 2.f - 1.f;
        float len2 = x * x + y * y + z * z;
        // 拒绝掉球外的点，同时保证 x*x+z*z 不为 0（避免和 up(0,1,0) 完全重合导致 lookat 叉乘为 0）
        if (len2 <= 1.f && (x * x + z * z) > 1e-4f) {
            return normalized(Vec3f(x, y, z));
        }
    }
}void render_depth_pass(const std::vector<Model*>& models, TGAImage& dummy) {//阴影题图采集函数
    for (Model* m : models) {
        DepthShader depth_shader(*m);
        for (int i = 0; i < m->nfaces(); i++) {
            Triangle clip = { depth_shader.vertex(i, 0),
                              depth_shader.vertex(i, 1),
                              depth_shader.vertex(i, 2) };
            rasterize(clip, depth_shader, dummy);
        }
    }
}
//ssao的实现思路是 对每个像素从多个方向出发 采集这个方向向前走被周围遮蔽的角度情况 
//然后对所有方向的遮蔽情况做归一化平均 用来作为这个像素点的ao值
//需要注意的点是
/* 辅助函数：从屏幕像素 (x, y) 出发，沿着二维单位方向 dir 往外走，找这一侧带符号的“最大仰角”（允许负仰角以抵消斜面倾角） */
double max_elevation_angle(const std::vector<double>& zbuf, int x, int y, Vec2f dir, bool& found) {
    double z0 = zbuf[x + y * width]; /* 当前像素自己的深度海拔 */
    double max_angle = -M_PI / 2.0;  /* 初始设为 -90°，允许记录下坡方向的负仰角 */
    found = false;

    /* 往外探测 30 个像素半径（步长每次走 1 像素） */
    for (float t = 1.f; t < 30.f; t += 1.f) {
        int nx = static_cast<int>(std::lround(x + dir.x * t));
        int ny = static_cast<int>(std::lround(y + dir.y * t));
        /* 越界保护 */
        if (nx < 0 || nx >= width || ny < 0 || ny >= height) break;
        if (nx == x && ny == y) continue;

        double zn = zbuf[nx + ny * width];
        if (zn == -std::numeric_limits<double>::infinity()) continue; /* 跳过处于背景的像素 */

        double dz = zn - z0; /* 邻居与当前像素的深度差（上坡 > 0，下坡 < 0） */
        /* 防黑边光晕 Halo：如果深度断层超过 0.15（前景手臂与远处背景/地板之间），不是同一局部表面，跳过 */
        if (std::abs(dz) > 0.15) continue;

        /* 用精确像素欧氏距离计算带符号仰角（弧度 -pi/2 ~ +pi/2）并更新最大仰角 */
        double dist = std::hypot(static_cast<double>(nx - x), static_cast<double>(ny - y));
        double angle = std::atan2(dz * width * 0.375, dist);
        max_angle = std::max(max_angle, angle);
        found = true;
    }
    return found ? max_angle : 0.0;
}

/* 主函数：纯靠一张 cam_zbuffer，按 4 对正反方向（180° 切面）抵消斜面倾角，直接算出 ao_buffer 和 ao.tga */
void compute_ssao(const std::vector<double>& cam_zbuffer, std::vector<double>& ao_buffer, TGAImage& ao_img) {
#pragma omp parallel for
    for (int x = 0; x < width; x++) {
        for (int y = 0; y < height; y++) {
            if (cam_zbuffer[x + y * width] == -std::numeric_limits<double>::infinity()) continue;

            double total = 0.0;
            /* 遍历半圈 4 个基准方向（0°, 45°, 90°, 135°），每次同时测 +dir 和 -dir 组成一个 180° 切面 */
            for (double a = 0; a < M_PI - 1e-4; a += M_PI / 4) {
                Vec2f dir(static_cast<float>(std::cos(a)), static_cast<float>(std::sin(a)));
                bool found1 = false, found2 = false;
                double a1 = max_elevation_angle(cam_zbuffer, x, y, dir, found1);
                double a2 = max_elevation_angle(cam_zbuffer, x, y, dir * -1.f, found2);

                /* 平坦斜面与光滑凸面上 a1 + a2 <= 0（倾角正负抵消）；只有两边往里夹的凹缝/接触角 a1 + a2 > 0 */
                double occ = 0.0;
                if (found1 && found2) {
                    occ = std::min(M_PI, std::max(0.0, (a1 + a2) - 0.08));
                }
                total += M_PI - occ; /* 每个切面满天空为 180° (M_PI)，减去实际凹陷遮挡角 */
            }

            /* 算出 4 个 180° 切面的平均可见比例 ao（范围 0.0 ~ 1.0） */
            double ao = total / (M_PI * 4.0);
            ao = std::pow(ao, 2.0);
            ao_buffer[x + y * width] = ao;
            unsigned char val = static_cast<unsigned char>(std::min(255.0, ao * 255.0));
            ao_img.set(x, y, TGAColor(val, 1));
        }
    }
}
/* 马利法则（Malley's Method）余弦重要性采样：在单位圆盘均匀撒点再投影到上半球，天然满足 p(w) = cos(theta)/pi
   这样积分里的 cos(theta) 与概率密度刚好约分抵消，每盏天光恢复均等的 1 票权重，彻底消除地板单盏重影方差放大 */
Vec3f rand_cosine_up_hemisphere() {
    while (true) {
        float x = (std::rand() / static_cast<float>(RAND_MAX)) * 2.f - 1.f;
        float z = (std::rand() / static_cast<float>(RAND_MAX)) * 2.f - 1.f;
        float r2 = x * x + z * z;
        if (r2 <= 1.f && r2 > 1e-4f) {
            float y = std::sqrt(1.f - r2);
            return Vec3f(x, y, z); /* 已经是模长为 1 的单位向量 */
        }
    }
}

/* 在底板表面 (y = -1.0, x/z in [-1, 1]) 随机生成一个虚拟点光源 VPL，模拟底板向上的漫反射 */
Vec3f rand_floor_vpl() {
    while (true) {
        float rx = (std::rand() / static_cast<float>(RAND_MAX)) * 1.9f - 0.95f;
        float rz = (std::rand() / static_cast<float>(RAND_MAX)) * 1.9f - 0.95f;
        /* 避开正中心奇点，防止与 up(0,1,0) 共线 */
        if (rx * rx + rz * rz > 1e-3f) {
            return Vec3f(rx, -0.99f, rz); /* 紧贴底板上表面 */
        }
    }
}

/* 底板 VPL 专用阴影深度渲染：只光栅化角色模型（跳过底板），并过滤点光源背后的近裁面三角形 */
void render_vpl_depth_pass(const std::vector<Model*>& models, const std::vector<bool>& model_is_floor, TGAImage& dummy) {
    for (size_t m_idx = 0; m_idx < models.size(); m_idx++) {
        if (model_is_floor[m_idx]) continue; /* 底板自身就是反光面，不参与阻挡底板发出的 VPL */
        DepthShader depth_shader(*models[m_idx]);
        for (int i = 0; i < models[m_idx]->nfaces(); i++) {
            Triangle clip = { depth_shader.vertex(i, 0),
                              depth_shader.vertex(i, 1),
                              depth_shader.vertex(i, 2) };
            if (clip[0].w <= 0.1f || clip[1].w <= 0.1f || clip[2].w <= 0.1f) continue;
            rasterize(clip, depth_shader, dummy);
        }
    }
}

/* 上半球天光（法线背面弃权） + 底板表面随机 VPL 点光源反光（不统计对底板自身的光） */
void compute_sky_vpl_ao(const std::vector<Model*>& models,
                        const std::vector<bool>& model_is_floor,
                        const std::vector<double>& cam_zbuffer,
                        const std::vector<Vec3f>& cam_world_pos,
                        const std::vector<Vec3f>& cam_world_norm,
                        const std::vector<unsigned char>& cam_is_floor,
                        const Vec3f center,
                        const Vec3f up,
                        TGAImage& dummy,
                        std::vector<double>& ao_buffer,
                        TGAImage& ao_img) {
    const int n_sky = 128;                 /* 128 盏余弦重要性采样上半球天光（单盏仅占 1/128 < 2/255 灰阶） */
    const int n_vpl = 32;                  /* 底板表面随机 VPL 点光源采样次数 */
    const double floor_reflectivity = 0.45;/* 底板假设漫反射率（控制地面反光强度） */

    std::vector<double> ao_num(width * height, 0.0); /* 有效受光累加分子 */
    std::vector<double> ao_den(width * height, 0.0); /* 法线正面半球有效权重分母 */

    std::srand(42);

    /* ---------- 1. 上半球余弦重要性采样天光：每盏有效灯均等 1 票，法线背面光源直接弃权 ---------- */
    for (int iter = 0; iter < n_sky; iter++) {
        Vec3f sky_dir = rand_cosine_up_hemisphere();
        lookat(center + sky_dir, center, up);
        Perspective = { {{1,0,0,0}, {0,1,0,0}, {0,0,1,0}, {0,0,0,1}} };
        viewport(width / 4, height / 4, width / 2, height / 2);
        init_zbuffer(width, height);

        render_depth_pass(models, dummy);
        mat<4, 4> M_sky = Viewport * Perspective * ModelView;

#pragma omp parallel for
        for (int x = 0; x < width; x++) {
            for (int y = 0; y < height; y++) {
                int idx = x + y * width;
                if (cam_zbuffer[idx] == -std::numeric_limits<double>::infinity()) continue;

                float ndotl = cam_world_norm[idx] * sky_dir;
                if (ndotl <= 0.05f) continue; /* 光源在像素法线背面：弃权（不加分子也不加分母） */

                /* 余弦重要性采样下，cos 权重已融入抽签概率中，每盏有效天光拥有严格均等的 1.0 权重 */
                ao_den[idx] += 1.0;

                /* 沿光线方向做微小三维偏移防自阴影噪点，再投影到天光阴影贴图 */
                Vec3f p_biased = cam_world_pos[idx] + sky_dir * 0.025f;
                Vec4f sb_p = M_sky * Vec4f(p_biased.x, p_biased.y, p_biased.z, 1.f);
                sb_p = sb_p / sb_p.w;
                int sx = static_cast<int>(sb_p.x);
                int sy = static_cast<int>(sb_p.y);
                if (sx >= 0 && sx < width && sy >= 0 && sy < height) {
                    if (zbuffer[sx + sy * width] <= sb_p.z + 0.01) {
                        ao_num[idx] += 1.0;
                    }
                }
            }
        }
    }

    /* ---------- 2. 底板表面随机 VPL 点光源：模拟地面漫反射，不对底板像素计分 ---------- */
    const Vec3f vpl_target(0.f, 0.05f, 0.f);
    const double sample_scale = static_cast<double>(n_sky) / static_cast<double>(n_vpl);
    for (int iter = 0; iter < n_vpl; iter++) {
        Vec3f vpl_pos = rand_floor_vpl();
        lookat(vpl_pos, vpl_target, up);
        double f_vpl = norm(vpl_pos - vpl_target);
        const double fov_scale = 0.45; /* 广角透视投影，覆盖近距离全身模型 */
        Perspective = { {{fov_scale, 0, 0, 0},
                         {0, fov_scale, 0, 0},
                         {0, 0, 1, 0},
                         {0, 0, -1.0 / f_vpl, 1}} };
        viewport(width / 8, height / 8, width * 3 / 4, height * 3 / 4);
        init_zbuffer(width, height);

        render_vpl_depth_pass(models, model_is_floor, dummy);
        mat<4, 4> M_vpl = Viewport * Perspective * ModelView;

#pragma omp parallel for
        for (int x = 0; x < width; x++) {
            for (int y = 0; y < height; y++) {
                int idx = x + y * width;
                if (cam_zbuffer[idx] == -std::numeric_limits<double>::infinity()) continue;
                if (cam_is_floor[idx]) continue; /* 底板表面光源不统计对底板自身的光 */

                Vec3f P = cam_world_pos[idx];
                Vec3f to_vpl = vpl_pos - P;
                float dist = norm(to_vpl);
                if (dist < 1e-3f) continue;

                Vec3f L_vpl = to_vpl * (1.f / dist); /* 从角色像素指向底板 VPL 的方向 */
                float cos_emit = -L_vpl.y;           /* 底板法线 (0,1,0) 向上发射的余弦权重 */
                if (cos_emit <= 0.02f) continue;

                float ndotl = cam_world_norm[idx] * L_vpl;
                if (ndotl <= 0.f) continue;          /* 背对这盏底板 VPL 的表面同样弃权 */

                double w = sample_scale * static_cast<double>(ndotl) * static_cast<double>(cos_emit);
                ao_den[idx] += w;

                Vec3f p_biased = P + L_vpl * 0.035f;
                Vec4f sb_p = M_vpl * Vec4f(p_biased.x, p_biased.y, p_biased.z, 1.f);
                if (sb_p.w <= 0.1f) continue;
                sb_p = sb_p / sb_p.w;
                int sx = static_cast<int>(sb_p.x);
                int sy = static_cast<int>(sb_p.y);
                if (sx >= 0 && sx < width && sy >= 0 && sy < height) {
                    if (zbuffer[sx + sy * width] <= sb_p.z + 0.008) {
                        /* 距离底板越近的部位（脚踝、小腿、尾巴下侧）收到的地面反光越明显 */
                        double atten = std::min(1.4, 1.0 / (0.4 + 0.35 * static_cast<double>(dist * dist)));
                        ao_num[idx] += w * (floor_reflectivity * atten);
                    }
                }
            }
        }
    }

    /* ---------- 3. 归一化导出 ao_buffer 与 ao.tga ---------- */
#pragma omp parallel for
    for (int x = 0; x < width; x++) {
        for (int y = 0; y < height; y++) {
            int idx = x + y * width;
            if (cam_zbuffer[idx] == -std::numeric_limits<double>::infinity()) continue;

            double min_den = cam_is_floor[idx] ? 1e-6 : (0.35 * static_cast<double>(n_sky));
            double ao = std::min(1.0, ao_num[idx] / std::max(ao_den[idx], min_den));
            ao_buffer[idx] = ao;
            unsigned char val = static_cast<unsigned char>(std::min(255.0, ao * 255.0));
            ao_img.set(x, y, TGAColor(val, 1));
        }
    }
}

int main(int argc, char** argv) {
    // 支持同时加载多个模型（角色模型 + 底板 floor.obj），并标记底板模型
    std::vector<Model*> models;
    std::vector<bool> model_is_floor;
    if (argc >= 2) {
        for (int m = 1; m < argc; m++) {
            models.push_back(new Model(argv[m]));
            model_is_floor.push_back(std::string(argv[m]).find("floor") != std::string::npos);
        }
    }
    else {
        models.push_back(new Model("obj/diablo3_pose.obj"));
        model_is_floor.push_back(false);
        models.push_back(new Model("obj/floor.obj"));
        model_is_floor.push_back(true);
    }

    const Vec3f eye(-1.1f, 0.9f, 2.7f); // 稍微抬高并拉远相机，完整拍到整块底板与投射阴影
    const Vec3f center(0.f, -0.2f, 0.f); // 相机注视点略微下移使角色与整块底板完整居中
    const Vec3f up(0, 1, 0);     // 相机上方向
    const Vec3f light(1, 1, 1);   // 光源位置（也是平行光方向）
    //==============我们进行AO的原理是对阴影贴图的多次平均，算出被挡住的像素的概率情况，所以不需要进行光栅化====
    
    TGAImage dummy(width, height, TGAImage::RGB); // 供所有深度 Pass 共用的临时画布

    // ================= [阶段 A]：先录 1 次真相机视角的基准深度与 G-Buffer（世界坐标、法线、底板标记） =================
    lookat(eye, center, up);
    perspective(norm(eye - center));
    viewport(width / 8, height / 8, width * 3 / 4, height * 3 / 4);
    init_zbuffer(width, height);

    std::vector<Vec3f> cam_world_pos(width * height, Vec3f(0.f, 0.f, 0.f));
    std::vector<Vec3f> cam_world_norm(width * height, Vec3f(0.f, 1.f, 0.f));
    std::vector<unsigned char> cam_is_floor(width * height, 0);
    for (size_t m_idx = 0; m_idx < models.size(); m_idx++) {
        GBufferShader gbuf_shader(*models[m_idx], model_is_floor[m_idx], cam_world_pos, cam_world_norm, cam_is_floor);
        for (int i = 0; i < models[m_idx]->nfaces(); i++) {
            Triangle clip = { gbuf_shader.vertex(i, 0),
                              gbuf_shader.vertex(i, 1),
                              gbuf_shader.vertex(i, 2) };
            rasterize(clip, gbuf_shader, dummy);
        }
    }
    std::vector<double> cam_zbuffer = zbuffer; // 锁死相机每个像素的深度

//传统ao的多个随机光源的阴影贴图 然后对所有随机情况做平均，算出平均ao值
//    // ================= [阶段 B]：循环 N 个随机方向跑阴影贴图，累加求平均 AO =================
//    const int nrenders = 128; // 先用 32 或 64 测试
//    std::vector<double> ao_total(width * height, 0.0); // 累加每个相机像素“没被挡住”的次数
//    //最后除以渲染次数 没被挡住次数越多 这里越亮 值越大 最后作为光照系数就能正确模拟明暗
//
//    for (int iter = 0; iter < nrenders; iter++) {
//        // 1. 架设这一轮的随机平行光源（用 center + rand_dir 保证视线方向严格等于 rand_dir）
//        Vec3f rand_dir = rand_up_hemisphere();
//        lookat(center + rand_dir, center, up);
//        Perspective = { {{1,0,0,0}, {0,1,0,0}, {0,0,1,0}, {0,0,0,1}} };
//        // 小技巧：随机光视口稍微缩到 1/2，保证底板四个角从任何斜角旋转都不会超出 [0, width) 边界
//        viewport(width / 4, height / 4, width / 2, height / 2);
//        init_zbuffer(width, height);
//
//        // 2. 跑一遍深度，此时全局 zbuffer 就是当前随机光源的 shadowbuffer
//        render_depth_pass(models, dummy);
//
//        // 3. 算出：相机屏幕像素 -> 当前随机光源屏幕像素 的一步跳转矩阵
//        mat<4, 4> M_cam_to_light = (Viewport * Perspective * ModelView) * M_cam_inv;
//
//        // 4. 遍历相机屏幕所有像素，检查当前随机方向的光能不能照到它
//#pragma omp parallel for
//        for (int x = 0; x < width; x++) {
//            for (int y = 0; y < height; y++) {
//                double cam_z = cam_zbuffer[x + y * width];//按照相机视角 得到当前像素的深度值
//                if (cam_z == -std::numeric_limits<double>::infinity()) continue; // 跳过相机视角下的背景部分的像素
//
//                Vec4f sb_p = M_cam_to_light * Vec4f(static_cast<float>(x), static_cast<float>(y), static_cast<float>(cam_z), 1.f);
//                sb_p = sb_p / sb_p.w;
//                int sx = static_cast<int>(sb_p.x);
//                int sy = static_cast<int>(sb_p.y);
//                if (sx >= 0 && sx < width && sy >= 0 && sy < height) {
//                    if (zbuffer[sx + sy * width] <= sb_p.z + 0.03) {//用当前光源射出射线的深度值和相机视角的射线深度进行比较
//                        ao_total[x + y * width] += 1.0;
//                    }
//                }
//            }
//        }
//    }
    std::vector<double> ao_buffer(width * height, 1.0);
    // 5. 对累加的可见次数除以采样总次数 nrenders 取平均，导出纯白模环境光遮蔽图 ao.tga
    TGAImage ao_img(width, height, TGAImage::GRAYSCALE);
    //for (int x = 0; x < width; x++) {
    //    for (int y = 0; y < height; y++) {
    //        if (cam_zbuffer[x + y * width] == -std::numeric_limits<double>::infinity()) continue;
    //        double ao = ao_total[x + y * width] / static_cast<double>(nrenders); // [0.0, 1.0] 平均可见度
    //        ao_buffer[x + y * width] = ao;
    //        unsigned char val = static_cast<unsigned char>(std::min(255.0, ao * 255.0));
    //        ao_img.set(x, y, TGAColor(val, 1));
    //    }
    //}
    /* compute_ssao(cam_zbuffer, ao_buffer, ao_img); */
    compute_sky_vpl_ao(models, model_is_floor, cam_zbuffer, cam_world_pos, cam_world_norm, cam_is_floor, center, up, dummy, ao_buffer, ao_img);
    ao_img.flip_vertically();
    ao_img.write_tga_file("ao.tga");
    // ================= Pass 1：光源视角渲染所有模型（角色+底板），生成 shadowbuffer =================
    lookat(light, center, up);
    // 平行光没有近大远小，直接把全局 Perspective 设为 4x4 单位矩阵：
    Perspective = { {{1,0,0,0}, {0,1,0,0}, {0,0,1,0}, {0,0,0,1}} };
    viewport(width / 8, height / 8, width * 3 / 4, height * 3 / 4);
    init_zbuffer(width, height); // 初始化全局 zbuffer

    //TGAImage dummy(width, height, TGAImage::RGB); // 用来获取光源视角下的zbuffer
    for (Model* m : models) {
        DepthShader depth_shader(*m);
        for (int i = 0; i < m->nfaces(); i++) {
            Triangle clip = { depth_shader.vertex(i, 0),
                              depth_shader.vertex(i, 1),
                              depth_shader.vertex(i, 2) };
            rasterize(clip, depth_shader, dummy);
        }
    }
    std::vector<double> shadowbuffer = zbuffer;
    mat<4, 4> M_light = Viewport * Perspective * ModelView;

    // ================= Pass 2：相机视角渲染所有模型（角色+底板），采样阴影与贴图 =================
    lookat(eye, center, up);                              // 构建 ModelView 矩阵
    perspective(norm(eye - center));                      // 构建 Perspective 矩阵
    viewport(width / 8, height / 8, width * 3 / 4, height * 3 / 4); // 构建 Viewport 矩阵（完整容纳底板与角色）
    init_zbuffer(width, height);
    //构造tga(宽，高，指定颜色空间)
    TGAImage image(width, height, TGAImage::RGB);

    for (Model* m : models) {
        PhongShader shader(light, *m, M_light, shadowbuffer,ao_buffer);
        for (int i = 0; i < m->nfaces(); i++) {
            Triangle clip = { shader.vertex(i, 0),  // assemble the primitive
                              shader.vertex(i, 1),
                              shader.vertex(i, 2) };
            rasterize(clip, shader, image);
        }
    }

    // 将浮点 zbuffer 归一化转换为灰度图用于调试可视化
    double min_z = std::numeric_limits<double>::infinity();//初始化为正无穷大
    double max_z = -std::numeric_limits<double>::infinity();
    for (double z : shadowbuffer) {
        if (z == -std::numeric_limits<double>::infinity()) continue;
        min_z = std::min(min_z, z);//取当前深度的最小值和最大值
        max_z = std::max(max_z, z);
    }
    TGAImage Zbuffer(width, height, TGAImage::GRAYSCALE);
    if (max_z > min_z) {
        for (int x = 0; x < width; x++) {
            for (int y = 0; y < height; y++) {
                double z = shadowbuffer[x + y * width];
                if (z == -std::numeric_limits<double>::infinity()) continue;
                unsigned char val = static_cast<unsigned char>(255.0 * (z - min_z) / (max_z - min_z));//这里使用最新区间来归一化深度值
                Zbuffer.set(x, y, TGAColor(val, 1));//这里重新更新了深度值
            }
        }
    }

    //tga默认原点在左上角，现需要指定为左下角，所以进行竖直翻转
    image.flip_vertically();
    Zbuffer.flip_vertically();
    image.write_tga_file("output.tga");
    Zbuffer.write_tga_file("Zbuffer.tga");
    for (Model* m : models) {
        delete m;
    }
    return 0;
}