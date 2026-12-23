#include <iostream>
#include <string>
#include <fstream>
#include <sstream>
#include <vector>
#include "model.h"
//
Model::Model(const char *filename) : verts_(), norms_(), faces_(), norms_idx_() {
    std::ifstream in; /* 文件输入流 ifstream */
    in.open (filename, std::ifstream::in); /* 只读模式打开 */
    if (in.fail()) return;
    std::string line;
    while (!in.eof()) {
        std::getline(in, line);
        std::istringstream iss(line.c_str()); /* istringstream是输入字符串流 */
        char trash;
        if (!line.compare(0, 2, "v ")) { /* 读取顶点坐标 v x y z */
            iss >> trash;
            Vec4f v = { 0,0,0,1 };
            for (int i=0;i<3;i++) iss >> v.raw[i];
            verts_.push_back(v);
        } else if (!line.compare(0, 3, "vn ")) { /* 读取顶点法向量 vn x y z */
            iss >> trash >> trash; /* 跳过 'v' 和 'n' 两个字符 */
            Vec4f n;
            for (int i=0;i<3;i++) iss >> n.raw[i];
            norms_.push_back(normalized(n));
        } else if (!line.compare(0, 3, "vt ")) { /* 读取纹理坐标 vt u v */
            iss >> trash >> trash;
            Vec2f uv;
            for (int i : {0, 1}) iss >> uv[i];
            tex.push_back(Vec2f(uv.x, 1.f - uv.y)); /* TGA图像原点在左上，OBJ的vt原点在左下，翻转v轴 */
        } else if (!line.compare(0, 2, "f ")) { /* 读取面 f v/vt/vn */
            std::vector<int> f;
            std::vector<int> fn;
            int v_idx, vt_idx, vn_idx;
            iss >> trash;
            while (iss >> v_idx >> trash >> vt_idx >> trash >> vn_idx) {
                /* obj索引从1开始，全部减1转为从0开始 */
                f.push_back(v_idx - 1);
                facet_tex.push_back(vt_idx - 1);
                fn.push_back(vn_idx - 1);
            }
            faces_.push_back(f);
            norms_idx_.push_back(fn);
        }
    }
    std::cerr << "# v# " << verts_.size() << " f# " << faces_.size() << " vt# " << tex.size() << " vn# " << norms_.size() << std::endl;
    auto load_texture = [filename](const std::string suffix, TGAImage& img) {
        std::string fname(filename);
        size_t dot = fname.find_last_of(".");
        if (dot == std::string::npos) return;
        std::string texfile = fname.substr(0, dot) + suffix;
        std::cerr << "texture file " << texfile << " loading " << (img.read_tga_file(texfile.c_str()) ? "ok" : "failed") << std::endl;
    };
    load_texture("_nm_tangent.tga", normalmap);
    load_texture("_diffuse.tga", diffmap);
    load_texture("_spec.tga", specmap);
}

Model::~Model() {
}

int Model::nverts() const {
    return (int)verts_.size();
}

int Model::nnorms() const {
    return (int)norms_.size();
}

int Model::nfaces() const {
    return (int)faces_.size();
}

std::vector<int> Model::face(int idx) const {
    return faces_[idx];
}

Vec4f Model::vert(int i) const {
    return verts_[i];
}

Vec4f Model::vert(int iface, int nthvert) const {
    return verts_[faces_[iface][nthvert]];
}

Vec4f Model::normal(int i) const {
    return norms_[i];
}

Vec4f Model::normal(int iface, int nthvert) const {
    return norms_[norms_idx_[iface][nthvert]];
}
Vec4f Model::normal(const Vec2f& uv) const {
    TGAColor c = normalmap.get(static_cast<int>(uv[0] * normalmap.get_width()),
                               static_cast<int>(uv[1] * normalmap.get_height()));
    /* TGA内部通道顺序为BGR (c[2]=R, c[1]=G, c[0]=B)，将 [0,255] 映射回 [-1,1] 的法向量 */
    return Vec4f(c[2], c[1], c[0], 0.f) * (2.f / 255.f) - Vec4f(1.f, 1.f, 1.f, 0.f);
}
TGAColor Model::diff(const Vec2f& uv) const {
     TGAColor c = diffmap.get(static_cast<int>(uv[0] * diffmap.get_width()),
        static_cast<int>(uv[1] * diffmap.get_height()));
     return c;
}
double Model::spec(const Vec2f& uv) const {
    TGAColor c = specmap.get(static_cast<int>(uv[0] * specmap.get_width()),
        static_cast<int>(uv[1] * specmap.get_height()));
    return c[0]/255.0;
}

Vec2f Model::uv(const int iface, const int nthvert) const {
    return tex[facet_tex[iface * 3 + nthvert]];
}

