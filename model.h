#ifndef __MODEL_H__
#define __MODEL_H__

#include <vector>
#include "geometry.h"
#include "tgaimage.h"
class Model {
private:
	std::vector<Vec4f> verts_;                 /* 顶点齐次坐标列表 (v, w=1) */
	std::vector<Vec4f> norms_;                 /* 顶点法向量列表 (vn, w=0) */
	std::vector<Vec2f> tex = {};               /* 纹理坐标列表 (vt) */
	std::vector<std::vector<int> > faces_;     /* 每个面的顶点索引 */
	std::vector<std::vector<int> > norms_idx_; /* 每个面的法向量索引 */
	std::vector<int> facet_tex = {};           /* 每个面三个顶点的纹理坐标索引 (nfaces()*3) */
	TGAImage normalmap = {};                   /* 法线贴图数据 */
	TGAImage diffmap = {};                     /* 漫反射贴图数据 */
	TGAImage specmap = {};                     /* 高光贴图数据 */

public:
	Model(const char *filename);
	~Model();
	int nverts() const;
	int nnorms() const;
	int nfaces() const;
	Vec4f vert(int i) const;
	Vec4f vert(int iface, int nthvert) const;           /* 获取第 iface 个面的第 nthvert 个顶点 */
	Vec4f normal(int i) const;                          /* 按法线索引获取法向量 */
	Vec4f normal(int iface, int nthvert) const;         /* 获取第 iface 个面的第 nthvert 个顶点的法向量 */
	Vec4f normal(const Vec2f &uv) const;                /* 根据 uv 坐标从法线贴图采样法向量 */
	TGAColor diff(const Vec2f& uv) const;
	double spec(const Vec2f& uv) const;
	Vec2f uv(const int iface, const int nthvert) const; /* 获取第 iface 个面的第 nthvert 个顶点的 uv 坐标 */
	std::vector<int> face(int idx) const;
};

#endif //__MODEL_H__
