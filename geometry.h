#ifndef __GEOMETRY_H__
#define __GEOMETRY_H__

#include <cmath>
#include <iostream>
/* 这个是为了处理obj的存储数据 */
/* v xyz-点--vec3, vt u v 纹理坐标, vn x y z法线 */
template <class t> struct Vec2 { /* 模板T 用来声明多种数据类型的vec2 */
	union {
		struct {t u, v;};
		struct {t x, y;};
		t raw[2];
	}; /* 这里面使用了匿名结构体 使得直接可以访问 u v */
	/* 构造函数 */
	Vec2() : u(0), v(0) {}
	Vec2(t _u, t _v) : u(_u),v(_v) {}
	/* 向量运算函数 */
	inline Vec2<t> operator +(const Vec2<t> &V) const { return Vec2<t>(u+V.u, v+V.v); }
	inline Vec2<t> operator -(const Vec2<t> &V) const { return Vec2<t>(u-V.u, v-V.v); }
	inline Vec2<t> operator *(float f)          const { return Vec2<t>(u*f, v*f); }
	inline t& operator[](const int i) { return raw[i]; }
	inline const t& operator[](const int i) const { return raw[i]; }
	template <class > friend std::ostream& operator<<(std::ostream& s, Vec2<t>& v); 
};

template <class t> struct Vec3 {
	union {
		struct {t x, y, z;};
		struct { t ivert, iuv, inorm; };
		t raw[3];
	};
	Vec3() : x(0), y(0), z(0) {}
	Vec3(t _x, t _y, t _z) : x(_x),y(_y),z(_z) {}
	/* const修饰参数与成员函数，保证传入参数和当前对象都不被修改 */
	inline Vec3<t> operator ^(const Vec3<t> &v) const { return Vec3<t>(y*v.z-z*v.y, z*v.x-x*v.z, x*v.y-y*v.x); }
	inline Vec3<t> operator +(const Vec3<t> &v) const { return Vec3<t>(x+v.x, y+v.y, z+v.z); }
	inline Vec3<t> operator -(const Vec3<t> &v) const { return Vec3<t>(x-v.x, y-v.y, z-v.z); }
	inline Vec3<t> operator *(float f)          const { return Vec3<t>(x*f, y*f, z*f); } /* 向量放缩 */
	inline t       operator *(const Vec3<t> &v) const { return x*v.x + y*v.y + z*v.z; } /* 向量点乘 */
	float norm () const { return std::sqrt(x*x+y*y+z*z); }  /* 取向量模长 */
	Vec3<t> & normalize(t l=1) { float n = norm(); if (n > 0) *this = (*this)*(l/n); return *this; }  /* 归一化 */
	inline t& operator[](const int i) { return raw[i]; }
	inline const t& operator[](const int i) const { return raw[i]; }
	template <class > friend std::ostream& operator<<(std::ostream& s, Vec3<t>& v);
};

typedef Vec2<float> Vec2f;
typedef Vec2<int>   Vec2i;
typedef Vec3<float> Vec3f;
typedef Vec3<int>   Vec3i;

/* 4D齐次向量（用于裁剪空间、NDC坐标以及齐次方向向量运算） */
template <class t> struct Vec4 {
	union {
		struct { t x, y, z, w; };
		t raw[4];
	};
	Vec4() : x(0), y(0), z(0), w(0) {}
	Vec4(t _x, t _y, t _z, t _w) : x(_x), y(_y), z(_z), w(_w) {}
	inline Vec4<t> operator +(const Vec4<t>& v) const { return Vec4<t>(x + v.x, y + v.y, z + v.z, w + v.w); }
	inline Vec4<t> operator -(const Vec4<t>& v) const { return Vec4<t>(x - v.x, y - v.y, z - v.z, w - v.w); }
	inline Vec4<t> operator *(float f)          const { return Vec4<t>(x * f, y * f, z * f, w * f); }
	inline t       operator *(const Vec4<t>& v) const { return x * v.x + y * v.y + z * v.z + w * v.w; }
	inline Vec4<t> operator /(float f)          const { return Vec4<t>(x / f, y / f, z / f, w / f); }
	float norm() const { return std::sqrt(x * x + y * y + z * z + w * w); }
	Vec4<t>& normalize(t l = 1) { float n = norm(); if (n > 0) *this = (*this) * (l / n); return *this; }
	inline t& operator[](const int i) { return raw[i]; }
	inline const t& operator[](const int i) const { return raw[i]; }
	inline Vec2<t> xy() const { return Vec2<t>(x, y); }
	inline Vec3<t> xyz() const { return Vec3<t>(x, y, z); }
};
typedef Vec4<float> Vec4f;

/* 支持 标量 * 向量（数字写在左边） */
template <class t> inline Vec2<t> operator*(float f, const Vec2<t>& v) { return v * f; }
template <class t> inline Vec3<t> operator*(float f, const Vec3<t>& v) { return v * f; }
template <class t> inline Vec4<t> operator*(float f, const Vec4<t>& v) { return v * f; }

/* 兼容新版教程的向量自由函数 */
template <class t> inline float norm(const Vec3<t>& v) { return v.norm(); }
template <class t> inline float norm(const Vec4<t>& v) { return v.norm(); }
template <class t> inline Vec3<t> cross(const Vec3<t>& v1, const Vec3<t>& v2) { return v1 ^ v2; }
template <class t> inline Vec3<t> normalized(Vec3<t> v) { return v.normalize(); }
template <class t> inline Vec4<t> normalized(Vec4<t> v) { return v.normalize(); }

/* 行列式递归展开辅助模板（兼容 C++14/17/20，避免 VS IntelliSense 标红） */
template <int n> struct dt;

/* 这里用来进行矩阵运算 */
template <int nrows, int ncols> struct mat {
	double m[nrows][ncols] = {};
	double* operator[](int i) { return m[i]; }
	const double* operator[](int i) const { return m[i]; }

	/* 求去掉第 row 行、第 col 列后的余子式矩阵 */
	mat<(nrows > 1 ? nrows - 1 : 1), (ncols > 1 ? ncols - 1 : 1)> get_minor(const int row, const int col) const {
		mat<(nrows > 1 ? nrows - 1 : 1), (ncols > 1 ? ncols - 1 : 1)> ret;
		for (int i = 0; i < nrows - 1; i++)
			for (int j = 0; j < ncols - 1; j++)
				ret[i][j] = m[i < row ? i : i + 1][j < col ? j : j + 1];
		return ret;
	}

	/* 代数余子式 */
	double cofactor(const int row, const int col) const {
		return get_minor(row, col).det() * ((row + col) % 2 ? -1.0 : 1.0);
	}

	/* 矩阵转置（支持任意维度 nrows x ncols -> ncols x nrows） */
	mat<ncols, nrows> transpose() const {
		mat<ncols, nrows> res;
		for (int i = 0; i < nrows; i++)
			for (int j = 0; j < ncols; j++)
				res[j][i] = m[i][j];
		return res;
	}

	/* 方阵行列式（支持 1x1, 2x2, 3x3, 4x4 等） */
	double det() const {
		static_assert(nrows == ncols, "det() requires a square matrix");
		return dt<ncols>::det(*this);
	}

	/* 方阵的逆转置矩阵 (M^-1)^T（支持 2x2, 3x3, 4x4 等） */
	mat<nrows, ncols> invert_transpose() const {
		static_assert(nrows == ncols, "invert_transpose() requires a square matrix");
		mat<nrows, ncols> res;
		for (int i = 0; i < nrows; i++)
			for (int j = 0; j < ncols; j++)
				res[i][j] = cofactor(i, j);
		double d = 0;
		for (int j = 0; j < ncols; j++)
			d += m[0][j] * res[0][j];
		if (std::abs(d) < 1e-12) return mat<nrows, ncols>();
		for (int i = 0; i < nrows; i++)
			for (int j = 0; j < ncols; j++)
				res[i][j] /= d;
		return res;
	}

	/* 方阵普通求逆 M^-1（支持 2x2 UV边矩阵求逆、3x3、4x4 等） */
	mat<nrows, ncols> invert() const {
		static_assert(nrows == ncols, "invert() requires a square matrix");
		return invert_transpose().transpose();
	}
};

template <int n> struct dt {
	static double det(const mat<n, n>& src) {
		double ret = 0;
		for (int i = 0; i < n; i++)
			ret += src[0][i] * src.cofactor(0, i);
		return ret;
	}
};

template <> struct dt<1> {
	static double det(const mat<1, 1>& src) {
		return src[0][0];
	}
};

template <> struct dt<2> {
	static double det(const mat<2, 2>& src) {
		return src[0][0] * src[1][1] - src[0][1] * src[1][0];
	}
};

template <> struct dt<3> {
	static double det(const mat<3, 3>& src) {
		return src[0][0] * (src[1][1] * src[2][2] - src[1][2] * src[2][1])
			 - src[0][1] * (src[1][0] * src[2][2] - src[1][2] * src[2][0])
			 + src[0][2] * (src[1][0] * src[2][1] - src[1][1] * src[2][0]);
	}
};

/* 通用矩阵乘法 */
template <int R1, int C1, int C2>
inline mat<R1, C2> operator*(const mat<R1, C1>& a, const mat<C1, C2>& b) {
	mat<R1, C2> res;
	for (int i = 0; i < R1; i++)
		for (int j = 0; j < C2; j++)
			for (int k = 0; k < C1; k++)
				res[i][j] += a[i][k] * b[k][j];
	return res;
}

inline Vec3f operator*(const mat<3, 3>& a, const Vec3f& v) {
	return Vec3f(
		static_cast<float>(a[0][0] * v.x + a[0][1] * v.y + a[0][2] * v.z),
		static_cast<float>(a[1][0] * v.x + a[1][1] * v.y + a[1][2] * v.z),
		static_cast<float>(a[2][0] * v.x + a[2][1] * v.y + a[2][2] * v.z)
	);
}

inline Vec4f operator*(const mat<4, 4>& a, const Vec4f& v) {
	return Vec4f(
		static_cast<float>(a[0][0] * v.x + a[0][1] * v.y + a[0][2] * v.z + a[0][3] * v.w),
		static_cast<float>(a[1][0] * v.x + a[1][1] * v.y + a[1][2] * v.z + a[1][3] * v.w),
		static_cast<float>(a[2][0] * v.x + a[2][1] * v.y + a[2][2] * v.z + a[2][3] * v.w),
		static_cast<float>(a[3][0] * v.x + a[3][1] * v.y + a[3][2] * v.z + a[3][3] * v.w)
	);
}
/* 输出模板 */
template <class t> std::ostream& operator<<(std::ostream& s, Vec2<t>& v) {
	s << "(" << v.x << ", " << v.y << ")\n";
	return s;
}

template <class t> std::ostream& operator<<(std::ostream& s, Vec3<t>& v) {
	s << "(" << v.x << ", " << v.y << ", " << v.z << ")\n";
	return s;
}

#endif //__GEOMETRY_H__
