//	Copyright (c) 2014 Randy Gaul http://www.randygaul.net
//
//	This software is provided 'as-is', without any express or implied
//	warranty. In no event will the authors be held liable for any damages
//	arising from the use of this software.
//
//	Permission is granted to anyone to use this software for any purpose,
//	including commercial applications, and to alter it and redistribute it
//	freely, subject to the following restrictions:
//	  1. The origin of this software must not be misrepresented; you must not
//	     claim that you wrote the original software. If you use this software
//	     in a product, an acknowledgment in the product documentation would be
//	     appreciated but is not required.
//	  2. Altered source versions must be plainly marked as such, and must not
//	     be misrepresented as being the original software.
//	  3. This notice may not be removed or altered from any source distribution.

#pragma once

inline void loadIdentity(Mat3& m) {
	m.set(
		1.0, 0.0, 0.0,
		0.0, 1.0, 0.0,
		0.0, 0.0, 1.0
	);
}

inline const Mat3 rotate(const Vec3& x, const Vec3& y, const Vec3& z) {
	return Mat3(x, y, z);
}

inline const Mat3 transpose(const Mat3& m) {
	return Mat3(
		m.ex.x, m.ey.x, m.ez.x,
		m.ex.y, m.ey.y, m.ez.y,
		m.ex.z, m.ey.z, m.ez.z
	);
}

inline void zero(Mat3& m) {
	memset(&m, 0, sizeof(f32) * 9);
}

inline const Mat3 diagonal(f32 a) {
	return Mat3(
		a, 0.0, 0.0,
		0.0, a, 0.0,
		0.0, 0.0, a
	);
}

inline const Mat3 diagonal(f32 a, f32 b, f32 c) {
	return Mat3(
		a, 0.0, 0.0,
		0.0, b, 0.0,
		0.0, 0.0, c
	);
}

inline const Mat3 outerProduct(const Vec3& u, const Vec3& v) {
	Vec3 a = v * u.x;
	Vec3 b = v * u.y;
	Vec3 c = v * u.z;

	return Mat3(
		a.x, a.y, a.z,
		b.x, b.y, b.z,
		c.x, c.y, c.z
	);

}

inline const Mat3 covariance(Vec3* points, u32 numPoints) {
	f32 invNumPoints = 1.0f / f32(numPoints);
	Vec3 c = Vec3(0.0, 0.0, 0.0);

	for (u32 i = 0; i < numPoints; ++i)
		c += points[i];

	c /= f32(numPoints);

	f32 m00, m11, m22, m01, m02, m12;
	m00 = m11 = m22 = m01 = m02 = m12 = 0.0f;

	for (u32 i = 0; i < numPoints; ++i) {
		Vec3 p = points[i] - c;

		m00 += p.x * p.x;
		m11 += p.y * p.y;
		m22 += p.z * p.z;
		m01 += p.x * p.y;
		m02 += p.x * p.z;
		m12 += p.y * p.z;
	}

	f32 m01inv = m01 * invNumPoints;
	f32 m02inv = m02 * invNumPoints;
	f32 m12inv = m12 * invNumPoints;

	return Mat3(
		m00 * invNumPoints, m01inv, m02inv,
		m01inv, m11 * invNumPoints, m12inv,
		m02inv, m12inv, m22 * invNumPoints);
};

inline const Mat3 inverse(const Mat3& m) {
	Vec3 tmp0, tmp1, tmp2;
	f32 detinv;

	tmp0 = cross(m.ey, m.ez);
	tmp1 = cross(m.ez, m.ex);
	tmp2 = cross(m.ex, m.ey);

	detinv = 1.0f / dot(m.ez, tmp2);

	return Mat3(
		tmp0.x * detinv, tmp1.x * detinv, tmp2.x * detinv,
		tmp0.y * detinv, tmp1.y * detinv, tmp2.y * detinv,
		tmp0.z * detinv, tmp1.z * detinv, tmp2.z * detinv
	);
}
