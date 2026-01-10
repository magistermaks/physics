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

#include "../common/q3Types.hpp"
#include "q3Vec3.hpp"

struct q3Mat3;

class q3Quaternion {
  public:

	union {
		f32 v[4];

		struct {
			f32 x;
			f32 y;
			f32 z;
			f32 w;
		};
	};

	q3Quaternion();
	q3Quaternion(f32 a, f32 b, f32 c, f32 d);
	q3Quaternion(const q3Vec3& axis, f32 radians);

	void Set(const q3Vec3& axis, f32 radians);
	void ToAxisAngle(q3Vec3* axis, f32* angle) const;
	void Integrate(const q3Vec3& dv, f32 dt);

	const q3Quaternion operator*(const q3Quaternion& rhs) const;
	q3Quaternion& operator*=(const q3Quaternion& rhs);

	const q3Mat3 ToMat3() const;
};

inline const q3Quaternion q3Normalize(const q3Quaternion& q) {
	f32 x = q.x;
	f32 y = q.y;
	f32 z = q.z;
	f32 w = q.w;

	f32 d = q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z;

	if (d == 0) w = 1.0f;

	d = 1.0f / std::sqrt(d);

	// check if larger than epsilon
	if (d > 1.0e-8) {
		x *= d;
		y *= d;
		z *= d;
		w *= d;
	}

	return q3Quaternion(x, y, z, w);
}
