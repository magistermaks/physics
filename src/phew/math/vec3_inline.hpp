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
#include <cmath>

namespace phew {

	inline void loadIdentity(Vec3& v) {
		v.set(0, 0, 0);
	}

	inline const Vec3 mul(const Vec3& a, const Vec3& b) {
		return Vec3(a.x * b.x, a.y * b.y, a.z * b.z);
	}

	inline f32 dot(const Vec3& a, const Vec3& b) {
		return a.x * b.x + a.y * b.y + a.z * b.z;
	}

	inline const Vec3 cross(const Vec3& a, const Vec3& b) {
		return Vec3(
			(a.y * b.z) - (b.y * a.z),
			(b.x * a.z) - (a.x * b.z),
			(a.x * b.y) - (b.x * a.y));
	}

	inline f32 length(const Vec3& v) {
		return std::sqrt(v.x * v.x + v.y * v.y + v.z * v.z);
	}

	inline f32 lengthSq(const Vec3& v) {
		return v.x * v.x + v.y * v.y + v.z * v.z;
	}

	inline const Vec3 normalize(const Vec3& v) {
		f32 l = length(v);

		if (l != 0.0f) {
			return v * (1.0f / l);
		}

		return v;
	}

	inline f32 distance(const Vec3& a, const Vec3& b) {
		f32 xp = a.x - b.x;
		f32 yp = a.y - b.y;
		f32 zp = a.z - b.z;

		return std::sqrt(xp * xp + yp * yp + zp * zp);
	}

	inline f32 distanceSq(const Vec3& a, const Vec3& b) {
		f32 xp = a.x - b.x;
		f32 yp = a.y - b.y;
		f32 zp = a.z - b.z;

		return xp * xp + yp * yp + zp * zp;
	}

	inline const Vec3 absolute(const Vec3& v) {
		return Vec3(absolute(v.x), absolute(v.y), absolute(v.z));
	}

	inline const Vec3 min(const Vec3& a, const Vec3& b) {
		return Vec3(min(a.x, b.x), min(a.y, b.y), min(a.z, b.z));
	}

	inline const Vec3 max(const Vec3& a, const Vec3& b) {
		return Vec3(max(a.x, b.x), max(a.y, b.y), max(a.z, b.z));
	}

	inline const f32 minPerElem(const Vec3& a) {
		return min(a.x, min(a.y, a.z));
	}

	inline const f32 maxPerElem(const Vec3& a) {
		return max(a.x, max(a.y, a.z));
	}

}