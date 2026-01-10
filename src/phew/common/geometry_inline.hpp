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

// http://box2d.org/2014/02/computing-a-basis/
inline void computeBasis(const Vec3& a, Vec3* __restrict b, Vec3* __restrict c) {
	// Suppose vector a has all equal components and is a unit vector: a = (s, s, s)
	// Then 3*s*s = 1, s = sqrt(1/3) = 0.57735027. This means that at least one component of a
	// unit vector must be greater or equal to 0.57735027. Can use SIMD select operation.

	if (absolute(a.x) >= 0.57735027f) {
		b->set(a.y, -a.x, 0.0f);
	} else {
		b->set(0.0f, a.z, -a.y);
	}

	*b = normalize(*b);
	*c = cross(a, *b);
}

inline bool AABBtoAABB(const AABB& a, const AABB& b) {
	if (a.max.x < b.min.x || a.min.x > b.max.x) return false;
	if (a.max.y < b.min.y || a.min.y > b.max.y) return false;
	if (a.max.z < b.min.z || a.min.z > b.max.z) return false;

	return true;
}

inline bool AABB::contains(const AABB& other) const {
	return min.x <= other.min.x &&
		   min.y <= other.min.y &&
		   min.z <= other.min.z &&
		   max.x >= other.max.x &&
		   max.y >= other.max.y &&
		   max.z >= other.max.z;
}

inline bool AABB::contains(const Vec3& point) const {
	return min.x <= point.x &&
		   min.y <= point.y &&
		   min.z <= point.z &&
		   max.x >= point.x &&
		   max.y >= point.y &&
		   max.z >= point.z;
}

inline f32 AABB::getSurfaceArea() const {
	const f32 x = max.x - min.x;
	const f32 y = max.y - min.y;
	const f32 z = max.z - min.z;

	return 2.0f * (x * y + x * z + y * z);
}

inline const AABB combine(const AABB& a, const AABB& b) {
	AABB c;

	c.min = min(a.min, b.min);
	c.max = max(a.max, b.max);

	return c;
}

inline void RaycastData::set(const Vec3& startPoint, const Vec3& direction, f32 endPointTime) {
	start = startPoint;
	dir = direction;
	t = endPointTime;
}

inline const Vec3 RaycastData::getImpactPoint() const {
	return Vec3(start + dir * toi);
}
