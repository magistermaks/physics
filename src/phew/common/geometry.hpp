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

#include "../math/math.hpp"

namespace phew {

	struct AABB {
		Vec3 min;
		Vec3 max;

		bool contains(const AABB& other) const;
		bool contains(const Vec3& point) const;
		f32 getSurfaceArea() const;
	};

	const AABB combine(const AABB& a, const AABB& b);

	struct HalfSpace {
		HalfSpace();
		HalfSpace(const Vec3& normal, f32 distance);

		void set(const Vec3& a, const Vec3& b, const Vec3& c);
		void set(const Vec3& n, const Vec3& p);
		const Vec3 origin() const;
		f32 distance(const Vec3& p) const;
		const Vec3 projected(const Vec3& p) const;

		Vec3 m_normal;
		f32 m_distance;
	};

	struct RaycastData {
		Vec3 start; // Beginning point of the ray
		Vec3 dir;	  // Direction of the ray (normalized)
		f32 t;		  // Time specifying ray endpoint

		f32 toi;	   // Solved time of impact
		Vec3 normal; // Surface normal at impact

		void set(const Vec3& startPoint, const Vec3& direction, f32 endPointTime);

		// Uses toi, start and dir to compute the point at toi. Should
		// only be called after a raycast has been conducted with a
		// return value of true.
		const Vec3 getImpactPoint() const;
	};

#include "geometry_inline.hpp"

}