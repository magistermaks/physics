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

#include "geometry.hpp"

namespace phew {

	HalfSpace::HalfSpace() {
	}

	HalfSpace::HalfSpace(const Vec3& n, f32 d)
		: m_normal(n), m_distance(d) {
	}

	void HalfSpace::set(const Vec3& a, const Vec3& b, const Vec3& c) {
		m_normal = normalize(cross(b - a, c - a));
		m_distance = dot(m_normal, a);
	}

	void HalfSpace::set(const Vec3& n, const Vec3& p) {
		m_normal = normalize(n);
		m_distance = dot(m_normal, p);
	}

	const Vec3 HalfSpace::origin() const {
		return m_normal * m_distance;
	}

	f32 HalfSpace::distance(const Vec3& p) const {
		return dot(m_normal, p) - m_distance;
	}

	const Vec3 HalfSpace::projected(const Vec3& p) const {
		return p - m_normal * distance(p);
	}

}