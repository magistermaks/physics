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

#include "q3Geometry.hpp"

q3HalfSpace::q3HalfSpace() {
}

q3HalfSpace::q3HalfSpace(const q3Vec3& n, f32 d)
	: m_normal(n), m_distance(d) {
}

void q3HalfSpace::Set(const q3Vec3& a, const q3Vec3& b, const q3Vec3& c) {
	m_normal = q3Normalize(q3Cross(b - a, c - a));
	m_distance = q3Dot(m_normal, a);
}

void q3HalfSpace::Set(const q3Vec3& n, const q3Vec3& p) {
	m_normal = q3Normalize(n);
	m_distance = q3Dot(m_normal, p);
}

const q3Vec3 q3HalfSpace::origin() const {
	return m_normal * m_distance;
}

f32 q3HalfSpace::distance(const q3Vec3& p) const {
	return q3Dot(m_normal, p) - m_distance;
}

const q3Vec3 q3HalfSpace::projected(const q3Vec3& p) const {
	return p - m_normal * distance(p);
}
