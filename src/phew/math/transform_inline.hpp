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

namespace phew {

	inline const Vec3 mul(const Transform& tx, const Vec3& v) {
		return Vec3(tx.rotation * v + tx.position);
	}

	inline const Vec3 mul(const Transform& tx, const Vec3& scale, const Vec3& v) {
		return Vec3(tx.rotation * mul(scale, v) + tx.position);
	}

	inline const Vec3 mul(const Transform* tx, const Vec3& v) {
		return Vec3(tx->rotation * v + tx->position);
	}

	inline const Vec3 mul(const Mat3& r, const Vec3& v) {
		return r * v;
	}

	inline const Mat3 mul(const Mat3& r, const Mat3& q) {
		return r * q;
	}

	inline const Transform mul(const Transform& t, const Transform& u) {
		Transform v;
		v.rotation = mul(t.rotation, u.rotation);
		v.position = mul(t.rotation, u.position) + t.position;
		return v;
	}

	inline const HalfSpace mul(const Transform& tx, const HalfSpace& p) {
		Vec3 origin = p.origin();
		origin = mul(tx, origin);
		Vec3 normal = mul(tx.rotation, p.m_normal);

		return HalfSpace(normal, dot(origin, normal));
	}

	inline const HalfSpace mul(const Transform& tx, const Vec3& scale, const HalfSpace& p) {
		Vec3 origin = p.origin();
		origin = mul(tx, scale, origin);
		Vec3 normal = mul(tx.rotation, p.m_normal);

		return HalfSpace(normal, dot(origin, normal));
	}

	inline const Vec3 mult(const Transform& tx, const Vec3& v) {
		return transpose(tx.rotation) * (v - tx.position);
	}

	inline const Vec3 mult(const Mat3& r, const Vec3& v) {
		return transpose(r) * v;
	}

	inline const Mat3 mult(const Mat3& r, const Mat3& q) {
		return transpose(r) * q;
	}

	inline const Transform mult(const Transform& t, const Transform& u) {
		Transform v;
		v.rotation = mult(t.rotation, u.rotation);
		v.position = mult(t.rotation, u.position - t.position);
		return v;
	}

	inline const HalfSpace mult(const Transform& tx, const HalfSpace& p) {
		Vec3 origin = p.m_normal * p.m_distance;
		origin = mult(tx, origin);
		Vec3 n = mult(tx.rotation, p.m_normal);
		return HalfSpace(n, dot(origin, n));
	}

	inline void loadIdentity(Transform& tx) {
		loadIdentity(tx.position);
		loadIdentity(tx.rotation);
	}

	inline const Transform inverse(const Transform& tx) {
		Transform inverted;
		inverted.rotation = transpose(tx.rotation);
		inverted.position = mul(inverted.rotation, -tx.position);
		return inverted;
	}

}