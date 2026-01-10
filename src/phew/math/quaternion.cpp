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

#include "quaternion.hpp"
#include "mat3.hpp"
#include <cassert>

namespace phew {

	Quaternion::Quaternion() {
	}

	Quaternion::Quaternion(f32 a, f32 b, f32 c, f32 d)
		: x(a), y(b), z(c), w(d) {
	}

	Quaternion::Quaternion(const Vec3& axis, f32 radians) {
		set(axis, radians);
	}

	void Quaternion::set(const Vec3& axis, f32 radians) {
		f32 halfAngle = 0.5f * radians;
		f32 s = std::sin(halfAngle);
		x = s * axis.x;
		y = s * axis.y;
		z = s * axis.z;
		w = std::cos(halfAngle);
	}

	void Quaternion::toAxisAngle(Vec3* axis, f32* angle) const {
		assert(w <= 1.0f);

		*angle = 2.0f * std::acos(w);

		f32 l = std::sqrt(1.0f - w * w);

		if (l == 0.0f) {
			axis->set(0, 0, 0);
			return;
		}

		l = 1.0f / l;
		axis->set(x * l, y * l, z * l);
	}

	void Quaternion::integrate(const Vec3& dv, f32 dt) {
		Quaternion q(dv.x * dt, dv.y * dt, dv.z * dt, 0.0f);

		q *= *this;

		x += q.x * 0.5f;
		y += q.y * 0.5f;
		z += q.z * 0.5f;
		w += q.w * 0.5f;

		*this = normalize(*this);
	}

	const Quaternion Quaternion::operator*(const Quaternion& rhs) const {
		return Quaternion(
			w * rhs.x + x * rhs.w + y * rhs.z - z * rhs.y,
			w * rhs.y + y * rhs.w + z * rhs.x - x * rhs.z,
			w * rhs.z + z * rhs.w + x * rhs.y - y * rhs.x,
			w * rhs.w - x * rhs.x - y * rhs.y - z * rhs.z);
	}

	Quaternion& Quaternion::operator*=(const Quaternion& rhs) {
		Quaternion temp(
			w * rhs.x + x * rhs.w + y * rhs.z - z * rhs.y,
			w * rhs.y + y * rhs.w + z * rhs.x - x * rhs.z,
			w * rhs.z + z * rhs.w + x * rhs.y - y * rhs.x,
			w * rhs.w - x * rhs.x - y * rhs.y - z * rhs.z);

		*this = temp;
		return *this;
	}

	const Mat3 Quaternion::toMat3() const {
		f32 qx2 = x + x;
		f32 qy2 = y + y;
		f32 qz2 = z + z;
		f32 qxqx2 = x * qx2;
		f32 qxqy2 = x * qy2;
		f32 qxqz2 = x * qz2;
		f32 qxqw2 = w * qx2;
		f32 qyqy2 = y * qy2;
		f32 qyqz2 = y * qz2;
		f32 qyqw2 = w * qy2;
		f32 qzqz2 = z * qz2;
		f32 qzqw2 = w * qz2;

		return Mat3(
			Vec3(1.0f - qyqy2 - qzqz2, qxqy2 + qzqw2, qxqz2 - qyqw2),
			Vec3(qxqy2 - qzqw2, 1.0f - qxqx2 - qzqz2, qyqz2 + qxqw2),
			Vec3(qxqz2 + qyqw2, qyqz2 - qxqw2, 1.0f - qxqx2 - qyqy2)
		);
	}

}