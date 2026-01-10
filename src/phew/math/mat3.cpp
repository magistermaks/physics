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

#include "mat3.hpp"
#include <cassert>

namespace phew {

	Mat3::Mat3() {
	}

	Mat3::Mat3(f32 a, f32 b, f32 c, f32 d, f32 e, f32 f, f32 g, f32 h, f32 i)
		: ex(a, b, c), ey(d, e, f), ez(g, h, i) {
	}

	Mat3::Mat3(const Vec3& _x, const Vec3& _y, const Vec3& _z)
		: ex(_x), ey(_y), ez(_z) {
	}

	void Mat3::set(f32 a, f32 b, f32 c, f32 d, f32 e, f32 f, f32 g, f32 h, f32 i) {
		ex.set(a, b, c);
		ey.set(d, e, f);
		ez.set(g, h, i);
	}

	void Mat3::set(const Vec3& axis, f32 angle) {
		f32 s = std::sin(angle);
		f32 c = std::cos(angle);
		f32 x = axis.x;
		f32 y = axis.y;
		f32 z = axis.z;
		f32 xy = x * y;
		f32 yz = y * z;
		f32 zx = z * x;
		f32 t = 1.0f - c;

		set(
			x * x * t + c, xy * t + z * s, zx * t - y * s,
			xy * t - z * s, y * y * t + c, yz * t + x * s,
			zx * t + y * s, yz * t - x * s, z * z * t + c);
	}

	void Mat3::setRows(const Vec3& x, const Vec3& y, const Vec3& z) {
		ex = x;
		ey = y;
		ez = z;
	}

	Mat3& Mat3::operator=(const Mat3& rhs) {
		ex = rhs.ex;
		ey = rhs.ey;
		ez = rhs.ez;

		return *this;
	}

	Mat3& Mat3::operator*=(const Mat3& rhs) {
		*this = *this * rhs;

		return *this;
	}

	Mat3& Mat3::operator*=(f32 f) {
		ex *= f;
		ey *= f;
		ez *= f;

		return *this;
	}

	Mat3& Mat3::operator+=(const Mat3& rhs) {
		ex += rhs.ex;
		ey += rhs.ey;
		ez += rhs.ez;

		return *this;
	}

	Mat3& Mat3::operator-=(const Mat3& rhs) {
		ex -= rhs.ex;
		ey -= rhs.ey;
		ez -= rhs.ez;

		return *this;
	}

	Vec3& Mat3::operator[](u32 index) {
		switch (index) {
			case 0:
				return ex;
			case 1:
				return ey;
			case 2:
				return ez;
			default:
				assert(false);
				return ex;
		}
	}

	const Vec3& Mat3::operator[](u32 index) const {
		switch (index) {
			case 0:
				return ex;
			case 1:
				return ey;
			case 2:
				return ez;
			default:
				assert(false);
				return ex;
		}
	}

	const Vec3 Mat3::column0() const {
		return Vec3(ex.x, ey.x, ez.x);
	}

	const Vec3 Mat3::column1() const {
		return Vec3(ex.y, ey.y, ez.y);
	}

	const Vec3 Mat3::column2() const {
		return Vec3(ex.z, ey.z, ez.z);
	}

	const Vec3 Mat3::operator*(const Vec3& rhs) const {
		return Vec3(
			ex.x * rhs.x + ey.x * rhs.y + ez.x * rhs.z,
			ex.y * rhs.x + ey.y * rhs.y + ez.y * rhs.z,
			ex.z * rhs.x + ey.z * rhs.y + ez.z * rhs.z);
	}

	const Mat3 Mat3::operator*(const Mat3& rhs) const {
		return Mat3(
			(*this * rhs.ex),
			(*this * rhs.ey),
			(*this * rhs.ez));
	}

	const Mat3 Mat3::operator*(f32 f) const {
		return Mat3(ex * f, ey * f, ez * f);
	}

	const Mat3 Mat3::operator+(const Mat3& rhs) const {
		return Mat3(ex + rhs.ex, ey + rhs.ey, ez + rhs.ez);
	}

	const Mat3 Mat3::operator-(const Mat3& rhs) const {
		return Mat3(ex - rhs.ex, ey - rhs.ey, ez - rhs.ez);
	}

}