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

#include "../common/types.hpp"
#include "vec3.hpp"
#include <cstring> // memset

namespace phew {

	struct Mat3 {
		Vec3 ex;
		Vec3 ey;
		Vec3 ez;

		Mat3();
		Mat3(f32 a, f32 b, f32 c, f32 d, f32 e, f32 f, f32 g, f32 h, f32 i);
		Mat3(const Vec3& _x, const Vec3& _y, const Vec3& _z);

		void set(f32 a, f32 b, f32 c, f32 d, f32 e, f32 f, f32 g, f32 h, f32 i);
		void set(const Vec3& axis, f32 angle);
		void setRows(const Vec3& x, const Vec3& y, const Vec3& z);

		Mat3& operator=(const Mat3& rhs);
		Mat3& operator*=(const Mat3& rhs);
		Mat3& operator*=(f32 f);
		Mat3& operator+=(const Mat3& rhs);
		Mat3& operator-=(const Mat3& rhs);

		Vec3& operator[](u32 index);
		const Vec3& operator[](u32 index) const;
		const Vec3 column0() const;
		const Vec3 column1() const;
		const Vec3 column2() const;

		const Vec3 operator*(const Vec3& rhs) const;
		const Mat3 operator*(const Mat3& rhs) const;
		const Mat3 operator*(f32 f) const;
		const Mat3 operator+(const Mat3& rhs) const;
		const Mat3 operator-(const Mat3& rhs) const;
	};

#include "mat3_inline.hpp"

}