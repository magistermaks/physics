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
#include <cstring> // memset

struct q3Mat3 {
	q3Vec3 ex;
	q3Vec3 ey;
	q3Vec3 ez;

	q3Mat3();
	q3Mat3(f32 a, f32 b, f32 c, f32 d, f32 e, f32 f, f32 g, f32 h, f32 i);
	q3Mat3(const q3Vec3& _x, const q3Vec3& _y, const q3Vec3& _z);

	void Set(f32 a, f32 b, f32 c, f32 d, f32 e, f32 f, f32 g, f32 h, f32 i);
	void Set(const q3Vec3& axis, f32 angle);
	void SetRows(const q3Vec3& x, const q3Vec3& y, const q3Vec3& z);

	q3Mat3& operator=(const q3Mat3& rhs);
	q3Mat3& operator*=(const q3Mat3& rhs);
	q3Mat3& operator*=(f32 f);
	q3Mat3& operator+=(const q3Mat3& rhs);
	q3Mat3& operator-=(const q3Mat3& rhs);

	q3Vec3& operator[](u32 index);
	const q3Vec3& operator[](u32 index) const;
	const q3Vec3 Column0() const;
	const q3Vec3 Column1() const;
	const q3Vec3 Column2() const;

	const q3Vec3 operator*(const q3Vec3& rhs) const;
	const q3Mat3 operator*(const q3Mat3& rhs) const;
	const q3Mat3 operator*(f32 f) const;
	const q3Mat3 operator+(const q3Mat3& rhs) const;
	const q3Mat3 operator-(const q3Mat3& rhs) const;
	void Set(double a);
};

#include "q3Mat3.inl.hpp"
