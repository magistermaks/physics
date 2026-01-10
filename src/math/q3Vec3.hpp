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

f32 q3Abs(f32 a);
f32 q3Min(f32 a, f32 b);
f32 q3Max(f32 a, f32 b);

struct q3Vec3 {
	union {
		f32 v[3];

		struct
		{
			f32 x;
			f32 y;
			f32 z;
		};
	};

	q3Vec3();
	q3Vec3(f32 _x, f32 _y, f32 _z);

	void Set(f32 _x, f32 _y, f32 _z);
	void SetAll(f32 a);
	q3Vec3& operator+=(const q3Vec3& rhs);
	q3Vec3& operator-=(const q3Vec3& rhs);
	q3Vec3& operator*=(f32 f);
	q3Vec3& operator/=(f32 f);

	f32& operator[](u32 i);
	f32 operator[](u32 i) const;

	q3Vec3 operator-() const;

	const q3Vec3 operator+(const q3Vec3& rhs) const;
	const q3Vec3 operator-(const q3Vec3& rhs) const;
	const q3Vec3 operator*(f32 f) const;
	const q3Vec3 operator/(f32 f) const;
};

#include "q3Vec3.inl.hpp"
