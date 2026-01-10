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

namespace phew {

	f32 absolute(f32 a);
	f32 min(f32 a, f32 b);
	f32 max(f32 a, f32 b);

	struct Vec3 {
		union {
			f32 v[3];

			struct
			{
				f32 x;
				f32 y;
				f32 z;
			};
		};

		Vec3();
		Vec3(f32 _x, f32 _y, f32 _z);

		void set(f32 _x, f32 _y, f32 _z);
		void setAll(f32 a);
		Vec3& operator+=(const Vec3& rhs);
		Vec3& operator-=(const Vec3& rhs);
		Vec3& operator*=(f32 f);
		Vec3& operator/=(f32 f);

		f32& operator[](u32 i);
		f32 operator[](u32 i) const;

		Vec3 operator-() const;

		const Vec3 operator+(const Vec3& rhs) const;
		const Vec3 operator-(const Vec3& rhs) const;
		const Vec3 operator*(f32 f) const;
		const Vec3 operator/(f32 f) const;
	};

}

#include "vec3_inline.hpp"
