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

inline f32 q3Invert(f32 a) {
	return a != 0.0f ? 1.0f / a : 0.0f;
}

inline f32 q3Sign(f32 a) {
	if (a >= f32(0.0)) {
		return f32(1.0);
	}

	return f32(-1.0);
}

inline f32 q3Abs(f32 a) {
	if (a < 0.0) {
		return -a;
	}

	return a;
}

inline i32 q3Min(i32 a, i32 b) {
	if (a < b) {
		return a;
	}

	return b;
}

inline f32 q3Min(f32 a, f32 b) {
	if (a < b)
		return a;

	return b;
}

inline f32 q3Max(f32 a, f32 b) {
	if (a > b) {
		return a;
	}

	return b;
}

inline i32 q3Max(i32 a, i32 b) {
	if (a > b) {
		return a;
	}

	return b;
}

inline u8 q3Max(u8 a, u8 b) {
	if (a > b) {
		return a;
	}

	return b;
}

inline f32 q3Clamp01(f32 val) {
	if (val >= 1.0f) return 1.0;
	if (val <= 0.0f) return 0.0;

	return val;
}

inline f32 q3Clamp(f32 min, f32 max, f32 a) {
	if (a < min) return min;
	if (a > max) return max;

	return a;
}

inline f32 q3Lerp(f32 a, f32 b, f32 t) {
	return a * (1.0f - t) + b * t;
}

inline const q3Vec3 q3Lerp(const q3Vec3& a, const q3Vec3& b, f32 t) {
	return a * (1.0f - t) + b * t;
}

// FIXME use c++ random
inline f32 q3RandomFloat(f32 l, f32 h) {
	f32 a = f32(rand());
	a /= f32(RAND_MAX);
	a = (h - l) * a + l;

	return a;
}

// FIXME use c++ random
inline i32 q3RandomInt(i32 low, i32 high) {
	return (rand() % (high - low + 1) + low);
}
