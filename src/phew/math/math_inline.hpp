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
#include <random>

namespace phew {

	inline f32 invert(f32 a) {
		return a != 0.0f ? 1.0f / a : 0.0f;
	}

	inline f32 sign(f32 a) {
		if (a >= f32(0.0)) {
			return f32(1.0);
		}

		return f32(-1.0);
	}

	inline f32 absolute(f32 a) {
		if (a < 0.0) {
			return -a;
		}

		return a;
	}

	inline i32 min(i32 a, i32 b) {
		if (a < b) {
			return a;
		}

		return b;
	}

	inline f32 min(f32 a, f32 b) {
		if (a < b)
			return a;

		return b;
	}

	inline f32 max(f32 a, f32 b) {
		if (a > b) {
			return a;
		}

		return b;
	}

	inline i32 max(i32 a, i32 b) {
		if (a > b) {
			return a;
		}

		return b;
	}

	inline u8 max(u8 a, u8 b) {
		if (a > b) {
			return a;
		}

		return b;
	}

	inline f32 clamp01(f32 val) {
		if (val >= 1.0f) return 1.0;
		if (val <= 0.0f) return 0.0;

		return val;
	}

	inline f32 clamp(f32 min, f32 max, f32 a) {
		if (a < min) return min;
		if (a > max) return max;

		return a;
	}

	inline f32 lerp(f32 a, f32 b, f32 t) {
		return a * (1.0f - t) + b * t;
	}

	inline Vec3 lerp(const Vec3& a, const Vec3& b, f32 t) {
		return a * (1.0f - t) + b * t;
	}

	inline f32 randomFloat(f32 low, f32 high) {
		static std::random_device dev;
		static std::mt19937 generator {dev()};

		return std::uniform_real_distribution<f32> (low, high) (generator);
	}

	inline i32 randomInt(i32 low, i32 high) {
		static std::random_device dev;
		static std::mt19937 generator {dev()};

		return std::uniform_int_distribution<> (low, high) (generator);
	}

}
