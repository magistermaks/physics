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

	class Render {

		public:

			~Render() = default;

			virtual void setColor(f32 r, f32 g, f32 b) = 0;
			virtual void setPosition(f32 x, f32 y, f32 z) = 0;
			virtual void setScale(f32 sx, f32 sy, f32 sz) = 0;
			virtual void setNormal(f32 x, f32 y, f32 z) = 0;

			// Render a line from current position to this point, updated current position.
			virtual void drawLine(f32 x, f32 y, f32 z) = 0;

			// Render a triangle with the normal set by setNormal.
			virtual void drawTriangle(f32 x1, f32 y1, f32 z1, f32 x2, f32 y2, f32 z2, f32 x3, f32 y3, f32 z3) = 0;

			// Draw a point with the scale from setScale
			virtual void drawPoint() = 0;

	};

}