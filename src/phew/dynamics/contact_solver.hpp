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

#include "../common/settings.hpp"
#include "../math/math.hpp"

namespace phew {

	struct Island;
	struct VelocityState;

	struct ContactState {
		Vec3 ra;			   // Vector from C.O.M to contact position
		Vec3 rb;			   // Vector from C.O.M to contact position
		f32 penetration;	   // Depth of penetration from collision
		f32 normalImpulse;	   // Accumulated normal impulse
		f32 tangentImpulse[2]; // Accumulated friction impulse
		f32 bias;			   // Restitution + baumgarte
		f32 normalMass;		   // Normal constraint mass
		f32 tangentMass[2];	   // Tangent constraint mass
	};

	struct ContactConstraintState {
		ContactState contacts[8];
		i32 contactCount;
		Vec3 tangentVectors[2]; // Tangent vectors
		Vec3 normal;			  // From A to B
		Vec3 centerA;
		Vec3 centerB;
		Mat3 iA;
		Mat3 iB;
		f32 mA;
		f32 mB;
		f32 restitution;
		f32 friction;
		i32 indexA;
		i32 indexB;
	};

	struct ContactSolver {
		void initialize(Island* island);
		void shutdown();

		void preSolve(f32 dt);
		void solve();

		Island* m_island;
		ContactConstraintState* m_contacts;
		i32 m_contactCount;
		VelocityState* m_velocities;

		bool m_enableFriction;
	};

}