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

#include "../common/q3Geometry.hpp"
#include "../common/q3Settings.hpp"
#include "../math/q3Math.hpp"

class q3BroadPhase;
class q3Body;
struct q3ContactConstraint;
struct q3ContactConstraintState;

struct q3VelocityState {
	q3Vec3 w;
	q3Vec3 v;
};

struct q3Island {
	void Solve();
	void Add(q3Body* body);
	void Add(q3ContactConstraint* contact);
	void Initialize();

	q3Body** m_bodies;
	q3VelocityState* m_velocities;
	i32 m_bodyCapacity;
	i32 m_bodyCount;

	q3ContactConstraint** m_contacts;
	q3ContactConstraintState* m_contactStates;
	i32 m_contactCount;
	i32 m_contactCapacity;

	f32 m_dt;
	q3Vec3 m_gravity;
	i32 m_iterations;

	bool m_allowSleep;
	bool m_enableFriction;
};
