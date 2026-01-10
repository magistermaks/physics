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

#include "../debug/q3Render.hpp"
#include "../math/q3Mat3.hpp"
#include "../math/q3Transform.hpp"
#include "../math/q3Vec3.hpp"

struct q3MassData {
	q3Mat3 inertia;
	q3Vec3 center;
	f32 mass;
};

struct q3Box {
	q3Transform local;
	q3Vec3 e; // extent, as in the extent of each OBB axis

	q3Box* next;
	class q3Body* body;
	f32 friction;
	f32 restitution;
	f32 density;
	i32 broadPhaseIndex;
	mutable void* userData;
	mutable bool sensor;

	void setUserdata(void* data) const;
	void* getUserdata() const;
	void setSensor(bool isSensor);

	bool testPoint(const q3Transform& tx, const q3Vec3& p) const;
	bool raycast(const q3Transform& tx, q3RaycastData* raycast) const;
	void computeAABB(const q3Transform& tx, q3AABB* aabb) const;
	void computeMass(q3MassData* md) const;
	void render(const q3Transform& tx, bool awake, q3Render* render) const;
};

class q3BoxDef {
  public:

	q3BoxDef() {
		// Common default values
		m_friction = 0.4f;
		m_restitution = 0.2f;
		m_density = 1.0f;
		m_sensor = false;
	}

	void set(const q3Transform& tx, const q3Vec3& extents);

	void setFriction(f32 friction);
	void setRestitution(f32 restitution);
	void setDensity(f32 density);
	void setSensor(bool sensor);

  private:

	q3Transform m_tx;
	q3Vec3 m_e;

	f32 m_friction;
	f32 m_restitution;
	f32 m_density;
	bool m_sensor;

	friend class q3Body;
};

#include "q3Box.inl.hpp"
