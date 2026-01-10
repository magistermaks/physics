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

#include "../debug/render.hpp"
#include "../math/mat3.hpp"
#include "../math/transform.hpp"
#include "../math/vec3.hpp"

namespace phew {

	struct MassData {
		Mat3 inertia;
		Vec3 center;
		f32 mass;
	};

	struct Box {
		Transform local;
		Vec3 e; // extent, as in the extent of each OBB axis

		Box* next;
		class Body* body;
		f32 friction;
		f32 restitution;
		f32 density;
		i32 broadPhaseIndex;
		mutable void* userData;
		mutable bool sensor;

		void setUserdata(void* data) const;
		void* getUserdata() const;
		void setSensor(bool isSensor);

		bool testPoint(const Transform& tx, const Vec3& p) const;
		bool raycast(const Transform& tx, RaycastData* raycast) const;
		void computeAABB(const Transform& tx, AABB* aabb) const;
		void computeMass(MassData* md) const;
		void render(const Transform& tx, bool awake, Render* render) const;
	};

	class BoxDef {
		public:

			BoxDef() {
				// Common default values
				m_friction = 0.4f;
				m_restitution = 0.2f;
				m_density = 1.0f;
				m_sensor = false;
			}

			void set(const Transform& tx, const Vec3& extents);

			void setFriction(f32 friction);
			void setRestitution(f32 restitution);
			void setDensity(f32 density);
			void setSensor(bool sensor);

		private:

			Transform m_tx;
			Vec3 m_e;

			f32 m_friction;
			f32 m_restitution;
			f32 m_density;
			bool m_sensor;

			friend class Body;
	};

#include "box_inline.hpp"

}