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

#include <cstdio>

#include "../math/math.hpp"
#include "../math/transform.hpp"

namespace phew {

	class Scene;
	struct BodyDef;
	class BoxDef;
	struct ContactEdge;
	class Render;
	struct Box;

	enum BodyType {
		eStaticBody,
		eDynamicBody,
		eKinematicBody
	};

	class Body {
		public:

			// Adds a box to this body. Boxes are all defined in local space
			// of their owning body. Boxes cannot be defined relative to one
			// another. The body will recalculate its mass values. No contacts
			// will be created until the next Scene::Step( ) call.
			const Box* addBox(const BoxDef& def);

			// Removes this box from the body and broadphase. Forces the body
			// to recompute its mass if the body is dynamic. Frees the memory
			// pointed to by the box pointer.
			void removeBox(const Box* box);

			// Removes all boxes from this body and the broadphase.
			void removeAllBoxes();

			void applyLinearForce(const Vec3& force);
			void applyForceAtWorldPoint(const Vec3& force, const Vec3& point);
			void applyLinearImpulse(const Vec3& impulse);
			void applyLinearImpulseAtWorldPoint(const Vec3& impulse, const Vec3& point);
			void applyTorque(const Vec3& torque);
			void awake();
			void sleep();
			bool isAwake() const;
			f32 getGravityScale() const;
			void setGravityScale(f32 scale);
			const Vec3 getLocalPoint(const Vec3& p) const;
			const Vec3 getLocalVector(const Vec3& v) const;
			const Vec3 getWorldPoint(const Vec3& p) const;
			const Vec3 getWorldVector(const Vec3& v) const;
			const Vec3 getLinearVelocity() const;
			const Vec3 getVelocityAtWorldPoint(const Vec3& p) const;
			void setLinearVelocity(const Vec3& v);
			const Vec3 getAngularVelocity() const;
			void setAngularVelocity(const Vec3 v);
			bool canCollide(const Body* other) const;
			const Transform getTransform() const;
			i32 getFlags() const;
			void setLayers(i32 layers);
			i32 getLayers() const;
			const Quaternion getQuaternion() const;
			void* getUserData() const;

			void setLinearDamping(f32 damping);
			f32 getLinearDamping() const;
			void setAngularDamping(f32 damping);
			f32 getAngularDamping() const;

			// Manipulating the transformation of a body manually will result in
			// non-physical behavior. Contacts are updated upon the next call to
			// Scene::Step(). Parameters are in world space. All body types
			// can be updated.
			void setTransform(const Vec3& position);
			void setTransform(const Vec3& position, const Vec3& axis, f32 angle);

			// Used for debug rendering lines, triangles and basic lighting
			void render(Render* render) const;

			// Dump this rigid body and its shapes into a log file. The log can be
			// used as C++ code to re-create an initial scene setup.
			void dump(FILE* file, i32 index) const;

			f32 getMass() const;
			f32 getInvMass() const;

		private:

			// m_flags
			enum {
				eAwake = 0x001,
				eActive = 0x002,
				eAllowSleep = 0x004,
				eIsland = 0x010,
				eStatic = 0x020,
				eDynamic = 0x040,
				eKinematic = 0x080,
				eLockAxisX = 0x100,
				eLockAxisY = 0x200,
				eLockAxisZ = 0x400,
			};

			Mat3 m_invInertiaModel;
			Mat3 m_invInertiaWorld;
			f32 m_mass;
			f32 m_invMass;
			Vec3 m_linearVelocity;
			Vec3 m_angularVelocity;
			Vec3 m_force;
			Vec3 m_torque;
			Transform m_tx;
			Quaternion m_q;
			Vec3 m_localCenter;
			Vec3 m_worldCenter;
			f32 m_sleepTime;
			f32 m_gravityScale;
			i32 m_layers;
			i32 m_flags;

			Box* m_boxes;
			void* m_userData;
			Scene* m_scene;
			Body* m_next;
			Body* m_prev;
			i32 m_islandIndex;

			f32 m_linearDamping;
			f32 m_angularDamping;

			ContactEdge* m_contactList;

			friend class Scene;
			friend struct Manifold;
			friend class ContactManager;
			friend struct Island;
			friend struct ContactSolver;

			Body(const BodyDef& def, Scene* scene);

			void CalculateMassData();
			void SynchronizeProxies();
	};

	struct BodyDef {
		BodyDef() {
			// Set all initial positions/velocties to zero
			loadIdentity(axis);
			angle = 0.0f;
			loadIdentity(position);
			loadIdentity(linearVelocity);
			loadIdentity(angularVelocity);

			// Usually a gravity scale of 1 is the best
			gravityScale = 1.0f;

			// Common default values
			bodyType = eStaticBody;
			layers = 0x000000001;
			userData = nullptr;
			allowSleep = true;
			awake = true;
			active = true;
			lockAxisX = false;
			lockAxisY = false;
			lockAxisZ = false;

			linearDamping = 0.0f;
			angularDamping = 0.1f;
		}

		Vec3 axis;			// Initial world transformation.
		f32 angle;				// Initial world transformation. Radians.
		Vec3 position;		// Initial world transformation.
		Vec3 linearVelocity;	// Initial linear velocity in world space.
		Vec3 angularVelocity; // Initial angular velocity in world space.
		f32 gravityScale;		// Convenient scale values for gravity x, y and z directions.
		i32 layers;				// Bitmask of collision layers. Bodies matching at least one layer can collide.
		void* userData;			// Use to store application specific data.

		f32 linearDamping;
		f32 angularDamping;

		// Static, dynamic or kinematic. Dynamic bodies with zero mass are defaulted
		// to a mass of 1. Static bodies never move or integrate, and are very CPU
		// efficient. Static bodies have infinite mass. Kinematic bodies have
		// infinite mass, but *do* integrate and move around. Kinematic bodies do not
		// resolve any collisions.
		BodyType bodyType;

		bool allowSleep; // Sleeping lets a body assume a non-moving state. Greatly reduces CPU usage.
		bool awake;		 // Initial sleep state. True means awake.
		bool active;	 // A body can start out inactive and just sits in memory.
		bool lockAxisX;	 // Locked rotation on the x axis.
		bool lockAxisY;	 // Locked rotation on the y axis.
		bool lockAxisZ;	 // Locked rotation on the z axis.
	};

}