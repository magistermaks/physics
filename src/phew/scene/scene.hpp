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

#include "../common/memory.hpp"
#include "../common/settings.hpp"
#include "../dynamics/contact_manager.hpp"

namespace phew {

	class Body;
	struct BodyDef;
	struct ContactConstraint;
	class Render;
	struct Island;

	// This listener is used to gather information about two shapes colliding. This
	// can be used for game logic and sounds. Physics objects created in these
	// callbacks will not be reported until the following frame. These callbacks
	// can be called frequently, so make them efficient.
	class ContactListener {
		public:

			virtual ~ContactListener() {
			}

			virtual void BeginContact(const ContactConstraint* contact) = 0;
			virtual void EndContact(const ContactConstraint* contact) = 0;
	};

	// This class represents general queries for points, AABBs and Raycasting.
	// ReportShape is called the moment a valid shape is found. The return
	// value of ReportShape controls whether to continue or stop the query.
	// By returning only true, all shapes that fulfill the query will be re-
	// ported.
	class QueryCallback {
		public:

			virtual ~QueryCallback() {
			}

			virtual bool ReportShape(Box* box) = 0;
	};

	class Scene {
		public:

			Scene(f32 dt, const Vec3& gravity = Vec3(0.0f, -9.8f, 0.0f), i32 iterations = 20);
			~Scene();

			// Run the simulation forward in time by dt (fixed timestep). Variable
			// timestep is not supported.
			void step();

			/**
			 * Run the simulation until all the objects
			 * stop moving and are set asleep.
			 */
			void runUntilStable();

			/**
			 * Check until all objects in the scene
			 * are asleep.
			 */
			bool isAnyAwake() const;

			// Construct a new rigid body. The BodyDef can be reused at the user's
			// discretion, as no reference to the BodyDef is kept.
			Body* createBody(const BodyDef& def);

			// Frees a body, removes all shapes associated with the body and frees
			// all shapes and contacts associated and attached to this body.
			void removeBody(Body* body);
			void removeAllBodies();

			// Enables or disables rigid body sleeping. Sleeping is an effective CPU
			// optimization where bodies are put to sleep if they don't move much.
			// Sleeping bodies sit in memory without being updated, until the are
			// touched by something that wakes them up. The default is enabled.
			void setAllowSleep(bool allowSleep);

			// Increasing the iteration count increases the CPU cost of simulating
			// Scene.Step(). Decreasing the iterations makes the simulation less
			// realistic (convergent). A good iteration number range is 5 to 20.
			// Only positive numbers are accepted. Non-positive and negative
			// inputs set the iteration count to 1.
			void setIterations(i32 iterations);

			// Friction occurs when two rigid bodies have shapes that slide along one
			// another. The friction force resists this sliding motion.
			void setEnableFriction(bool enabled);

			// Render the scene with an interpolated time between the last frame and
			// the current simulation step.
			void render(Render* render) const;

			// Gets and sets the global gravity vector used during integration
			Vec3 setGravity() const;
			void setGravity(const Vec3& gravity);

			// Removes all bodies from the scene.
			void shutdown();

			// Sets the listener to report collision start/end. Provides the user
			// with a pointer to an contactConstraint. The contactConstraint
			// holds pointers to the two shapes involved in a collision, and the
			// two bodies connected to each shape. The contactListener will be
			// called very often, so it is recommended for the funciton to be very
			// efficient. Provide a NULL pointer to remove the previously set
			// listener.
			void setContactListener(ContactListener* listener);

			// Query the world to find any shapes that can potentially intersect
			// the provided AABB. This works by querying the broadphase with an
			// AAABB -- only *potential* intersections are reported. Perhaps the
			// user might use lmDistance as fine-grained collision detection.
			void queryAABB(QueryCallback* cb, const AABB& aabb) const;

			// Query the world to find any shapes intersecting a world space point.
			void queryPoint(QueryCallback* cb, const Vec3& point) const;

			// Query the world to find any shapes intersecting a ray.
			void raycast(QueryCallback* cb, RaycastData& rayCast) const;

			// Dump all rigid bodies and shapes into a log file. The log can be
			// used as C++ code to re-create an initial scene setup. Contacts
			// are *not* logged, meaning any cached resolution solutions will
			// not be saved to the log file. This means the log file will be most
			// accurate when dumped upon scene initialization, instead of mid-
			// simulation.
			void dump(FILE* file) const;

		private:

			ContactManager m_contactManager;
			PagedAllocator m_boxAllocator;

			bool m_anyAwake = false;
			i32 m_bodyCount;
			Body* m_bodyList;

			Stack m_stack;
			Heap m_heap;

			Vec3 m_gravity;
			f32 m_dt;
			i32 m_iterations;

			bool m_newBox;
			bool m_allowSleep;
			bool m_enableFriction;

			friend class Body;
	};

}