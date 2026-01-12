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

#include <stdlib.h>

#include "../collision/box.hpp"
#include "../dynamics/body.hpp"
#include "../dynamics/contact.hpp"
#include "../dynamics/contact_solver.hpp"
#include "../dynamics/island.hpp"
#include "scene.hpp"

namespace phew {

	Scene::Scene(f32 dt, const Vec3& gravity, i32 iterations)
		: m_contactManager(&m_stack),
		m_boxAllocator(sizeof(Box), 256),
		m_bodyCount(0),
		m_bodyList(nullptr),
		m_gravity(gravity),
		m_dt(dt),
		m_iterations(iterations),
		m_newBox(false),
		m_allowSleep(true),
		m_enableFriction(true) {
	}

	Scene::~Scene() {
		shutdown();
	}

	void Scene::step() {

		m_anyAwake = false;

		if (m_newBox) {
			m_contactManager.m_broadphase.updatePairs();
			m_newBox = false;
			m_anyAwake = true;
		}

		m_contactManager.testCollisions();

		for (Body* body = m_bodyList; body; body = body->m_next) {
			body->m_flags &= ~Body::eIsland;
		}

		// Size the stack island, pick worst case size
		m_stack.reserve(sizeof(Body*) * m_bodyCount + sizeof(VelocityState) * m_bodyCount + sizeof(ContactConstraint*) * m_contactManager.m_contactCount + sizeof(ContactConstraintState) * m_contactManager.m_contactCount + sizeof(Body*) * m_bodyCount);

		Island island;
		island.m_bodyCapacity = m_bodyCount;
		island.m_contactCapacity = m_contactManager.m_contactCount;
		island.m_bodies = m_stack.alloc<Body*>(m_bodyCount);
		island.m_velocities = m_stack.alloc<VelocityState>(m_bodyCount);
		island.m_contacts = m_stack.alloc<ContactConstraint*>(island.m_contactCapacity);
		island.m_contactStates = m_stack.alloc<ContactConstraintState>(island.m_contactCapacity);
		island.m_allowSleep = m_allowSleep;
		island.m_enableFriction = m_enableFriction;
		island.m_bodyCount = 0;
		island.m_contactCount = 0;
		island.m_dt = m_dt;
		island.m_gravity = m_gravity;
		island.m_iterations = m_iterations;

		// Build each active island and then solve each built island
		i32 stackSize = m_bodyCount;
		Body** stack = m_stack.alloc<Body*>(stackSize);

		for (Body* seed = m_bodyList; seed; seed = seed->m_next) {

			// Seed cannot be a part of an island already
			if (seed->m_flags & Body::eIsland) continue;

			// Seed must be awake
			if (!(seed->m_flags & Body::eAwake)) continue;

			// Seed cannot be a static body in order to keep islands
			// as small as possible
			if (seed->m_flags & Body::eStatic) continue;

			i32 stackCount = 0;
			stack[stackCount++] = seed;
			island.m_bodyCount = 0;
			island.m_contactCount = 0;

			// Mark seed as apart from island
			seed->m_flags |= Body::eIsland;

			// Perform DFS on constraint graph
			while (stackCount > 0) {
				// Decrement stack to implement iterative backtracking
				Body* body = stack[--stackCount];
				island.add(body);

				// Awaken all bodies connected to the island
				body->awake();

				// Do not search across static bodies to keep island
				// formations as small as possible, however the static
				// body itself should be a part of the island in order
				// to properly represent a full contact
				if (body->m_flags & Body::eStatic) {
					continue;
				}

				// Search all contacts connected to this body
				for (ContactEdge* edge = body->m_contactList; edge; edge = edge->next) {
					ContactConstraint* contact = edge->constraint;

					// Skip contacts that have been added to an island already
					if (contact->m_flags & ContactConstraint::eIsland) continue;

					// Can safely skip this contact if it didn't actually collide with anything
					if (!(contact->m_flags & ContactConstraint::eColliding)) continue;

					// Skip sensors
					if (contact->A->sensor || contact->B->sensor) continue;

					// Mark island flag and add to island
					contact->m_flags |= ContactConstraint::eIsland;
					island.add(contact);

					// Attempt to add the other body in the contact to the island
					// to simulate contact awakening propogation
					Body* other = edge->other;
					if (other->m_flags & Body::eIsland) continue;

					assert(stackCount < stackSize);

					stack[stackCount++] = other;
					other->m_flags |= Body::eIsland;
				}
			}

			assert(island.m_bodyCount != 0);

			island.initialize();
			island.solve();

			// Reset all static island flags
			// This allows static bodies to participate in other island formations
			for (i32 i = 0; i < island.m_bodyCount; i++) {
				Body* body = island.m_bodies[i];

				if (body->m_flags & Body::eStatic) {
					body->m_flags &= ~Body::eIsland;
				}
			}
		}

		m_stack.free(stack);
		m_stack.free(island.m_contactStates);
		m_stack.free(island.m_contacts);
		m_stack.free(island.m_velocities);
		m_stack.free(island.m_bodies);

		// Update the broadphase AABBs
		for (Body* body = m_bodyList; body; body = body->m_next) {
			if (body->m_flags & Body::eStatic) continue;
			body->synchronizeProxies();
		}

		// Look for new contacts
		m_contactManager.findNewContacts();

		// Clear all forces
		for (Body* body = m_bodyList; body; body = body->m_next) {
			m_anyAwake |= (body->m_flags & Body::eAwake);
			loadIdentity(body->m_force);
			loadIdentity(body->m_torque);
		}
	}

	void Scene::runUntilStable() {
		while (true) {
			step();

			if (!isAnyAwake()) {
				return;
			}
		}
	}

	bool Scene::isAnyAwake() const {
		return m_anyAwake;
	}

	Body* Scene::createBody(const BodyDef& def) {
		Body* body = (Body*) m_heap.allocate(sizeof(Body));
		new (body) Body(def, this);

		// Add body to scene bodyList
		body->m_prev = nullptr;
		body->m_next = m_bodyList;

		if (m_bodyList) {
			m_bodyList->m_prev = body;
		}

		m_bodyList = body;
		m_bodyCount ++;

		return body;
	}

	void Scene::removeBody(Body* body) {
		assert(m_bodyCount > 0);

		m_contactManager.removeContactsFromBody(body);

		body->removeAllBoxes();

		// Remove body from scene bodyList
		if (body->m_next)
			body->m_next->m_prev = body->m_prev;

		if (body->m_prev)
			body->m_prev->m_next = body->m_next;

		if (body == m_bodyList)
			m_bodyList = body->m_next;

		--m_bodyCount;

		m_heap.free(body);
	}

	void Scene::removeAllBodies() {
		Body* body = m_bodyList;

		while (body) {
			Body* next = body->m_next;

			body->removeAllBoxes();

			m_heap.free(body);

			body = next;
		}

		m_bodyList = NULL;
	}

	void Scene::setAllowSleep(bool allowSleep) {
		m_allowSleep = allowSleep;

		if (!allowSleep) {
			for (Body* body = m_bodyList; body; body = body->m_next)
				body->awake();
		}
	}

	void Scene::setIterations(i32 iterations) {
		m_iterations = max(1, iterations);
	}

	void Scene::setEnableFriction(bool enabled) {
		m_enableFriction = enabled;
	}

	void Scene::render(Render* render) const {
		Body* body = m_bodyList;

		while (body) {
			body->render(render);
			body = body->m_next;
		}

		m_contactManager.renderContacts(render);
		// m_contactManager.m_broadphase.m_tree.Render( render );
	}

	Vec3 Scene::setGravity() const {
		return m_gravity;
	}

	void Scene::setGravity(const Vec3& gravity) {
		m_gravity = gravity;
	}

	void Scene::shutdown() {
		removeAllBodies();

		m_boxAllocator.clear();
	}

	void Scene::setContactListener(ContactListener* listener) {
		m_contactManager.m_contactListener = listener;
	}

	void Scene::queryAABB(QueryCallback* cb, const AABB& aabb) const {
		struct SceneQueryWrapper {
			bool treeCallBack(i32 id) {
				AABB aabb;
				Box* box = (Box*) broadPhase->m_tree.getUserData(id);

				box->computeAABB(box->body->getTransform(), &aabb);

				if (AABBtoAABB(m_aabb, aabb)) {
					return cb->ReportShape(box);
				}

				return true;
			}

			QueryCallback* cb;
			const BroadPhase* broadPhase;
			AABB m_aabb;
		};

		SceneQueryWrapper wrapper;
		wrapper.m_aabb = aabb;
		wrapper.broadPhase = &m_contactManager.m_broadphase;
		wrapper.cb = cb;
		m_contactManager.m_broadphase.m_tree.query(&wrapper, aabb);
	}

	void Scene::queryPoint(QueryCallback* cb, const Vec3& point) const {
		struct SceneQueryWrapper {
			bool treeCallBack(i32 id) {
				Box* box = (Box*) broadPhase->m_tree.getUserData(id);

				if (box->testPoint(box->body->getTransform(), m_point)) {
					cb->ReportShape(box);
				}

				return true;
			}

			QueryCallback* cb;
			const BroadPhase* broadPhase;
			Vec3 m_point;
		};

		SceneQueryWrapper wrapper;
		wrapper.m_point = point;
		wrapper.broadPhase = &m_contactManager.m_broadphase;
		wrapper.cb = cb;
		constexpr f32 k_fattener = 0.5f;
		Vec3 v(k_fattener, k_fattener, k_fattener);
		AABB aabb;
		aabb.min = point - v;
		aabb.max = point + v;
		m_contactManager.m_broadphase.m_tree.query(&wrapper, aabb);
	}

	void Scene::raycast(QueryCallback* cb, RaycastData& rayCast) const {
		struct SceneQueryWrapper {
			bool treeCallBack(i32 id) {
				Box* box = (Box*) broadPhase->m_tree.getUserData(id);

				if (box->raycast(box->body->getTransform(), m_rayCast)) {
					return cb->ReportShape(box);
				}

				return true;
			}

			QueryCallback* cb;
			const BroadPhase* broadPhase;
			RaycastData* m_rayCast;
		};

		SceneQueryWrapper wrapper;
		wrapper.m_rayCast = &rayCast;
		wrapper.broadPhase = &m_contactManager.m_broadphase;
		wrapper.cb = cb;
		m_contactManager.m_broadphase.m_tree.query(&wrapper, rayCast);
	}

	void Scene::dump(FILE* file) const {
		fprintf(file, "// Ensure 64/32-bit memory compatability with the dump contents\n");
		fprintf(file, "assert( sizeof( int* ) == %lu );\n", sizeof(int*));
		fprintf(file, "scene.setGravity( Vec3( %.15lf, %.15lf, %.15lf ) );\n", m_gravity.x, m_gravity.y, m_gravity.z);
		fprintf(file, "scene.setAllowSleep( %s );\n", m_allowSleep ? "true" : "false");
		fprintf(file, "scene.setEnableFriction( %s );\n", m_enableFriction ? "true" : "false");

		fprintf(file, "Body** bodies = (Body**)memAlloc( sizeof( Body* ) * %d );\n", m_bodyCount);

		i32 i = 0;
		for (Body* body = m_bodyList; body; body = body->m_next, ++i) {
			body->dump(file, i);
		}

		fprintf(file, "memFree( bodies );\n");
	}

}