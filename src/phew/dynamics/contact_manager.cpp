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

#include "contact_manager.hpp"
#include "../collision/box.hpp"
#include "../debug/render.hpp"
#include "../scene/scene.hpp"
#include "body.hpp"
#include "contact.hpp"

namespace phew {

	ContactManager::ContactManager(Stack* stack)
		: m_stack(stack), m_allocator(sizeof(ContactConstraint), 256), m_broadphase(this) {
		m_contactList = nullptr;
		m_contactCount = 0;
		m_contactListener = nullptr;
	}

	void ContactManager::addContact(Box* A, Box* B) {
		Body* bodyA = A->body;
		Body* bodyB = B->body;
		if (!bodyA->canCollide(bodyB))
			return;

		// Search for existing matching contact
		// Return if found duplicate to avoid duplicate constraints
		// Mark pre-existing duplicates as active
		ContactEdge* edge = A->body->m_contactList;
		while (edge) {
			if (edge->other == bodyB) {
				Box* shapeA = edge->constraint->A;
				Box* shapeB = edge->constraint->B;

				// @TODO: Verify this against Box2D; not sure if this is all we need here
				if ((A == shapeA) && (B == shapeB))
					return;
			}

			edge = edge->next;
		}

		// Create new contact
		ContactConstraint* contact = (ContactConstraint*) m_allocator.allocate();
		contact->A = A;
		contact->B = B;
		contact->bodyA = A->body;
		contact->bodyB = B->body;
		contact->manifold.setPair(A, B);
		contact->m_flags = 0;
		contact->friction = mixFriction(A, B);
		contact->restitution = mixRestitution(A, B);
		contact->manifold.contactCount = 0;

		for (i32 i = 0; i < 8; ++i)
			contact->manifold.contacts[i].warmStarted = 0;

		contact->prev = NULL;
		contact->next = m_contactList;
		if (m_contactList)
			m_contactList->prev = contact;
		m_contactList = contact;

		// Connect A
		contact->edgeA.constraint = contact;
		contact->edgeA.other = bodyB;

		contact->edgeA.prev = NULL;
		contact->edgeA.next = bodyA->m_contactList;
		if (bodyA->m_contactList)
			bodyA->m_contactList->prev = &contact->edgeA;
		bodyA->m_contactList = &contact->edgeA;

		// Connect B
		contact->edgeB.constraint = contact;
		contact->edgeB.other = bodyA;

		contact->edgeB.prev = NULL;
		contact->edgeB.next = bodyB->m_contactList;
		if (bodyB->m_contactList)
			bodyB->m_contactList->prev = &contact->edgeB;
		bodyB->m_contactList = &contact->edgeB;

		bodyA->awake();
		bodyB->awake();

		++m_contactCount;
	}

	void ContactManager::findNewContacts() {
		m_broadphase.updatePairs();
	}

	void ContactManager::removeContact(ContactConstraint* contact) {
		Body* A = contact->bodyA;
		Body* B = contact->bodyB;

		// Remove from A
		if (contact->edgeA.prev)
			contact->edgeA.prev->next = contact->edgeA.next;

		if (contact->edgeA.next)
			contact->edgeA.next->prev = contact->edgeA.prev;

		if (&contact->edgeA == A->m_contactList)
			A->m_contactList = contact->edgeA.next;

		// Remove from B
		if (contact->edgeB.prev)
			contact->edgeB.prev->next = contact->edgeB.next;

		if (contact->edgeB.next)
			contact->edgeB.next->prev = contact->edgeB.prev;

		if (&contact->edgeB == B->m_contactList)
			B->m_contactList = contact->edgeB.next;

		A->awake();
		B->awake();

		// Remove contact from the manager
		if (contact->prev)
			contact->prev->next = contact->next;

		if (contact->next)
			contact->next->prev = contact->prev;

		if (contact == m_contactList)
			m_contactList = contact->next;

		--m_contactCount;

		m_allocator.free(contact);
	}

	void ContactManager::removeContactsFromBody(Body* body) {
		ContactEdge* edge = body->m_contactList;

		while (edge) {
			ContactEdge* next = edge->next;
			removeContact(edge->constraint);
			edge = next;
		}
	}

	void ContactManager::removeFromBroadphase(Body* body) {
		Box* box = body->m_boxes;

		while (box) {
			m_broadphase.removeBox(box);
			box = box->next;
		}
	}

	void ContactManager::testCollisions(void) {
		ContactConstraint* constraint = m_contactList;

		while (constraint) {
			Box* A = constraint->A;
			Box* B = constraint->B;
			Body* bodyA = A->body;
			Body* bodyB = B->body;

			constraint->m_flags &= ~ContactConstraint::eIsland;

			if (!bodyA->isAwake() && !bodyB->isAwake()) {
				constraint = constraint->next;
				continue;
			}

			if (!bodyA->canCollide(bodyB)) {
				ContactConstraint* next = constraint->next;
				removeContact(constraint);
				constraint = next;
				continue;
			}

			// Check if contact should persist
			if (!m_broadphase.testOverlap(A->broadPhaseIndex, B->broadPhaseIndex)) {
				ContactConstraint* next = constraint->next;
				removeContact(constraint);
				constraint = next;
				continue;
			}
			Manifold* manifold = &constraint->manifold;
			Manifold oldManifold = constraint->manifold;
			Vec3 ot0 = oldManifold.tangentVectors[0];
			Vec3 ot1 = oldManifold.tangentVectors[1];
			constraint->solveCollision();
			computeBasis(manifold->normal, manifold->tangentVectors, manifold->tangentVectors + 1);

			for (i32 i = 0; i < manifold->contactCount; ++i) {
				Contact* c = manifold->contacts + i;
				c->tangentImpulse[0] = c->tangentImpulse[1] = c->normalImpulse = 0.0f;
				u8 oldWarmStart = c->warmStarted;
				c->warmStarted = u8(0);

				for (i32 j = 0; j < oldManifold.contactCount; ++j) {
					Contact* oc = oldManifold.contacts + j;
					if (c->fp.key == oc->fp.key) {
						c->normalImpulse = oc->normalImpulse;

						// Attempt to re-project old friction solutions
						Vec3 friction = ot0 * oc->tangentImpulse[0] + ot1 * oc->tangentImpulse[1];
						c->tangentImpulse[0] = dot(friction, manifold->tangentVectors[0]);
						c->tangentImpulse[1] = dot(friction, manifold->tangentVectors[1]);
						c->warmStarted = max(oldWarmStart, u8(oldWarmStart + 1));
						break;
					}
				}
			}

			if (m_contactListener) {
				i32 now_colliding = constraint->m_flags & ContactConstraint::eColliding;
				i32 was_colliding = constraint->m_flags & ContactConstraint::eWasColliding;

				if (now_colliding && !was_colliding)
					m_contactListener->BeginContact(constraint);

				else if (!now_colliding && was_colliding)
					m_contactListener->EndContact(constraint);
			}

			constraint = constraint->next;
		}
	}

	void ContactManager::renderContacts(Render* render) const {
		const ContactConstraint* contact = m_contactList;

		while (contact) {
			const Manifold* m = &contact->manifold;

			if (!(contact->m_flags & ContactConstraint::eColliding)) {
				contact = contact->next;
				continue;
			}

			for (i32 j = 0; j < m->contactCount; ++j) {
				const Contact* c = m->contacts + j;
				f32 blue = (f32) (255 - c->warmStarted) / 255.0f;
				f32 red = 1.0f - blue;
				render->setScale(10.0f, 10.0f, 10.0f);
				render->setColor(red, blue, blue);
				render->setPosition(c->position.x, c->position.y, c->position.z);
				render->drawPoint();

				if (m->A->body->isAwake())
					render->setColor(1.0f, 1.0f, 1.0f);
				else
					render->setColor(0.2f, 0.2f, 0.2f);

				render->setPosition(c->position.x, c->position.y, c->position.z);
				render->drawLine(
					c->position.x + m->normal.x * 0.5f,
					c->position.y + m->normal.y * 0.5f,
					c->position.z + m->normal.z * 0.5f);
			}

			contact = contact->next;
		}

		render->setScale(1.0f, 1.0f, 1.0f);
	}

}