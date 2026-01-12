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

#include "body.hpp"
#include "../broadphase/broadphase.hpp"
#include "../collision/box.hpp"
#include "../scene/scene.hpp"
#include "contact.hpp"

namespace phew {

	Body::Body(const BodyDef& def, Scene* scene) {
		m_linearVelocity = def.linearVelocity;
		m_angularVelocity = def.angularVelocity;
		loadIdentity(m_force);
		loadIdentity(m_torque);
		m_q.set(normalize(def.axis), def.angle);
		m_tx.rotation = m_q.toMat3();
		m_tx.position = def.position;
		m_sleepTime = 0.0f;
		m_gravityScale = def.gravityScale;
		m_layers = def.layers;
		m_userData = def.userData;
		m_scene = scene;
		m_flags = 0;
		m_linearDamping = def.linearDamping;
		m_angularDamping = def.angularDamping;

		bool initialAwake = false;

		if (def.bodyType == eDynamicBody) {
			m_flags |= Body::eDynamic;
			initialAwake = def.awake;
		} else {
			if (def.bodyType == eStaticBody) {
				m_flags |= Body::eStatic;
				loadIdentity(m_linearVelocity);
				loadIdentity(m_angularVelocity);
				loadIdentity(m_force);
				loadIdentity(m_torque);
			}

			else if (def.bodyType == eKinematicBody) {
				m_flags |= Body::eKinematic;
				initialAwake = def.awake;
			}
		}

		if (def.allowSleep) m_flags |= eAllowSleep;
		if (initialAwake) m_flags |= eAwake;
		if (def.active) m_flags |= eActive;
		if (def.lockAxisX) m_flags |= eLockAxisX;
		if (def.lockAxisY) m_flags |= eLockAxisY;
		if (def.lockAxisZ) m_flags |= eLockAxisZ;

		m_boxes = nullptr;
		m_contactList = nullptr;
	}

	const Box* Body::addBox(const BoxDef& def) {
		AABB aabb;
		Box* box = (Box*) m_scene->m_heap.allocate(sizeof(Box));
		box->local = def.m_transform;
		box->e = def.m_extents;
		box->next = m_boxes;
		m_boxes = box;
		box->computeAABB(m_tx, &aabb);

		box->body = this;
		box->friction = def.m_friction;
		box->restitution = def.m_restitution;
		box->density = def.m_density;
		box->sensor = def.m_sensor;

		calculateMassData();

		m_scene->m_contactManager.m_broadphase.insertBox(box, aabb);
		m_scene->m_newBox = true;

		return box;
	}

	void Body::removeBox(const Box* box) {
		assert(box);
		assert(box->body == this);

		Box* node = m_boxes;

		bool found = false;
		if (node == box) {
			m_boxes = node->next;
			found = true;
		}

		else {
			while (node) {
				if (node->next == box) {
					node->next = box->next;
					found = true;
					break;
				}

				node = node->next;
			}
		}

		// This shape was not connected to this body.
		assert(found);

		// Remove all contacts associated with this shape
		ContactEdge* edge = m_contactList;
		while (edge) {
			ContactConstraint* contact = edge->constraint;
			edge = edge->next;

			Box* A = contact->A;
			Box* B = contact->B;

			if (box == A || box == B)
				m_scene->m_contactManager.removeContact(contact);
		}

		m_scene->m_contactManager.m_broadphase.removeBox(box);

		calculateMassData();

		m_scene->m_heap.free((void*) box);
	}

	void Body::removeAllBoxes() {
		while (m_boxes) {
			Box* next = m_boxes->next;

			m_scene->m_contactManager.m_broadphase.removeBox(m_boxes);
			m_scene->m_heap.free((void*) m_boxes);

			m_boxes = next;
		}

		m_scene->m_contactManager.removeContactsFromBody(this);
	}

	void Body::applyLinearForce(const Vec3& force) {
		m_force += force * m_mass;

		awake();
	}

	void Body::applyForceAtWorldPoint(const Vec3& force, const Vec3& point) {
		m_force += force * m_mass;
		m_torque += cross(point - m_worldCenter, force);

		awake();
	}

	void Body::applyLinearImpulse(const Vec3& impulse) {
		m_linearVelocity += impulse * m_invMass;

		awake();
	}

	void Body::applyLinearImpulseAtWorldPoint(const Vec3& impulse, const Vec3& point) {
		m_linearVelocity += impulse * m_invMass;
		m_angularVelocity += m_invInertiaWorld * cross(point - m_worldCenter, impulse);

		awake();
	}

	void Body::applyTorque(const Vec3& torque) {
		m_torque += torque;
	}

	void Body::awake() {
		if (m_flags & eStatic) {
			return;
		}

		if (!(m_flags & eAwake)) {
			m_flags |= eAwake;
			m_sleepTime = 0.0f;
		}
	}

	void Body::sleep() {
		m_flags &= ~eAwake;
		m_sleepTime = 0.0f;
		loadIdentity(m_linearVelocity);
		loadIdentity(m_angularVelocity);
		loadIdentity(m_force);
		loadIdentity(m_torque);
	}

	bool Body::isAwake() const {
		return m_flags & eAwake ? true : false;
	}

	f32 Body::getMass() const {
		return m_mass;
	}

	f32 Body::getInvMass() const {
		return m_invMass;
	}

	f32 Body::getGravityScale() const {
		return m_gravityScale;
	}

	void Body::setGravityScale(f32 scale) {
		m_gravityScale = scale;
	}

	Vec3 Body::getLocalPoint(const Vec3& p) const {
		return mult(m_tx, p);
	}

	Vec3 Body::getLocalVector(const Vec3& v) const {
		return mult(m_tx.rotation, v);
	}

	Vec3 Body::getWorldPoint(const Vec3& p) const {
		return mul(m_tx, p);
	}

	Vec3 Body::getWorldVector(const Vec3& v) const {
		return mul(m_tx.rotation, v);
	}

	Vec3 Body::getLinearVelocity() const {
		return m_linearVelocity;
	}

	Vec3 Body::getVelocityAtWorldPoint(const Vec3& p) const {
		Vec3 directionToPoint = p - m_worldCenter;
		Vec3 relativeAngularVel = cross(m_angularVelocity, directionToPoint);

		return m_linearVelocity + relativeAngularVel;
	}

	void Body::setLinearVelocity(const Vec3& v) {
		// Velocity of static bodies cannot be adjusted
		if (m_flags & eStatic)
			assert(false);

		if (dot(v, v) > 0.0f) {
			awake();
		}

		m_linearVelocity = v;
	}

	Vec3 Body::getAngularVelocity() const {
		return m_angularVelocity;
	}

	void Body::setAngularVelocity(Vec3 v) {
		// Velocity of static bodies cannot be adjusted
		if (m_flags & eStatic)
			assert(false);

		if (dot(v, v) > 0.0f) {
			awake();
		}

		m_angularVelocity = v;
	}

	bool Body::canCollide(const Body* other) const {
		if (this == other)
			return false;

		// Every collision must have at least one dynamic body involved
		if (!(m_flags & eDynamic) && !(other->m_flags & eDynamic)) return false;
		if (!(m_layers & other->m_layers)) return false;

		return true;
	}

	Transform Body::getTransform() const {
		return m_tx;
	}

	void Body::setTransform(const Vec3& position) {
		m_worldCenter = position;

		synchronizeProxies();
	}

	void Body::setTransform(const Vec3& position, const Vec3& axis, f32 angle) {
		m_worldCenter = position;
		m_q.set(axis, angle);
		m_tx.rotation = m_q.toMat3();

		synchronizeProxies();
	}

	i32 Body::getFlags() const {
		return m_flags;
	}

	void Body::setLayers(i32 layers) {
		m_layers = layers;
	}

	i32 Body::getLayers() const {
		return m_layers;
	}

	Quaternion Body::getQuaternion() const {
		return m_q;
	}

	void* Body::getUserData() const {
		return m_userData;
	}

	void Body::setLinearDamping(f32 damping) {
		m_linearDamping = damping;
	}

	f32 Body::getLinearDamping() const {
		return m_linearDamping;
	}

	void Body::setAngularDamping(f32 damping) {
		m_angularDamping = damping;
	}

	f32 Body::getAngularDamping() const {
		return m_angularDamping;
	}

	void Body::render(Render* render) const {
		bool awake = isAwake();
		Box* box = m_boxes;

		while (box) {
			box->render(m_tx, awake, render);
			box = box->next;
		}
	}

	void Body::dump(FILE* file, i32 index) const {
		fprintf(file, "{\n");
		fprintf(file, "\tBodyDef bd;\n");

		switch (m_flags & (eStatic | eDynamic | eKinematic)) {
			case eStatic:
				fprintf(file, "\tbd.bodyType = BodyType( %d );\n", eStaticBody);
				break;

			case eDynamic:
				fprintf(file, "\tbd.bodyType = BodyType( %d );\n", eDynamicBody);
				break;

			case eKinematic:
				fprintf(file, "\tbd.bodyType = BodyType( %d );\n", eKinematicBody);
				break;
		}

		fprintf(file, "\tbd.position.set( f32( %.15lf ), f32( %.15lf ), f32( %.15lf ) );\n", m_tx.position.x, m_tx.position.y, m_tx.position.z);
		Vec3 axis;
		f32 angle;
		m_q.toAxisAngle(&axis, &angle);
		fprintf(file, "\tbd.axis.set( f32( %.15lf ), f32( %.15lf ), f32( %.15lf ) );\n", axis.x, axis.y, axis.z);
		fprintf(file, "\tbd.angle = f32( %.15lf );\n", angle);
		fprintf(file, "\tbd.linearVelocity.set( f32( %.15lf ), f32( %.15lf ), f32( %.15lf ) );\n", m_linearVelocity.x, m_linearVelocity.y, m_linearVelocity.z);
		fprintf(file, "\tbd.angularVelocity.set( f32( %.15lf ), f32( %.15lf ), f32( %.15lf ) );\n", m_angularVelocity.x, m_angularVelocity.y, m_angularVelocity.z);
		fprintf(file, "\tbd.gravityScale = f32( %.15lf );\n", m_gravityScale);
		fprintf(file, "\tbd.layers = %d;\n", m_layers);
		fprintf(file, "\tbd.allowSleep = bool( %d );\n", m_flags & eAllowSleep);
		fprintf(file, "\tbd.awake = bool( %d );\n", m_flags & eAwake);
		fprintf(file, "\tbd.lockAxisX = bool( %d );\n", m_flags & eLockAxisX);
		fprintf(file, "\tbd.lockAxisY = bool( %d );\n", m_flags & eLockAxisY);
		fprintf(file, "\tbd.lockAxisZ = bool( %d );\n", m_flags & eLockAxisZ);
		fprintf(file, "\tbodies[ %d ] = scene.createBody( bd );\n\n", index);

		Box* box = m_boxes;

		while (box) {
			fprintf(file, "\t{\n");
			fprintf(file, "\t\tBoxDef sd;\n");
			fprintf(file, "\t\tsd.setFriction( f32( %.15lf ) );\n", box->friction);
			fprintf(file, "\t\tsd.setRestitution( f32( %.15lf ) );\n", box->restitution);
			fprintf(file, "\t\tsd.setDensity( f32( %.15lf ) );\n", box->density);
			i32 sensor = (int) box->sensor;
			fprintf(file, "\t\tsd.setSensor( bool( %d ) );\n", sensor);
			fprintf(file, "\t\tTransform boxTx;\n");
			Transform boxTx = box->local;
			Vec3 xAxis = boxTx.rotation.ex;
			Vec3 yAxis = boxTx.rotation.ey;
			Vec3 zAxis = boxTx.rotation.ez;
			fprintf(file, "\t\tVec3 xAxis( f32( %.15lf ), f32( %.15lf ), f32( %.15lf ) );\n", xAxis.x, xAxis.y, xAxis.z);
			fprintf(file, "\t\tVec3 yAxis( f32( %.15lf ), f32( %.15lf ), f32( %.15lf ) );\n", yAxis.x, yAxis.y, yAxis.z);
			fprintf(file, "\t\tVec3 zAxis( f32( %.15lf ), f32( %.15lf ), f32( %.15lf ) );\n", zAxis.x, zAxis.y, zAxis.z);
			fprintf(file, "\t\tboxTx.rotation.setRows( xAxis, yAxis, zAxis );\n");
			fprintf(file, "\t\tboxTx.position.set( f32( %.15lf ), f32( %.15lf ), f32( %.15lf ) );\n", boxTx.position.x, boxTx.position.y, boxTx.position.z);
			fprintf(file, "\t\tsd.set( boxTx, Vec3( f32( %.15lf ), f32( %.15lf ), f32( %.15lf ) ) );\n", box->e.x * 2.0f, box->e.y * 2.0f, box->e.z * 2.0f);
			fprintf(file, "\t\tbodies[ %d ]->AddBox( sd );\n", index);
			fprintf(file, "\t}\n");
			box = box->next;
		}

		fprintf(file, "}\n\n");
	}

	void Body::calculateMassData() {
		Mat3 inertia = diagonal(0);
		m_invInertiaModel = diagonal(0);
		m_invInertiaWorld = diagonal(0);
		m_invMass = 0.0f;
		m_mass = 0.0f;
		f32 mass = 0.0f;

		if (m_flags & eStatic || m_flags & eKinematic) {
			loadIdentity(m_localCenter);
			m_worldCenter = m_tx.position;
			return;
		}

		Vec3 lc;
		loadIdentity(lc);

		for (Box* box = m_boxes; box; box = box->next) {
			if (box->density == 0.0f)
				continue;

			MassData md;
			box->computeMass(&md);
			mass += md.mass;
			inertia += md.inertia;
			lc += md.center * md.mass;
		}

		if (mass > 0.0f) {
			m_mass = mass;
			m_invMass = 1.0f / mass;
			lc *= m_invMass;
			Mat3 mi;
			loadIdentity(mi);
			inertia -= (mi * dot(lc, lc) - outerProduct(lc, lc)) * mass;
			m_invInertiaModel = inverse(inertia);

			if (m_flags & eLockAxisX) loadIdentity(m_invInertiaModel.ex);
			if (m_flags & eLockAxisY) loadIdentity(m_invInertiaModel.ey);
			if (m_flags & eLockAxisZ) loadIdentity(m_invInertiaModel.ez);
		} else {
			// Force all dynamic bodies to have some mass
			m_invMass = 1.0f;
			m_invInertiaModel = diagonal(0);
			m_invInertiaWorld = diagonal(0);
		}

		m_localCenter = lc;
		m_worldCenter = mul(m_tx, lc);
	}

	void Body::synchronizeProxies() {
		BroadPhase* broadphase = &m_scene->m_contactManager.m_broadphase;

		m_tx.position = m_worldCenter - mul(m_tx.rotation, m_localCenter);

		AABB aabb;
		Transform tx = m_tx;

		Box* box = m_boxes;
		while (box) {
			box->computeAABB(tx, &aabb);
			broadphase->update(box->broadPhaseIndex, aabb);
			box = box->next;
		}
	}

}