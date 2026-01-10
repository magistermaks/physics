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

#include "contact_solver.hpp"
#include "../common/geometry.hpp"
#include "../common/memory.hpp"
#include "../common/settings.hpp"
#include "body.hpp"
#include "contact.hpp"
#include "island.hpp"

namespace phew {

	void ContactSolver::initialize(Island* island) {
		m_island = island;
		m_contactCount = island->m_contactCount;
		m_contacts = island->m_contactStates;
		m_velocities = m_island->m_velocities;
		m_enableFriction = island->m_enableFriction;
	}

	void ContactSolver::shutdown() {
		for (i32 i = 0; i < m_contactCount; ++i) {
			ContactConstraintState* c = m_contacts + i;
			ContactConstraint* cc = m_island->m_contacts[i];

			for (i32 j = 0; j < c->contactCount; ++j) {
				Contact* oc = cc->manifold.contacts + j;
				ContactState* cs = c->contacts + j;
				oc->normalImpulse = cs->normalImpulse;
				oc->tangentImpulse[0] = cs->tangentImpulse[0];
				oc->tangentImpulse[1] = cs->tangentImpulse[1];
			}
		}
	}

	void ContactSolver::preSolve(f32 dt) {
		for (i32 i = 0; i < m_contactCount; ++i) {
			ContactConstraintState* cs = m_contacts + i;

			Vec3 vA = m_velocities[cs->indexA].v;
			Vec3 wA = m_velocities[cs->indexA].w;
			Vec3 vB = m_velocities[cs->indexB].v;
			Vec3 wB = m_velocities[cs->indexB].w;

			for (i32 j = 0; j < cs->contactCount; ++j) {
				ContactState* c = cs->contacts + j;

				// Precalculate JM^-1JT for contact and friction constraints
				Vec3 raCn = cross(c->ra, cs->normal);
				Vec3 rbCn = cross(c->rb, cs->normal);
				f32 nm = cs->mA + cs->mB;
				f32 tm[2];
				tm[0] = nm;
				tm[1] = nm;

				nm += dot(raCn, cs->iA * raCn) + dot(rbCn, cs->iB * rbCn);
				c->normalMass = invert(nm);

				for (i32 i = 0; i < 2; ++i) {
					Vec3 raCt = cross(cs->tangentVectors[i], c->ra);
					Vec3 rbCt = cross(cs->tangentVectors[i], c->rb);
					tm[i] += dot(raCt, cs->iA * raCt) + dot(rbCt, cs->iB * rbCt);
					c->tangentMass[i] = invert(tm[i]);
				}

				// Precalculate bias factor
				c->bias = -PHEW_BAUMGARTE * (1.0f / dt) * min(0.0f, c->penetration + PHEW_PENETRATION_SLOP);

				// Warm start contact
				Vec3 P = cs->normal * c->normalImpulse;

				if (m_enableFriction) {
					P += cs->tangentVectors[0] * c->tangentImpulse[0];
					P += cs->tangentVectors[1] * c->tangentImpulse[1];
				}

				vA -= P * cs->mA;
				wA -= cs->iA * cross(c->ra, P);

				vB += P * cs->mB;
				wB += cs->iB * cross(c->rb, P);

				// Add in restitution bias
				f32 dv = dot(vB + cross(wB, c->rb) - vA - cross(wA, c->ra), cs->normal);
				if (dv < -1.0f) c->bias += -(cs->restitution) * dv;
			}

			m_velocities[cs->indexA].v = vA;
			m_velocities[cs->indexA].w = wA;
			m_velocities[cs->indexB].v = vB;
			m_velocities[cs->indexB].w = wB;
		}
	}

	void ContactSolver::solve() {
		for (i32 i = 0; i < m_contactCount; ++i) {
			ContactConstraintState* cs = m_contacts + i;

			Vec3 vA = m_velocities[cs->indexA].v;
			Vec3 wA = m_velocities[cs->indexA].w;
			Vec3 vB = m_velocities[cs->indexB].v;
			Vec3 wB = m_velocities[cs->indexB].w;

			for (i32 j = 0; j < cs->contactCount; ++j) {
				ContactState* c = cs->contacts + j;

				// relative velocity at contact
				Vec3 dv = vB + cross(wB, c->rb) - vA - cross(wA, c->ra);

				// Friction
				if (m_enableFriction) {
					for (i32 i = 0; i < 2; ++i) {
						f32 lambda = -dot(dv, cs->tangentVectors[i]) * c->tangentMass[i];

						// Calculate frictional impulse
						f32 maxLambda = cs->friction * c->normalImpulse;

						// Clamp frictional impulse
						f32 oldPT = c->tangentImpulse[i];
						c->tangentImpulse[i] = clamp(-maxLambda, maxLambda, oldPT + lambda);
						lambda = c->tangentImpulse[i] - oldPT;

						// Apply friction impulse
						Vec3 impulse = cs->tangentVectors[i] * lambda;
						vA -= impulse * cs->mA;
						wA -= cs->iA * cross(c->ra, impulse);

						vB += impulse * cs->mB;
						wB += cs->iB * cross(c->rb, impulse);
					}
				}

				// Normal
				{
					dv = vB + cross(wB, c->rb) - vA - cross(wA, c->ra);

					// Normal impulse
					f32 vn = dot(dv, cs->normal);

					// Factor in positional bias to calculate impulse scalar j
					f32 lambda = c->normalMass * (-vn + c->bias);

					// Clamp impulse
					f32 tempPN = c->normalImpulse;
					c->normalImpulse = max(tempPN + lambda, 0.0f);
					lambda = c->normalImpulse - tempPN;

					// Apply impulse
					Vec3 impulse = cs->normal * lambda;
					vA -= impulse * cs->mA;
					wA -= cs->iA * cross(c->ra, impulse);

					vB += impulse * cs->mB;
					wB += cs->iB * cross(c->rb, impulse);
				}
			}

			m_velocities[cs->indexA].v = vA;
			m_velocities[cs->indexA].w = wA;
			m_velocities[cs->indexB].v = vB;
			m_velocities[cs->indexB].w = wB;
		}
	}

}