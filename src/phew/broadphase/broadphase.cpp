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

#include "broadphase.hpp"
#include "../collision/box.hpp"
#include "../common/geometry.hpp"
#include "../dynamics/contact_manager.hpp"

namespace phew {

	BroadPhase::BroadPhase(ContactManager* manager) {
		m_manager = manager;

		m_pairCount = 0;
		m_pairCapacity = 64;
		m_pairBuffer = (ContactPair*) memAlloc(m_pairCapacity * sizeof(ContactPair));

		m_moveCount = 0;
		m_moveCapacity = 64;
		m_moveBuffer = (i32*) memAlloc(m_moveCapacity * sizeof(i32));
	}

	BroadPhase::~BroadPhase() {
		memFree(m_moveBuffer);
		memFree(m_pairBuffer);
	}

	void BroadPhase::insertBox(Box* box, const AABB& aabb) {
		i32 id = m_tree.insert(aabb, box);
		box->broadPhaseIndex = id;
		bufferMove(id);
	}

	void BroadPhase::removeBox(const Box* box) {
		m_tree.remove(box->broadPhaseIndex);
	}

	inline bool ContactPairSort(const ContactPair& lhs, const ContactPair& rhs) {
		if (lhs.A < rhs.A)
			return true;

		if (lhs.A == rhs.A)
			return lhs.B < rhs.B;

		return false;
	}

	void BroadPhase::updatePairs() {
		m_pairCount = 0;

		// Query the tree with all moving boxs
		for (i32 i = 0; i < m_moveCount; ++i) {
			m_currentIndex = m_moveBuffer[i];
			AABB aabb = m_tree.getFatAABB(m_currentIndex);

			// TODO: Use a static and non-static tree and query one against the other.
			//       This will potentially prevent (gotta think about this more) time
			//       wasted with queries of static bodies against static bodies, and
			//       kinematic to kinematic.
			m_tree.query(this, aabb);
		}

		// Reset the move buffer
		m_moveCount = 0;

		// Sort pairs to expose duplicates
		std::sort(m_pairBuffer, m_pairBuffer + m_pairCount, ContactPairSort);

		// Queue manifolds for solving
		{
			i32 i = 0;
			while (i < m_pairCount) {
				// Add contact to manager
				ContactPair* pair = m_pairBuffer + i;
				Box* A = (Box*) m_tree.getUserData(pair->A);
				Box* B = (Box*) m_tree.getUserData(pair->B);
				m_manager->addContact(A, B);

				++i;

				// Skip duplicate pairs by iterating i until we find a unique pair
				while (i < m_pairCount) {
					ContactPair* potentialDup = m_pairBuffer + i;

					if (pair->A != potentialDup->A || pair->B != potentialDup->B)
						break;

					++i;
				}
			}
		}

		m_tree.validate();
	}

	void BroadPhase::update(i32 id, const AABB& aabb) {
		if (m_tree.update(id, aabb))
			bufferMove(id);
	}

	bool BroadPhase::testOverlap(i32 A, i32 B) const {
		return AABBtoAABB(m_tree.getFatAABB(A), m_tree.getFatAABB(B));
	}

	void BroadPhase::bufferMove(i32 id) {
		if (m_moveCount == m_moveCapacity) {
			i32* oldBuffer = m_moveBuffer;
			m_moveCapacity *= 2;
			m_moveBuffer = (i32*) memAlloc(m_moveCapacity * sizeof(i32));
			memcpy(m_moveBuffer, oldBuffer, m_moveCount * sizeof(i32));
			memFree(oldBuffer);
		}

		m_moveBuffer[m_moveCount++] = id;
	}

}