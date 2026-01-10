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

#include "../common/memory.hpp"
#include "../common/types.hpp"
#include "tree.hpp"

namespace phew {

	class ContactManager;
	struct Box;
	struct Transform;
	struct AABB;

	struct ContactPair {
		i32 A;
		i32 B;
	};

	class BroadPhase {
		public:

			BroadPhase(ContactManager* manager);
			~BroadPhase();

			void insertBox(Box* shape, const AABB& aabb);
			void removeBox(const Box* shape);

			// Generates the contact list. All previous contacts are returned to the allocator
			// before generation occurs.
			void updatePairs();

			void update(i32 id, const AABB& aabb);

			bool testOverlap(i32 A, i32 B) const;

		private:

			ContactManager* m_manager;

			ContactPair* m_pairBuffer;
			i32 m_pairCount;
			i32 m_pairCapacity;

			i32* m_moveBuffer;
			i32 m_moveCount;
			i32 m_moveCapacity;

			PhewTree m_tree;
			i32 m_currentIndex;

			void bufferMove(i32 id);
			bool treeCallBack(i32 index);

			friend class PhewTree;
			friend class Scene;
	};

	inline bool BroadPhase::treeCallBack(i32 index) {
		// Cannot collide with self
		if (index == m_currentIndex) {
			return true;
		}

		if (m_pairCount == m_pairCapacity) {
			ContactPair* oldBuffer = m_pairBuffer;
			m_pairCapacity *= 2;
			m_pairBuffer = (ContactPair*) memAlloc(m_pairCapacity * sizeof(ContactPair));
			memcpy(m_pairBuffer, oldBuffer, m_pairCount * sizeof(ContactPair));
			memFree(oldBuffer);
		}

		i32 iA = min(index, m_currentIndex);
		i32 iB = max(index, m_currentIndex);

		m_pairBuffer[m_pairCount].A = iA;
		m_pairBuffer[m_pairCount].B = iB;
		m_pairCount++;

		return true;
	}

}