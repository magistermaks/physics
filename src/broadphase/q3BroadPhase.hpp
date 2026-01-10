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

#include "../common/q3Memory.hpp"
#include "../common/q3Types.hpp"
#include "q3DynamicAABBTree.hpp"

class q3ContactManager;
struct q3Box;
struct q3Transform;
struct q3AABB;

struct q3ContactPair {
	i32 A;
	i32 B;
};

class q3BroadPhase {
  public:

	q3BroadPhase(q3ContactManager* manager);
	~q3BroadPhase();

	void insertBox(q3Box* shape, const q3AABB& aabb);
	void removeBox(const q3Box* shape);

	// Generates the contact list. All previous contacts are returned to the allocator
	// before generation occurs.
	void updatePairs();

	void update(i32 id, const q3AABB& aabb);

	bool testOverlap(i32 A, i32 B) const;

  private:

	q3ContactManager* m_manager;

	q3ContactPair* m_pairBuffer;
	i32 m_pairCount;
	i32 m_pairCapacity;

	i32* m_moveBuffer;
	i32 m_moveCount;
	i32 m_moveCapacity;

	q3DynamicAABBTree m_tree;
	i32 m_currentIndex;

	void bufferMove(i32 id);
	bool treeCallBack(i32 index);

	friend class q3DynamicAABBTree;
	friend class q3Scene;
};

inline bool q3BroadPhase::treeCallBack(i32 index) {
	// Cannot collide with self
	if (index == m_currentIndex) {
		return true;
	}

	if (m_pairCount == m_pairCapacity) {
		q3ContactPair* oldBuffer = m_pairBuffer;
		m_pairCapacity *= 2;
		m_pairBuffer = (q3ContactPair*) q3Alloc(m_pairCapacity * sizeof(q3ContactPair));
		memcpy(m_pairBuffer, oldBuffer, m_pairCount * sizeof(q3ContactPair));
		q3Free(oldBuffer);
	}

	i32 iA = q3Min(index, m_currentIndex);
	i32 iB = q3Max(index, m_currentIndex);

	m_pairBuffer[m_pairCount].A = iA;
	m_pairBuffer[m_pairCount].B = iB;
	m_pairCount++;

	return true;
}
