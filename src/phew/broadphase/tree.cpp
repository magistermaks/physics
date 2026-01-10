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

#include "tree.hpp"
#include "../common/memory.hpp"
#include "../debug/render.hpp"

namespace phew {

	inline void FattenAABB(AABB& aabb) {
		constexpr f32 k_fattener = 0.5;
		Vec3 v(k_fattener, k_fattener, k_fattener);

		aabb.min -= v;
		aabb.max += v;
	}

	PhewTree::PhewTree() {
		m_root = Node::Null;

		m_capacity = 1024;
		m_count = 0;
		m_nodes = (Node*) memAlloc(sizeof(Node) * m_capacity);

		addToFreeList(0);
	}

	PhewTree::~PhewTree() {
		memFree(m_nodes);
	}

	i32 PhewTree::insert(const AABB& aabb, void* userData) {
		i32 id = allocateNode();

		// Fatten AABB and set height/userdata
		m_nodes[id].aabb = aabb;
		FattenAABB(m_nodes[id].aabb);
		m_nodes[id].userData = userData;
		m_nodes[id].height = 0;

		insertLeaf(id);

		return id;
	}

	void PhewTree::remove(i32 id) {
		assert(id >= 0 && id < m_capacity);
		assert(m_nodes[id].isLeaf());

		removeLeaf(id);
		deallocateNode(id);
	}

	bool PhewTree::update(i32 id, const AABB& aabb) {
		assert(id >= 0 && id < m_capacity);
		assert(m_nodes[id].isLeaf());

		if (m_nodes[id].aabb.contains(aabb)) {
			return false;
		}

		removeLeaf(id);

		m_nodes[id].aabb = aabb;
		FattenAABB(m_nodes[id].aabb);

		insertLeaf(id);

		return true;
	}

	void* PhewTree::getUserData(i32 id) const {
		assert(id >= 0 && id < m_capacity);

		return m_nodes[id].userData;
	}

	const AABB& PhewTree::getFatAABB(i32 id) const {
		assert(id >= 0 && id < m_capacity);

		return m_nodes[id].aabb;
	}

	void PhewTree::render(Render* render) const {
		if (m_root != Node::Null) {
			render->setColor(0.5f, 0.5f, 1.0f);
			renderNode(render, m_root);
		}
	}

	void PhewTree::renderNode(Render* render, i32 index) const {
		assert(index >= 0 && index < m_capacity);

		Node* n = m_nodes + index;
		const AABB& b = n->aabb;

		render->setPosition(b.min.x, b.max.y, b.min.z);

		render->drawLine(b.min.x, b.max.y, b.max.z);
		render->drawLine(b.max.x, b.max.y, b.max.z);
		render->drawLine(b.max.x, b.max.y, b.min.z);
		render->drawLine(b.min.x, b.max.y, b.min.z);

		render->setPosition(b.min.x, b.min.y, b.min.z);

		render->drawLine(b.min.x, b.min.y, b.max.z);
		render->drawLine(b.max.x, b.min.y, b.max.z);
		render->drawLine(b.max.x, b.min.y, b.min.z);
		render->drawLine(b.min.x, b.min.y, b.min.z);

		render->setPosition(b.min.x, b.min.y, b.min.z);
		render->drawLine(b.min.x, b.max.y, b.min.z);
		render->setPosition(b.max.x, b.min.y, b.min.z);
		render->drawLine(b.max.x, b.max.y, b.min.z);
		render->setPosition(b.max.x, b.min.y, b.max.z);
		render->drawLine(b.max.x, b.max.y, b.max.z);
		render->setPosition(b.min.x, b.min.y, b.max.z);
		render->drawLine(b.min.x, b.max.y, b.max.z);

		if (!n->isLeaf()) {
			renderNode(render, n->left);
			renderNode(render, n->right);
		}
	}

	void PhewTree::validate() const {
		// Verify free list
		i32 freeNodes = 0;
		i32 index = m_freeList;

		while (index != Node::Null) {
			assert(index >= 0 && index < m_capacity);
			index = m_nodes[index].next;
			++freeNodes;
		}

		assert(m_count + freeNodes == m_capacity);

		// Validate tree structure
		if (m_root != Node::Null) {
			assert(m_nodes[m_root].parent == Node::Null);

#ifdef _DEBUG
			validateStructure(m_root);
#endif
		}
	}

	void PhewTree::validateStructure(i32 index) const {
		Node* n = m_nodes + index;

		i32 il = n->left;
		i32 ir = n->right;

		if (n->isLeaf()) {
			assert(ir == Node::Null);
			assert(n->height == 0);
			return;
		}

		assert(il >= 0 && il < m_capacity);
		assert(ir >= 0 && ir < m_capacity);
		Node* l = m_nodes + il;
		Node* r = m_nodes + ir;

		assert(l->parent == index);
		assert(r->parent == index);

		validateStructure(il);
		validateStructure(ir);
	}

	i32 PhewTree::allocateNode() {
		if (m_freeList == Node::Null) {
			m_capacity *= 2;
			Node* newNodes = (Node*) memAlloc(sizeof(Node) * m_capacity);
			memcpy(newNodes, m_nodes, sizeof(Node) * m_count);
			memFree(m_nodes);
			m_nodes = newNodes;

			addToFreeList(m_count);
		}

		i32 freeNode = m_freeList;
		m_freeList = m_nodes[m_freeList].next;
		m_nodes[freeNode].height = 0;
		m_nodes[freeNode].left = Node::Null;
		m_nodes[freeNode].right = Node::Null;
		m_nodes[freeNode].parent = Node::Null;
		m_nodes[freeNode].userData = nullptr;
		m_count++;
		return freeNode;
	}

	i32 PhewTree::balance(i32 iA) {
		Node* A = m_nodes + iA;

		if (A->isLeaf() || A->height == 1)
			return iA;

		/*      A
			  /   \
			 B     C
			/ \   / \
		   D   E F   G
		*/

		i32 iB = A->left;
		i32 iC = A->right;
		Node* B = m_nodes + iB;
		Node* C = m_nodes + iC;

		i32 balance = C->height - B->height;

		// C is higher, promote C
		if (balance > 1) {
			i32 iF = C->left;
			i32 iG = C->right;
			Node* F = m_nodes + iF;
			Node* G = m_nodes + iG;

			// grandParent point to C
			if (A->parent != Node::Null) {
				if (m_nodes[A->parent].left == iA)
					m_nodes[A->parent].left = iC;

				else
					m_nodes[A->parent].right = iC;
			} else
				m_root = iC;

			// Swap A and C
			C->left = iA;
			C->parent = A->parent;
			A->parent = iC;

			// Finish rotation
			if (F->height > G->height) {
				C->right = iF;
				A->right = iG;
				G->parent = iA;
				A->aabb = combine(B->aabb, G->aabb);
				C->aabb = combine(A->aabb, F->aabb);

				A->height = 1 + max(B->height, G->height);
				C->height = 1 + max(A->height, F->height);
			}

			else {
				C->right = iG;
				A->right = iF;
				F->parent = iA;
				A->aabb = combine(B->aabb, F->aabb);
				C->aabb = combine(A->aabb, G->aabb);

				A->height = 1 + max(B->height, F->height);
				C->height = 1 + max(A->height, G->height);
			}

			return iC;
		}

		// B is higher, promote B
		else if (balance < -1) {
			i32 iD = B->left;
			i32 iE = B->right;
			Node* D = m_nodes + iD;
			Node* E = m_nodes + iE;

			// grandParent point to B
			if (A->parent != Node::Null) {
				if (m_nodes[A->parent].left == iA)
					m_nodes[A->parent].left = iB;
				else
					m_nodes[A->parent].right = iB;
			}

			else
				m_root = iB;

			// Swap A and B
			B->right = iA;
			B->parent = A->parent;
			A->parent = iB;

			// Finish rotation
			if (D->height > E->height) {
				B->left = iD;
				A->left = iE;
				E->parent = iA;
				A->aabb = combine(C->aabb, E->aabb);
				B->aabb = combine(A->aabb, D->aabb);

				A->height = 1 + max(C->height, E->height);
				B->height = 1 + max(A->height, D->height);
			}

			else {
				B->left = iE;
				A->left = iD;
				D->parent = iA;
				A->aabb = combine(C->aabb, D->aabb);
				B->aabb = combine(A->aabb, E->aabb);

				A->height = 1 + max(C->height, D->height);
				B->height = 1 + max(A->height, E->height);
			}

			return iB;
		}

		return iA;
	}

	void PhewTree::insertLeaf(i32 id) {
		if (m_root == Node::Null) {
			m_root = id;
			m_nodes[m_root].parent = Node::Null;
			return;
		}

		// Search for sibling
		i32 searchIndex = m_root;
		AABB leafAABB = m_nodes[id].aabb;
		while (!m_nodes[searchIndex].isLeaf()) {
			// Cost for insertion at index (branch node), involves creation
			// of new branch to contain this index and the new leaf
			AABB combined = combine(leafAABB, m_nodes[searchIndex].aabb);
			f32 combinedArea = combined.getSurfaceArea();
			f32 branchCost = 2.0f * combinedArea;

			// Inherited cost (surface area growth from heirarchy update after descent)
			f32 inheritedCost = 2.0f * (combinedArea - m_nodes[searchIndex].aabb.getSurfaceArea());

			i32 left = m_nodes[searchIndex].left;
			i32 right = m_nodes[searchIndex].right;

			// Calculate costs for left/right descents. If traversal is to a leaf,
			// then the cost of the combind AABB represents a new branch node. Otherwise
			// the cost is only the inflation of the pre-existing branch.
			f32 leftDescentCost;
			if (m_nodes[left].isLeaf()) {
				leftDescentCost = combine(leafAABB, m_nodes[left].aabb).getSurfaceArea() + inheritedCost;
			} else {
				f32 inflated = combine(leafAABB, m_nodes[left].aabb).getSurfaceArea();
				f32 branchArea = m_nodes[left].aabb.getSurfaceArea();
				leftDescentCost = inflated - branchArea + inheritedCost;
			}

			// Cost for right descent
			f32 rightDescentCost;
			if (m_nodes[right].isLeaf()) {
				rightDescentCost = combine(leafAABB, m_nodes[right].aabb).getSurfaceArea() + inheritedCost;
			} else {
				f32 inflated = combine(leafAABB, m_nodes[right].aabb).getSurfaceArea();
				f32 branchArea = m_nodes[right].aabb.getSurfaceArea();
				rightDescentCost = inflated - branchArea + inheritedCost;
			}

			// Determine traversal direction, or early out on a branch index
			if (branchCost < leftDescentCost && branchCost < rightDescentCost)
				break;

			if (leftDescentCost < rightDescentCost)
				searchIndex = left;

			else
				searchIndex = right;
		}

		i32 sibling = searchIndex;

		// Create new parent
		i32 oldParent = m_nodes[sibling].parent;
		i32 newParent = allocateNode();
		m_nodes[newParent].parent = oldParent;
		m_nodes[newParent].userData = NULL;
		m_nodes[newParent].aabb = combine(leafAABB, m_nodes[sibling].aabb);
		m_nodes[newParent].height = m_nodes[sibling].height + 1;

		// Sibling was root
		if (oldParent == Node::Null) {
			m_nodes[newParent].left = sibling;
			m_nodes[newParent].right = id;
			m_nodes[sibling].parent = newParent;
			m_nodes[id].parent = newParent;
			m_root = newParent;
		}

		else {
			if (m_nodes[oldParent].left == sibling)
				m_nodes[oldParent].left = newParent;

			else
				m_nodes[oldParent].right = newParent;

			m_nodes[newParent].left = sibling;
			m_nodes[newParent].right = id;
			m_nodes[sibling].parent = newParent;
			m_nodes[id].parent = newParent;
		}

		syncHeirarchy(m_nodes[id].parent);
	}

	void PhewTree::removeLeaf(i32 id) {
		if (id == m_root) {
			m_root = Node::Null;
			return;
		}

		// Setup parent, grandParent and sibling
		i32 parent = m_nodes[id].parent;
		i32 grandParent = m_nodes[parent].parent;
		i32 sibling;

		if (m_nodes[parent].left == id)
			sibling = m_nodes[parent].right;

		else
			sibling = m_nodes[parent].left;

		// Remove parent and replace with sibling
		if (grandParent != Node::Null) {
			// Connect grandParent to sibling
			if (m_nodes[grandParent].left == parent)
				m_nodes[grandParent].left = sibling;

			else
				m_nodes[grandParent].right = sibling;

			// Connect sibling to grandParent
			m_nodes[sibling].parent = grandParent;
		}

		// Parent was root
		else {
			m_root = sibling;
			m_nodes[sibling].parent = Node::Null;
		}

		deallocateNode(parent);
		syncHeirarchy(grandParent);
	}

	void PhewTree::syncHeirarchy(i32 index) {
		while (index != Node::Null) {
			index = balance(index);

			i32 left = m_nodes[index].left;
			i32 right = m_nodes[index].right;

			m_nodes[index].height = 1 + max(m_nodes[left].height, m_nodes[right].height);
			m_nodes[index].aabb = combine(m_nodes[left].aabb, m_nodes[right].aabb);

			index = m_nodes[index].parent;
		}
	}

}