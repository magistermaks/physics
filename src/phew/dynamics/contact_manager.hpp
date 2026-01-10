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

#include "../broadphase/broadphase.hpp"
#include "../common/memory.hpp"
#include "../common/types.hpp"

namespace phew {

	struct ContactConstraint;
	class ContactListener;
	struct Box;
	class Body;
	class Render;
	class Stack;

	class ContactManager {
		public:

			ContactManager(Stack* stack);

			// Add a new contact constraint for a pair of objects
			// unless the contact constraint already exists
			void addContact(Box* A, Box* B);

			// Has broadphase find all contacts and call AddContact on the
			// ContactManager for each pair found
			void findNewContacts();

			// Remove a specific contact
			void removeContact(ContactConstraint* contact);

			// Remove all contacts from a body
			void removeContactsFromBody(Body* body);
			void removeFromBroadphase(Body* body);

			// Remove contacts without broadphase overlap
			// Solves contact manifolds
			void testCollisions(void);
			static void solveCollision(void* param);

			void renderContacts(Render* debugDrawer) const;

		private:

			ContactConstraint* m_contactList;
			i32 m_contactCount;
			Stack* m_stack;
			PagedAllocator m_allocator;
			BroadPhase m_broadphase;
			ContactListener* m_contactListener;

			friend class BroadPhase;
			friend class Scene;
			friend struct Box;
			friend class Body;
	};

}