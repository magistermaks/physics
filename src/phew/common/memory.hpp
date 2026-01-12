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

#include <cstdlib>
#include "types.hpp"

namespace phew {

	inline void* memAlloc(i32 bytes) {
		return malloc(bytes);
	}

	inline void memFree(void* memory) {
		free(memory);
	}

	class Stack {

		private:

			struct StackEntry {
				u8* data;
				i32 size;
			};

			u8* m_memory;
			StackEntry* m_entries;

			u32 m_index;

			i32 m_allocation;
			i32 m_entryCount;
			i32 m_entryCapacity;
			u32 m_stackSize;

			void* allocate(i32 size);

		public:

			Stack();
			~Stack();

			void reserve(u32 size);
			void free(void* data);

			template <typename T>
			T* alloc(i32 count = 1) {
				return static_cast<T*>(allocate(sizeof(T) * count));
			}
	};

	class Heap {

		private:

			i32 blocks = 0;

		public:

			~Heap();

			void* allocate(i32 size);
			void free(void* memory);
	};

	class PagedAllocator {

		private:

			struct Block {
				Block* next;
			};

			struct Page {
				Page* next;
				Block* data;
			};

			i32 m_blockSize;
			i32 m_blocksPerPage;

			Page* m_pages;
			i32 m_pageCount;

			Block* m_freeList;

		public:

			PagedAllocator(i32 elementSize, i32 elementsPerPage);
			~PagedAllocator();

			void* allocate();
			void free(void* data);
			void clear();

	};

}
