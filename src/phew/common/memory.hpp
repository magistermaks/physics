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

#define PHEW_PTR_ADD(P, BYTES) ((decltype(P)) (((u8*) P) + (BYTES)))

	class Stack {
		private:

			struct StackEntry {
				u8* data;
				i32 size;
			};

		public:

			Stack();
			~Stack();

			void reserve(u32 size);
			void* allocate(i32 size);
			void free(void* data);

		private:

			u8* m_memory;
			StackEntry* m_entries;

			u32 m_index;

			i32 m_allocation;
			i32 m_entryCount;
			i32 m_entryCapacity;
			u32 m_stackSize;
	};

	// 20 MB heap size, change as necessary
	const i32 k_heapSize = 1024 * 1024 * 20;
	const i32 k_heapInitialCapacity = 1024;

	// Operates on first fit basis in attempt to improve cache coherency
	class Heap {
		private:

			struct Header {
				Header* next;
				Header* prev;
				i32 size;
			};

			struct FreeBlock {
				Header* header;
				i32 size;
			};

		public:

			Heap();
			~Heap();

			void* allocate(i32 size);
			void free(void* memory);

		private:

			Header* m_memory;

			FreeBlock* m_freeBlocks;
			i32 m_freeBlockCount;
			i32 m_freeBlockCapacity;
	};

	class PagedAllocator {
		struct Block {
			Block* next;
		};

		struct Page {
			Page* next;
			Block* data;
		};

		public:

			PagedAllocator(i32 elementSize, i32 elementsPerPage);
			~PagedAllocator();

			void* allocate();
			void free(void* data);
			void clear();

		private:

			i32 m_blockSize;
			i32 m_blocksPerPage;

			Page* m_pages;
			i32 m_pageCount;

			Block* m_freeList;
	};

}
