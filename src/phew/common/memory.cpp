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

#include <cassert>
#include <cstdio>

#include "../math/math.hpp"
#include "memory.hpp"

namespace phew {

	Stack::Stack()
		: m_memory(0), m_entries((StackEntry*) memAlloc(sizeof(StackEntry) * 64)), m_index(0), m_allocation(0), m_entryCount(0), m_entryCapacity(64), m_stackSize(0) {
	}

	Stack::~Stack() {
		if (m_memory)
			memFree(m_memory);
		assert(m_index == 0);
		assert(m_entryCount == 0);
	}

	void Stack::reserve(u32 size) {
		assert(!m_index);

		if (size == 0)
			return;

		if (size >= m_stackSize) {
			if (m_memory)
				memFree(m_memory);
			m_memory = (u8*) memAlloc(size);
			m_stackSize = size;
		}
	}

	void* Stack::allocate(i32 size) {
		assert(m_index + size <= m_stackSize);

		if (m_entryCount == m_entryCapacity) {
			StackEntry* oldEntries = m_entries;
			m_entryCapacity *= 2;
			m_entries = (StackEntry*) memAlloc(m_entryCapacity * sizeof(StackEntry));
			memcpy(m_entries, oldEntries, m_entryCount * sizeof(StackEntry));
			memFree(oldEntries);
		}

		StackEntry* entry = m_entries + m_entryCount;
		entry->size = size;

		entry->data = m_memory + m_index;
		m_index += size;

		m_allocation += size;
		++m_entryCount;

		return entry->data;
	}

	void Stack::free(void* data) {
		// Cannot call free when there are no entries.
		assert(m_entryCount > 0);

		StackEntry* entry = m_entries + m_entryCount - 1;

		// Validate that the data * is a proper location to free.
		// Must be in reverse order of allocation.
		assert(data == entry->data);

		m_index -= entry->size;

		m_allocation -= entry->size;
		--m_entryCount;
	}

	Heap::Heap() {
		m_memory = (Header*) memAlloc(k_heapSize);
		m_memory->next = NULL;
		m_memory->prev = NULL;
		m_memory->size = k_heapSize;

		m_freeBlocks = (FreeBlock*) memAlloc(sizeof(FreeBlock) * k_heapInitialCapacity);
		m_freeBlockCount = 1;
		m_freeBlockCapacity = k_heapInitialCapacity;

		m_freeBlocks->header = m_memory;
		m_freeBlocks->size = k_heapSize;
	}

	Heap::~Heap() {
		memFree(m_memory);
		memFree(m_freeBlocks);
	}

	void* Heap::allocate(i32 size) {
		i32 sizeNeeded = size + sizeof(Header);
		FreeBlock* firstFit = NULL;

		for (i32 i = 0; i < m_freeBlockCount; ++i) {
			FreeBlock* block = m_freeBlocks + i;

			if (block->size >= sizeNeeded) {
				firstFit = block;
				break;
			}
		}

		if (!firstFit)
			return NULL;

		Header* node = firstFit->header;
		Header* newNode = PHEW_PTR_ADD(node, sizeNeeded);
		node->size = sizeNeeded;

		firstFit->size -= sizeNeeded;
		firstFit->header = newNode;

		newNode->next = node->next;
		if (node->next)
			node->next->prev = newNode;
		node->next = newNode;
		newNode->prev = node;

		return PHEW_PTR_ADD(node, sizeof(Header));
	}

	void Heap::free(void* memory) {
		assert(memory);
		Header* node = (Header*) PHEW_PTR_ADD(memory, -i32(sizeof(Header)));

		Header* next = node->next;
		Header* prev = node->prev;
		FreeBlock* nextBlock = NULL;
		i32 prevBlockIndex = ~0;
		FreeBlock* prevBlock = NULL;
		i32 freeBlockCount = m_freeBlockCount;

		for (i32 i = 0; i < freeBlockCount; ++i) {
			FreeBlock* block = m_freeBlocks + i;
			Header* header = block->header;

			if (header == next)
				nextBlock = block;

			else if (header == prev) {
				prevBlock = block;
				prevBlockIndex = i;
			}
		}

		bool merged = false;

		if (prevBlock) {
			merged = true;

			prev->next = next;
			if (next)
				next->prev = prev;

			prevBlock->size += node->size;
			prev->size = prevBlock->size;

			if (nextBlock) {
				nextBlock->header = prev;
				nextBlock->size += prev->size;
				prev->size = nextBlock->size;

				Header* nextnext = next->next;
				prev->next = nextnext;

				if (nextnext)
					nextnext->prev = prev;

				// Remove the nextBlock from the freeBlocks array
				assert(m_freeBlockCount);
				assert(prevBlockIndex != ~0);
				--m_freeBlockCount;
				m_freeBlocks[prevBlockIndex] = m_freeBlocks[m_freeBlockCount];
			}
		}

		else if (nextBlock) {
			merged = true;

			nextBlock->header = node;
			nextBlock->size += node->size;
			node->size = nextBlock->size;

			Header* nextnext = next->next;

			if (nextnext)
				nextnext->prev = node;

			node->next = nextnext;
		}

		if (!merged) {
			FreeBlock block;
			block.header = node;
			block.size = node->size;

			if (m_freeBlockCount == m_freeBlockCapacity) {
				FreeBlock* oldBlocks = m_freeBlocks;
				i32 oldCapacity = m_freeBlockCapacity;

				m_freeBlockCapacity *= 2;
				m_freeBlocks = (FreeBlock*) memAlloc(sizeof(FreeBlock) * m_freeBlockCapacity);

				memcpy(m_freeBlocks, oldBlocks, sizeof(FreeBlock) * oldCapacity);
				memFree(oldBlocks);
			}

			m_freeBlocks[m_freeBlockCount++] = block;
		}
	}

	PagedAllocator::PagedAllocator(i32 elementSize, i32 elementsPerPage) {
		m_blockSize = elementSize;
		m_blocksPerPage = elementsPerPage;

		m_pages = NULL;
		m_pageCount = 0;

		m_freeList = NULL;
	}

	PagedAllocator::~PagedAllocator() {
		clear();
	}

	void* PagedAllocator::allocate() {
		if (m_freeList) {
			Block* data = m_freeList;
			m_freeList = data->next;

			return data;
		}

		else {
			Page* page = (Page*) memAlloc(m_blockSize * m_blocksPerPage + sizeof(Page));
			++m_pageCount;

			page->next = m_pages;
			page->data = (Block*) PHEW_PTR_ADD(page, sizeof(Page));
			m_pages = page;

			i32 blocksPerPageMinusOne = m_blocksPerPage - 1;
			for (i32 i = 0; i < blocksPerPageMinusOne; ++i) {
				Block* node = PHEW_PTR_ADD(page->data, m_blockSize * i);
				Block* next = PHEW_PTR_ADD(page->data, m_blockSize * (i + 1));
				node->next = next;
			}

			Block* last = PHEW_PTR_ADD(page->data, m_blockSize * (blocksPerPageMinusOne));
			last->next = NULL;

			m_freeList = page->data->next;

			return page->data;
		}
	}

	void PagedAllocator::free(void* data) {
#ifdef _DEBUG
		bool found = false;

		for (Page* page = m_pages; page; page = page->next) {
			if (data >= page->data && data < PHEW_PTR_ADD(page->data, m_blockSize * m_blocksPerPage)) {
				found = true;
				break;
			}
		}

		// Address of data does not lie within any pages of this allocator.
		assert(found);
#endif // DEBUG

		((Block*) data)->next = m_freeList;
		m_freeList = ((Block*) data);
	}

	void PagedAllocator::clear() {
		Page* page = m_pages;

		for (i32 i = 0; i < m_pageCount; ++i) {
			Page* next = page->next;
			memFree(page);
			page = next;
		}

		m_freeList = NULL;
		m_pageCount = 0;
	}

}