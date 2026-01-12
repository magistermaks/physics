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

#define PHEW_PTR_ADD(P, BYTES) ((decltype(P)) (((u8*) P) + (BYTES)))

namespace phew {

	/*
	 * class Stack
	 */

	Stack::Stack()
		: m_memory(0), m_entries((StackEntry*) memAlloc(sizeof(StackEntry) * 64)), m_index(0), m_allocation(0), m_entryCount(0), m_entryCapacity(64), m_stackSize(0) {
	}

	Stack::~Stack() {
		if (m_memory) memFree(m_memory);
		assert(m_index == 0);
		assert(m_entryCount == 0);
	}

	void Stack::reserve(u32 size) {
		assert(!m_index);

		if (size == 0) {
			return;
		}

		if (size >= m_stackSize) {
			if (m_memory) memFree(m_memory);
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
		m_entryCount ++;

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

	/*
	 * class Heap
	 */

	Heap::~Heap() {
		assert(blocks == 0);
	}

	void* Heap::allocate(i32 size) {
		blocks ++;
		return memAlloc(size);
	}

	void Heap::free(void* memory) {
		if (memory) {
			memFree(memory);
			blocks --;
		}
	}

	/*
	 * class PagedAllocator
	 */

	PagedAllocator::PagedAllocator(i32 elementSize, i32 elementsPerPage) {
		m_blockSize = elementSize;
		m_blocksPerPage = elementsPerPage;

		m_pages = nullptr;
		m_pageCount = 0;

		m_freeList = nullptr;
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
		last->next = nullptr;

		m_freeList = page->data->next;

		return page->data;
	}

	void PagedAllocator::free(void* data) {
#ifndef NDEBUG
		bool found = false;

		for (Page* page = m_pages; page; page = page->next) {
			if (data >= page->data && data < PHEW_PTR_ADD(page->data, m_blockSize * m_blocksPerPage)) {
				found = true;
				break;
			}
		}

		// Address of data does not lie within any pages of this allocator.
		assert(found);
#endif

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

		m_freeList = nullptr;
		m_pageCount = 0;
	}

}