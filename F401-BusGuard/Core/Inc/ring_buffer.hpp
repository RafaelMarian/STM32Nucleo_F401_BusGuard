#pragma once
#include <cstddef>
#include <cstdint>

template<size_t Capacity>
class SpscRingBuffer {
	static_assert((Capacity &(Capacity - 1))== 0 , "Capacity must be power of 2 ");
public:
	bool push_from_isr(uint8_t byte) {
		const size_t next = (head_ + 1) & mask_;
		if (next == tail_) {
			++drops_;
			return false;
		}
		buf_[head_] = byte;
		head_ = next;
		return true;
	}
	bool pop(uint8_t &out) {
		if (tail_ == head_) {
			return false;
		}
		out = buf_[tail_];
		tail_ = (tail_ + 1) & mask_;
		return true;
	}
	uint32_t drops() const {
		return drops_;
	}
private:
	static constexpr size_t mask_ = Capacity - 1;
	volatile size_t head_ = 0;
	volatile size_t tail_ = 0;
	volatile uint32_t drops_ = 0;
	uint8_t buf_[Capacity] { };
};
