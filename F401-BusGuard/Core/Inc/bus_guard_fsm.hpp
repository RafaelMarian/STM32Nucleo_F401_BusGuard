#pragma once
#include <cstdint>
enum class GuardState : uint8_t {
	Boot, Idle, Streaming, Backpressure, BusRecovery, FaultState
};

enum class GuardEvent : uint8_t {
	BootDone,
	StartStream,
	StopStream,
	QueueHigh,
	QueueNormal,
	BusError,
	RecoveryOk,
	FatalFault,
	ResetCmd
};

class BusGuardFsm {
public:
	GuardState state() const {
		return state_;
	}
	uint32_t transitions() const {
		return transitions_;
	}
	bool dispatch(GuardEvent ev) {
		const GuardState next = next_state(state_, ev);
		if (next == state_ && ev != GuardEvent::ResetCmd) {
			return false;
		}
		state_ = next;
		++transitions_;
		return true;
	}
private:
	GuardState state_ = GuardState::Boot;
	uint32_t transitions_ = 0;
	static GuardState next_state(GuardState s, GuardEvent ev) {
		if (ev == GuardEvent::FatalFault)
			return GuardState::FaultState;
		switch (s) {
		case GuardState::Boot:
			return (ev == GuardEvent::BootDone) ? GuardState::Idle : s;
			break;
		case GuardState::Idle:
			return (ev == GuardEvent::StartStream) ? GuardState::Streaming : s;
			break;
		case GuardState::Streaming:
			if (ev == GuardEvent::StopStream)
				return GuardState::Idle;
			if (ev == GuardEvent::QueueHigh)
				return GuardState::Backpressure;
			if (ev == GuardEvent::BusError)
				return GuardState::BusRecovery;
			return s;
		case GuardState::Backpressure:
			if (ev == GuardEvent::QueueHigh)
				return GuardState::Streaming;
			if (ev == GuardEvent::StopStream)
				return GuardState::Idle;
			return s;
		case GuardState::BusRecovery:
			if (ev == GuardEvent::RecoveryOk)
				return GuardState::Streaming;
			return s;
		case GuardState::FaultState:
			return (ev == GuardEvent::ResetCmd) ? GuardState::Boot : s;
		}
		return GuardState::FaultState;
	}
};
