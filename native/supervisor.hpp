#pragma once
// Host-side model of the local command gate. No device or GPIO access.
#include <cstdint>
#include <cmath>

namespace household {
enum class State : uint8_t { Locked, Ready, Moving, Braking };
enum class Fault : uint8_t { None, PowerOn, Chain, Feedback, Deadline, Timeout, Invalid, Overload, Limit };

struct Inputs {
    bool chain_ok, feedback_ok, homed, overload, limit, reset, arm, zero_speed;
};

struct Packet {
    uint32_t epoch, sequence, stamp_ms;
    float fraction;            // Stream speed as fraction of a per-axis cap
    bool integrity;
};

struct Output {
    State state;
    Fault fault;
    uint32_t epoch;
    float fraction;
    bool enable;
    bool release_brake;
};

class Gate {
    State state_ = State::Locked;
    Fault fault_ = Fault::PowerOn;
    uint32_t epoch_, last_tick_ = 0, stamp_ = 0, seq_ = 0, brake_at_ = 0;
    bool seen_tick_ = false, seen_packet_ = false, previous_reset_ = true, previous_arm_ = true;
    float command_ = 0, brake_speed_ = 0;

    static bool newer(uint32_t a, uint32_t b) {
        const uint32_t delta = a - b;
        return delta != 0 && delta < 0x80000000u;
    }
    void lock(Fault f) {
        state_ = State::Locked;
        fault_ = f;
        command_ = 0;
        seen_packet_ = false;
    }
    void brake(uint32_t tick) {
        state_ = State::Braking;
        fault_ = Fault::Timeout;
        brake_at_ = tick;
        brake_speed_ = command_;
        command_ = 0;
    }

public:
    static constexpr uint32_t freshness = 60, stop_ms = 80;
    // Epoch must come from a non-repeating boot counter. Never persist a run state.
    explicit Gate(uint32_t epoch) : epoch_(epoch) {}

    Output tick(uint32_t now, const Inputs& in, const Packet* packet = nullptr) {
        const bool reset = in.reset && !previous_reset_;
        const bool arm = in.arm && !previous_arm_;
        previous_reset_ = in.reset;
        previous_arm_ = in.arm;
        const bool overrun = seen_tick_ && now - last_tick_ != 1;
        seen_tick_ = true;
        last_tick_ = now;
        if (!in.chain_ok) {
            lock(Fault::Chain);
        } else if (overrun) {
            lock(Fault::Deadline);
        } else if (!in.feedback_ok || !in.homed) {
            lock(Fault::Feedback);
        } else if (in.limit) {
            lock(Fault::Limit);
        } else if (in.overload) {
            lock(Fault::Overload);
        } else if (state_ == State::Locked) {
            if (reset && !in.arm && in.zero_speed) {
                state_ = State::Ready;
                fault_ = Fault::None;
                ++epoch_;
            }
        } else if (state_ == State::Moving && now - stamp_ >= freshness) {
            brake(now);  // A packet arriving on the deadline cannot clear a timeout.
        } else if (state_ == State::Braking) {
            if (now - brake_at_ >= stop_ms)
                lock(Fault::Timeout);
        } else {
            if (packet && packet->epoch == epoch_) {
                const bool valid = packet->integrity && std::isfinite(packet->fraction)
                    && std::abs(packet->fraction) <= 1.0f;
                if (!valid) {
                    lock(Fault::Invalid);
                } else if (now - packet->stamp_ms < freshness
                           && (!seen_packet_ || (newer(packet->sequence, seq_) &&
                               newer(packet->stamp_ms, stamp_)))) {
                    seen_packet_ = true;
                    stamp_ = packet->stamp_ms;
                    seq_ = packet->sequence;
                    command_ = packet->fraction;
                }
            }
            if (state_ == State::Ready && !in.reset && arm && seen_packet_
                && now - stamp_ < freshness && command_ == 0 && in.zero_speed)
                state_ = State::Moving;
        }
        const bool moving = state_ == State::Moving;
        const bool braking = state_ == State::Braking;
        const float fraction = moving ? command_ : (braking ?
            brake_speed_ * (1.0f - float(now - brake_at_) / stop_ms) : 0.0f);
        return {state_, fault_, epoch_, fraction, moving || braking, moving || braking};
    }
};
} // namespace household
