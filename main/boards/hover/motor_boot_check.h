#pragma once
#include <cstdint>

// IDs are confirmed only by decoded state replies (never by a voltage or write reply).
struct MotorBootStatus {
    uint8_t head = 0;
    uint8_t wheel1 = 0;
    uint8_t wheel2 = 0;
    bool timed_out = false;
    bool ready() const { return head && wheel1 && wheel2; }
    bool MatchesSavedWheels(int ids) const {
        const int first = ids >> 8;
        const int second = ids & 0xff;
        return (first == 1 || first == 11) && (second == 2 || second == 21) &&
               (!wheel1 || wheel1 == first) && (!wheel2 || wheel2 == second);
    }
};

class MotorBootCheck {
public:
    void Start(int64_t now) {
        if (started_ < 0) started_ = now;
    }

    void Observe(uint8_t id, int64_t now) {
        if (passed_.ready()) return;
        Sample* sample;
        switch (id) {
            case 1: case 11: sample = &wheel1_; break;
            case 2: case 21: sample = &wheel2_; break;
            case 3: sample = &head_; break;
            default: return;
        }
        sample->confirmed = sample->id == id && now > sample->last && now - sample->last <= kFreshUs;
        sample->id = id;
        sample->last = now;
        auto current = Status(now);
        if (current.ready()) passed_ = current;
    }

    MotorBootStatus Status(int64_t now) const {
        if (passed_.ready()) return passed_;
        return {head_.Id(now), wheel1_.Id(now), wheel2_.Id(now),
                started_ >= 0 && now - started_ >= 2000000};
    }
private:
    static constexpr int64_t kFreshUs = 250000;
    struct Sample {
        uint8_t id = 0;
        int64_t last = 0;
        bool confirmed = false;
        uint8_t Id(int64_t now) const { return confirmed && now - last <= kFreshUs ? id : 0; }
    };
    Sample head_, wheel1_, wheel2_;
    int64_t started_ = -1;
    MotorBootStatus passed_;
};
