#pragma once
#include <algorithm>
#include <cmath>
#include <cstdint>

// Host-side adapter. Units at this boundary are shaft RPM and encoder counts.
struct Motor {
    virtual int64_t ticks() const = 0;
    virtual void set_rpm(double rpm) = 0;
    virtual ~Motor() = default;
};

struct Sample {
    uint32_t time_ms, cycle_ms;
    double target, estimated, error;
    bool connected;
};

class Drive {
    Motor& motor;
    uint32_t last_tick, last_command = 0;
    int64_t previous;
    double requested = 0;
    bool armed = false;
public:
    explicit Drive(Motor& m, uint32_t now)
        : motor(m), last_tick(now), previous(m.ticks()) { motor.set_rpm(0); }

    void receive(double rpm, uint32_t now) {
        armed = std::isfinite(rpm) && std::abs(rpm) <= 120;
        requested = armed ? rpm : 0;
        last_command = now;
        if (!armed) motor.set_rpm(0);
    }

    Sample step(uint32_t now) {
        const uint32_t dt = now-last_tick;
        const auto count = motor.ticks();
        if (now-last_command >= 1000 || dt>100 || dt==0) armed = false;
        const double target = armed ? requested : 0;
        motor.set_rpm(target);
        const double estimate = dt ? (count-previous)*60000.0/(1055.0*dt) : 0;
        previous = count;
        last_tick = now;
        return {now,dt,target,estimate,target-estimate,armed};
    }
};
