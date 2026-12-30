#include "drive.hpp"
#include <cassert>
#include <fstream>
#include <limits>
#include <random>

struct Sim : Motor {
    double command = 0, speed = 0, position = 0;
    int64_t ticks() const override { return std::llround(position); }
    void set_rpm(double rpm) override { command = rpm; }
    void advance(uint32_t dt) {
        speed += (command-speed)*(1-std::exp(-static_cast<double>(dt)/120.0));
        position += speed*dt*1055.0/60000;
    }
};

int main() {
    Sim motor;
    uint32_t start = UINT32_MAX-500;
    Drive drive(motor,start);
    std::mt19937 rng(17);
    std::ofstream out("telemetry.csv");
    assert(out);
    out<<"elapsed_ms,cycle_ms,target_rpm,estimated_rpm,error_rpm,connected\n";
    uint32_t elapsed = 0, last = 0;
    double sum = 0;
    unsigned samples = 0;
    while(elapsed<3400) {
        uint32_t dt = 17+rng()%7;
        elapsed += dt;
        motor.advance(dt);
        if(elapsed>=200 && elapsed<1800) {
            drive.receive(60,start+elapsed);
            last = elapsed;
        }
        auto s = drive.step(start+elapsed);
        assert(s.cycle_ms==dt);
        if(elapsed>=last+1000 || elapsed<200) assert(!s.connected && motor.command==0);
        if(elapsed>1100 && elapsed<1800) { sum+=s.error; samples++; }
        out<<elapsed<<','<<dt<<','<<s.target<<','<<s.estimated<<','<<s.error<<','<<s.connected<<'\n';
    }
    assert(samples && std::abs(sum/samples)<1);
    drive.receive(-60,100);
    assert(!drive.step(301).connected);
    drive.receive(50,310);
    assert(drive.step(320).connected);
    drive.receive(std::numeric_limits<double>::quiet_NaN(),321);
    assert(motor.command==0);
    drive.receive(121,322);
    assert(!drive.step(340).connected);
}
