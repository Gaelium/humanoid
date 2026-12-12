#include "supervisor.hpp"
#include <cstddef>

// Batch adapter for the reference tests only. No hardware I/O.
extern "C" void run_gate(const uint32_t* events, double* results, size_t n) {
    household::Gate gate(100);
    for (size_t i = 0; i < n; ++i) {
        const uint32_t* e = events + 8*i;
        const uint32_t flags = e[1];
        const household::Inputs in{bool(flags&1),bool(flags&2),bool(flags&4),
            bool(flags&8),bool(flags&16),bool(flags&32),bool(flags&64),bool(flags&128)};
        const household::Packet p{e[3],e[4],e[5],float(e[6])/1000.f,bool(e[7])};
        const auto out = gate.tick(e[0],in,e[2]?&p:nullptr);
        double* v = results+6*i;
        v[0]=static_cast<int>(out.state);
        v[1]=static_cast<int>(out.fault);
        v[2]=out.epoch;
        v[3]=out.fraction;
        v[4]=out.enable;
        v[5]=out.release_brake;
    }
}
