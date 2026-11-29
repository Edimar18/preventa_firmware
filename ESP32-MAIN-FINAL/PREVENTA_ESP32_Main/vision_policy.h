#pragma once
#include <stdint.h>
#include <stddef.h>

namespace preventa {
// Engineering policy, pending field validation. Confidence is not accuracy.
class VisionEvidence {
    struct Observation { uint32_t at; int fire; Observation(uint32_t time = 0, int score = 0) : at(time), fire(score) {} } samples[5];
    size_t next = 0;
    uint32_t lastFrame = 0;
    bool haveFrame = false;
    bool confirmed = false;
public:
    static constexpr uint32_t freshnessMs = 12000;
    void clear() { for (auto& s : samples) s = {}; next = 0; haveFrame = confirmed = false; }
    bool observe(uint32_t now, uint32_t frame, int fire) {
        if ((haveFrame && frame == lastFrame) || fire < 0 || fire > 100) return false;
        if (haveFrame && uint32_t(now - latestAt()) > freshnessMs) clear();
        lastFrame = frame; haveFrame = true;
        samples[next] = Observation(now, fire); next = (next + 1) % 5;
        unsigned positive = 0, negative = 0;
        for (const auto& s : samples) if (s.at && uint32_t(now - s.at) <= freshnessMs) {
            if (s.fire >= 80) ++positive;
            if (s.fire < 60) ++negative;
        }
        if (positive >= 3) confirmed = true;
        if (negative >= 3) confirmed = false;
        return true;
    }
    uint32_t latestAt() const { return samples[(next + 4) % 5].at; }
    bool fresh(uint32_t now) const { return haveFrame && uint32_t(now - latestAt()) <= freshnessMs; }
    int state(uint32_t now) const { return fresh(now) && confirmed ? 3 : 0; }
};
}
