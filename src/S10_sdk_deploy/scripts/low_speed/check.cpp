#include "low_speed_assist.hpp"
#include <array>
#include <cassert>

using Values = std::array<float, 16>;

int main() {
    LowSpeedAssist assist;
    const Values neutral{};
    // No intervention from idle on reverse, noise, mixed and fast inputs.
    for (auto cmd : {std::array<float, 3>{0, 0, 0}, {-.05f, 0, 0},
                     {0, .005f, 0}, {.04f, .03f, 0}, {0, 0, .5f}}) {
        auto input = cmd;
        auto target = neutral;
        assist.prepare(input[0], input[1], input[2], .02f);
        assist.apply(target.data(), .02f);
        assert(cmd == input && target == neutral);
    }
    // Switch directly from side-stepping to turning, then stop.
    for (int i = 0; i < 120; ++i) {
        float x = 0, y = i < 50 ? .05f : 0.f, yaw = i >= 50 && i < 100 ? .05f : 0.f;
        auto target = neutral;
        assist.prepare(x, y, yaw, .02f);
        assist.apply(target.data(), .02f);
        if (i >= 100) assert(x == 0 && y == 0 && yaw == 0);
        if (i == 49 || i == 99) assert(target != neutral);
        if (i >= 117) assert(target == neutral);
        for (int j = 0; j < 16; j += 4) {
            assert(target[j+3] == 0);
            assert(std::abs(target[j]) < .45f);
            assert(std::abs(target[j+1]) < .12f);
            assert(std::abs(target[j+2]) < .24f);
        }
    }
}
