#pragma once

#include <algorithm>
#include <cmath>

// Optional residual for the stock S10 policy, evaluated at the policy rate.
// Inputs are in policy units (after the SDK's 1.5, 0.5, 0.6 scaling).
class LowSpeedAssist {
    double phase_ = 0.0;
    float amplitude_ = 0.0f;
    float forward_ = 0.0f;
    float turn_ = 0.0f;

    // Bound the extra motion by the SDK joint limits. Never extend an
    // existing policy target further outside its range.
    static void offset(float& target, float delta, float limit) {
        if (delta != 0.f) {
            target = std::clamp(target + delta, std::min(-limit, target),
                                std::max(limit, target));
        }
    }

    static float ramp(float value, float lo, float hi) {
        const float t = std::clamp((value - lo) / (hi - lo), 0.0f, 1.0f);
        return t * t * (3.0f - 2.0f * t);
    }

    static float window(float v, float start, float full, float fade, float end) {
        return ramp(v, start, full) * (1.0f - ramp(v, fade, end));
    }

public:
    // Call once before inference. Corrections are limited to slow, isolated
    // positive-axis requests. Mixed commands fade them out continuously.
    void prepare(float& x, float& y, float& yaw, float dt) {
        const float fx = window(x, .01f, .05f, .08f, .16f) *
                         (1 - ramp(std::hypot(y, yaw), .0f, .015f));
        const float fy = window(y, .008f, .025f, .055f, .14f) *
                         (1 - ramp(std::hypot(x, yaw), .0f, .015f));
        const float fw = window(yaw, .01f, .03f, .055f, .30f) *
                         (1 - ramp(std::hypot(x, y), .0f, .015f));
        const float step = 3.0f * dt;
        amplitude_ += std::clamp(fy - amplitude_, -step, step);
        forward_ = std::min(fx, forward_ + step);
        turn_ += std::clamp(fw - turn_, -step, step);
        const float turn = std::min(fw, turn_);
        if (amplitude_ == 0 && turn_ == 0) phase_ = 0;
        const float side = std::min(fy, amplitude_);
        // Counter the forward roll and heading drift of the stepping gait.
        x += forward_ * (.105f - x) - .045f * side;
        y += side * (.048f - y);
        yaw += turn * (.255f - yaw) - .009f * side;
    }

    // After policy scaling, in robot order. Only change leg position
    // targets. Opposite diagonals flex and sweep a quarter cycle apart.
    void apply(float* target, float dt) {
        if (amplitude_ == 0 && turn_ == 0) return;
        constexpr double cycle = 6.283185307179586;
        const float swing = -.027f * amplitude_ * std::sin(phase_);
        // A shallow diagonal weight shift also helps a slow skid turn.
        const float flex = (.134f * amplitude_ + .08f * turn_) * std::cos(phase_);
        for (int leg = 0; leg < 4; ++leg) {
            const float diagonal = (leg == 0 || leg == 3) ? 1.f : -1.f;
            const float bend = (leg < 2 ? 1.f : -1.f) *
                               diagonal * (flex - .015f * amplitude_);
            // Trim the hip roll targets to distribute the support load.
            const float stance = (leg < 2 ? .101f : .177f) +
                                 (leg % 2 == 0 ? .062f : -.062f);
            const float hip = diagonal * swing + stance * amplitude_ +
                              (leg < 2 ? .14f * turn_ : 0.f);
            offset(target[4 * leg], hip, .55850536f);
            offset(target[4 * leg + 1], -.5f * bend, 2.5307f);
            offset(target[4 * leg + 2], bend, 2.7227f);
        }
        const double frequency = amplitude_ > 0 ? 1.014 : 1.2;
        phase_ = std::fmod(phase_ + cycle * frequency * dt, cycle);
    }
};
