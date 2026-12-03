#pragma once
// A synthetic target for the tests of EtaSlopeEstimator's gate (src/leso_guidance.h): what the
// tracker publishes, modelled as nanotrack does it - the regressor's exact size W fx / R of a
// target passing with closest approach rMin (0: head-on), 2 % noise, through the size filter
// size <- size (1 - lr) + regressed lr (lr 0.25 per frame = 0.10 s at 30 Hz) - with whatever a
// test switches on:
//   step       the tracker re-initialises to a box `step` off: published box and regressor move
//              at once and stay. stepAtOnce / settleTau: the detector's box it re-initialises to is
//              step x stepAtOnce at once, and the tracker's own (regressed) size settles to `step`
//              with that time constant - the shape of the recordings (+11..24 % at once, +3..10 %
//              0.45 s later). markFrame: the tracker marks that frame as re-initialised
//   kick       one published frame `kick` off, the filter untouched; with kickCarried the
//              regressor's size is off for that frame instead, so the jump enters the filter and
//              the published box decays back over the next frames
//   ramp       the regressor's size grows by `rampPerFrame` of itself per frame for `rampFrames`
//   gap        `gap` frames are not delivered; the filter runs meanwhile, or stalls (stall)
//   burst      `burst` extra frames `burstDt` apart after one frame (0: the same stamp)
// 30 Hz, frame k stamped at 20 + k / 30 s, width = height.
#include <algorithm>
#include <cmath>

namespace leso_test {

struct EtaTarget {
    double v = 20.0, r0 = 60.0, rMin = 0.0, noise = 0.02, lr = 0.25;
    double w = 1.3, fx = 1057.0613149;
    int stepFrame = -1; double step = 1.0, stepAtOnce = 1.0, settleTau = 0.15;
    int markFrame = -1;
    int kickFrame = -1; double kick = 1.0; bool kickCarried = false;
    int rampFrame = -1, rampFrames = 0; double rampPerFrame = 0.0;
    int gapFrame = -1, gap = 0; bool stall = false;
    int burstFrame = -1, burst = 0; double burstDt = 0.0025;
    double m = 0.0; bool started = false;

    double along(double tau) const { return r0 - v * tau; }
    double range(double tau) const { return std::sqrt(along(tau) * along(tau) + rMin * rMin); }
    double etaTrue(double tau) const { return v * along(tau) / (range(tau) * range(tau)); }   // -d ln R / dt
    double sizeTrue(double tau) const { return w * fx / range(tau); }
    int frameAt(double range_) const { return static_cast<int>((r0 - range_) / v * 30.0); }     // first frame inside range_
    bool inGap(int k) const { return gap > 0 && k >= gapFrame && k < gapFrame + gap; }

    // the published box of frame k; z: noise in [-0.5, 0.5]
    double box(int k, double z)
    {
        const double tau = k / 30.0;
        double s = sizeTrue(tau) * (1.0 + noise * z);
        if (stepFrame >= 0 && k >= stepFrame) {
            s *= step * (1.0 + (stepAtOnce - 1.0) * std::exp(-(k - stepFrame) * (1.0 / 30.0) / settleTau));
        }
        if (rampFrames > 0 && k >= rampFrame)
            s *= 1.0 + rampPerFrame * std::min(k - rampFrame, rampFrames);
        if (kickCarried && k == kickFrame)
            s *= kick;
        if (!started) {
            m = s; started = true;
        } else if (!(inGap(k) && stall)) {
            m = m * (1.0 - lr) + s * lr;
        }
        if (k == stepFrame)
            m = s;                                     // the filter (and what it publishes) move now
        if (kickCarried && k == kickFrame)
            return m;                                 // the jump is in m already (the filter line above)
        return k == kickFrame ? m * kick : m;
    }
};

// One delivered frame: k = frame, t = stamp, published = box (width = height)
struct EtaFrame { int k; double t, published; };

// Runs the target to `lastFrame` INCLUSIVE and feeds every frame it delivers to `est`
// (update(width, height, stamp)), calling view(frame) after each. The estimator is advanced by
// the frames of a gap too when the filter runs through it (the estimator is not: the frames are
// not delivered) - that is the tracker's state only, kept in the target.
template <class Est, class View>
void runTarget(EtaTarget& tg, int lastFrame, Est& est, View view)
{
    unsigned state = 4242u;
    auto noise = [&state]() { state = state * 1664525u + 1013904223u; return state / 4294967296.0 - 0.5; };
    for (int k = 0; k <= lastFrame; ++k) {
        const double t = 20.0 + k / 30.0, published = tg.box(k, noise());
        if (tg.inGap(k))
            continue;
        est.update(published, published, t, k == tg.markFrame);
        view(EtaFrame{k, t, published});
        for (int j = 0; j < (k == tg.burstFrame ? tg.burst : 0); ++j) {
            est.update(published, published, t + (j + 1) * tg.burstDt, k == tg.markFrame);
            view(EtaFrame{k, t + (j + 1) * tg.burstDt, published});
        }
    }
}

}  // namespace leso_test
