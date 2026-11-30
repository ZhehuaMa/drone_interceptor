#pragma once

#include <cmath>
#include <deque>
#include <optional>
#include <Eigen/Geometry>

class CameraPoseHistory
{
public:
    bool add(double timestamp, const Eigen::Quaterniond& orientation)
    {
        if (!std::isfinite(timestamp) || timestamp <= 0 ||
            !orientation.coeffs().allFinite() || orientation.norm() < 1e-6 ||
            (!samples_.empty() && timestamp <= samples_.back().timestamp))
            return false;
        samples_.push_back({timestamp, orientation.normalized()});
        if (samples_.size() > 100)
            samples_.pop_front();
        return true;
    }

    // The sample with exactly this timestamp, if any.
    std::optional<Eigen::Quaterniond> atExact(double timestamp) const
    {
        if (!std::isfinite(timestamp))
            return std::nullopt;
        for (const auto& sample : samples_)
            if (std::abs(sample.timestamp - timestamp) < 1e-6)
                return sample.orientation;
        return std::nullopt;
    }

    std::optional<Eigen::Quaterniond> at(double timestamp) const
    {
        if (!std::isfinite(timestamp))
            return std::nullopt;
        if (const auto exact = atExact(timestamp))
            return exact;
        // Delivery race between the gimbal and detector streams: a detection can be stamped a
        // few ms NEWER than the newest gimbal sample (both stamped at their respective publish
        // instants). No "after" sample exists yet, so strict bracketing would drop the frame —
        // hold the newest orientation instead. Margin small enough that a genuinely stalled
        // gimbal stream still fails the lookup.
        if (!samples_.empty() && timestamp > samples_.back().timestamp &&
            timestamp - samples_.back().timestamp <= .05)
            return samples_.back().orientation;
        for (std::size_t i = 1; i < samples_.size(); ++i) {
            const auto& before = samples_[i - 1];
            const auto& after = samples_[i];
            if (before.timestamp < timestamp && timestamp < after.timestamp) {
                const double gap = after.timestamp - before.timestamp;
                if (gap > .2)
                    return std::nullopt;
                return before.orientation.slerp((timestamp - before.timestamp) / gap,
                                                after.orientation).normalized();
            }
        }
        return std::nullopt;
    }

private:
    struct Sample {
        double timestamp;
        Eigen::Quaterniond orientation;
    };
    std::deque<Sample> samples_;
};

// Every box is de-rotated with this history of the /fpv/gimbal stream at the box's stamp: the real
// tracker publishes no camera pose with its boxes. Until 2026-11-30 the AirSim tracker also
// published the image's true capture pose (/fpv/bbox_camera_pose) and the node preferred it when
// it had been processed by the time the box was - which it had not been for about 20% of the
// valid boxes (two topics, no delivery order), so even then the stream took part. The capture
// pose is a path the real vehicle never takes, and that is why it was removed. It was not removed
// for a measured difference: the two poses are within 0.06 deg (median) / 0.2 deg (p90) of each
// other while the line of sight turns slowly and a few degrees at the end of a fast pass (the
// stream is sampled on its own clock, 42 Hz in AirSim, so its pose at a box's stamp is an
// interpolation), and on the collision-free pass of the acceptance scenario 10 flights on the
// stream alone came out within 0.02 m of 10 on the old path.
