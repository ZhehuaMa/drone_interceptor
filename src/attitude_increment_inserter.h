#pragma once

#include "imu_strapdown.h"

#include <Eigen/Geometry>

#include <algorithm>
#include <cstddef>
#include <deque>
#include <vector>

// Dated attitude increments for a strapdown attitude that integrates a gyro.
//
// The simulator can move the body in one step without a twist (launcher-tray ground lock,
// kinematics lock). Its link closes the gap with an attitude increment: a rotation that
// belongs at ONE attitude time, in the body frame of that time (/fpv/attitude_increment, the
// controller's attitude-update time on its stamp). A rotation vector only means something in
// the body frame of one instant, and the body keeps turning while the message is in flight.
// So every consumer inserts it at that time, between its own integration steps. With G what
// the integration turned the attitude by after that time,
//
//     attitude(t) = attitude(at) * G   ->   attitude(t) = attitude(t) * G^-1 * inc * G
//
// and the result is the rotation the body really made, whatever the latency was. (Added to
// the current attitude instead, a 60 deg step during a 200/250 deg/s roll-pitch leaves
// 2.6 deg behind in this attitude: simulator unit test, 2026-11-26.)
//
// The controller dates its increments with its own attitude task's clock, which does not
// line up with the gyro samples this attitude integrates on: the date falls inside one of
// the steps. That step is a single constant-rate rotation, so it splits at the date, and
// only the part after the date counts as "after". (Taken at the start of the step instead,
// 5 ms of a 250 deg/s roll-pitch misplaces a 60 deg step by about 1 deg.)
//
// Not thread safe: the caller serialises it with the attitude it belongs to.
class AttitudeIncrementInserter
{
public:
    struct Increment
    {
        double at;                    // attitude time, same clock as the steps
        Eigen::Quaterniond rotation;  // body frame at that time
    };

    static constexpr double kEps = 1e-6;            // s; attitude times travel as whole microseconds
    static constexpr std::size_t kMaxSteps = 16;    // integration steps remembered (80 ms at 200 Hz)
    static constexpr std::size_t kMaxQueued = 64;   // increments waiting for their time

    // The strapdown attitude is (re)taken from the controller's attitude at time at. The
    // controller applies an increment before it builds the next IMU frame and announces it
    // just before that frame, so an increment HEARD BEFORE the seed frame is in the seed
    // attitude and is dropped; one heard after it is not, and is inserted. The caller must
    // not seed within a few IMU frames of hearing an increment: until then "heard before the
    // seed frame" is not guaranteed to mean "announced before it".
    void seed(double at)
    {
        steps_.clear();
        queue_.erase(std::remove_if(queue_.begin(), queue_.end(),
                                    [&](const Increment& inc) { return inc.at <= at + kEps; }),
                     queue_.end());
    }

    // The integration turned the attitude from end - dt to end at the constant body rate
    // "rate" (what integrate_body_gyro applies: the same step, from the same inputs).
    void onStep(double end, const Eigen::Vector3d& rate, double dt)
    {
        if (!std::isfinite(end) || !std::isfinite(dt) || dt <= 0.0 || !rate.allFinite())
            return;
        steps_.push_back(Step{end - dt, end, rate, body_gyro_step(rate, dt)});
        if (steps_.size() > kMaxSteps)
            steps_.pop_front();
    }

    // An increment arrived: any order, and it may be dated ahead of the strapdown attitude.
    // Returns false if there is nothing to turn.
    bool push(double at, const Eigen::Quaterniond& rotation)
    {
        if (!std::isfinite(at) || !rotation.coeffs().allFinite() || rotation.norm() < 1e-6)
            return false;
        if (rotation.vec().norm() < 1e-12)
            return false;   // nothing turns
        queue_.push_back(Increment{at, rotation.normalized()});
        if (queue_.size() > kMaxQueued)
            queue_.erase(queue_.begin());
        return true;
    }

    std::size_t queueSize() const
    {
        return queue_.size();
    }

    // Inserts the queued increments dated at or before "now" (the strapdown attitude's time),
    // oldest date first. Returns how many were inserted.
    int insertDue(double now, Eigen::Quaterniond& attitude)
    {
        int inserted = 0;
        std::stable_sort(queue_.begin(), queue_.end(),
                         [](const Increment& a, const Increment& b) { return a.at < b.at; });
        while (!queue_.empty() && queue_.front().at <= now + kEps) {
            const Increment inc = queue_.front();
            queue_.erase(queue_.begin());
            if (!attitude.coeffs().allFinite() || attitude.norm() < 1e-6)
                continue;
            // What the integration turned the attitude by after the increment's time, oldest
            // first; the step the date falls into contributes only its part after the date.
            // Older than what is remembered: the remembered part (best effort).
            Eigen::Quaterniond since = Eigen::Quaterniond::Identity();
            for (const Step& step : steps_) {
                if (step.end <= inc.at + kEps)
                    continue;
                const Eigen::Quaterniond turned = step.start < inc.at - kEps
                    ? body_gyro_step(step.rate, step.end - inc.at)
                    : step.rotation;
                since = (since * turned).normalized();
            }
            attitude = (attitude * since.conjugate() * inc.rotation * since).normalized();
            ++inserted;
        }
        return inserted;
    }

private:
    struct Step
    {
        double start;                 // attitude time before the step
        double end;                   // attitude time after it
        Eigen::Vector3d rate;         // body rate it integrated
        Eigen::Quaterniond rotation;  // what it turned the attitude by
    };

    std::deque<Step> steps_;   // oldest first
    std::vector<Increment> queue_;
};
