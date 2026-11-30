// A dated attitude increment goes into a strapdown attitude at the attitude time it belongs
// to, whatever the order and the latency of its arrival, and even when that time falls
// inside one of the attitude's own integration steps.
//
// g++ -std=c++17 -O1 -I/usr/include/eigen3 test/attitude_increment_inserter_test.cpp -o /tmp/ait && /tmp/ait
#include "../src/attitude_increment_inserter.h"
#include "../src/imu_strapdown.h"

#include <cmath>
#include <cstdio>
#include <stdexcept>

namespace
{
    void require(bool condition, const char *message)
    {
        if (!condition)
            throw std::runtime_error(message);
    }

    typedef Eigen::Quaterniond Q;
    constexpr double DEG = M_PI / 180.0;

    Q rotVec(double x, double y, double z)
    {
        const Eigen::Vector3d v(x * DEG, y * DEG, z * DEG);
        return Q(Eigen::AngleAxisd(v.norm(), v.normalized()));
    }

    Eigen::Vector3d rate(double x, double y, double z)
    {
        return Eigen::Vector3d(x * DEG, y * DEG, z * DEG);
    }

    bool same(const Q& a, const Q& b)
    {
        return a.angularDistance(b) < 1e-12;
    }

    // The strapdown attitude at time t of an attitude that integrated "rate" from "attitude"
    // over dt, with the integration step reported to the inserter.
    Q integrate(AttitudeIncrementInserter& inserter, const Q& attitude, const Eigen::Vector3d& w, double dt, double t)
    {
        const Q next = integrate_body_gyro(attitude, w, dt);
        inserter.onStep(t, w, dt);
        return next;
    }
}

int main()
{
    // Level at 100.000 s, turned 90 deg about z by 100.010 s, 30 deg about x by 100.020 s.
    const double t0 = 100.0, t1 = 100.010, t2 = 100.020;
    const Q yaw90 = rotVec(0, 0, 90), roll30 = rotVec(30, 0, 0), pitch20 = rotVec(0, 20, 0);
    const Q afterYaw = yaw90, now = afterYaw * roll30;

    // dated after both integration steps: onto the end
    {
        AttitudeIncrementInserter inserter;
        inserter.seed(t0);
        inserter.onStep(t1, rate(0, 0, 9000), 0.010);
        inserter.onStep(t2, rate(3000, 0, 0), 0.010);
        Q attitude = now;
        require(inserter.push(t2, pitch20), "");
        require(inserter.insertDue(t2, attitude) == 1, "one increment inserted");
        require(same(attitude, now * pitch20), "dated after the last step: appended");
        require(inserter.insertDue(t2, attitude) == 0, "inserted exactly once");
        require(inserter.queueSize() == 0, "nothing left queued");
    }
    // dated 1 ms into the roll step (the yaw is over): 3 deg of roll, then the increment,
    // then the other 27 - not where an undated one would go
    {
        AttitudeIncrementInserter inserter;
        inserter.seed(t0);
        inserter.onStep(t1, rate(0, 0, 9000), 0.010);
        inserter.onStep(t2, rate(3000, 0, 0), 0.010);
        Q attitude = now;
        inserter.push(t1 + 0.001, pitch20);
        require(inserter.insertDue(t2, attitude) == 1, "one increment inserted");
        require(same(attitude, afterYaw * rotVec(3, 0, 0) * pitch20 * rotVec(27, 0, 0)), "dated inside the roll step");
        require(attitude.angularDistance(now * pitch20) > 5.0 * DEG, "... which is not where it would go undated");
    }
    // dated exactly at a step's end time: after the step that ended then
    {
        AttitudeIncrementInserter inserter;
        inserter.seed(t0);
        inserter.onStep(t1, rate(0, 0, 9000), 0.010);
        inserter.onStep(t2, rate(3000, 0, 0), 0.010);
        Q attitude = now;
        inserter.push(t1, pitch20);
        inserter.insertDue(t2, attitude);
        require(same(attitude, afterYaw * pitch20 * roll30), "dated at a step time: after that step");
    }
    // dated 1 ms into the yaw step (9 deg of it done), i.e. before most of both
    {
        AttitudeIncrementInserter inserter;
        inserter.seed(t0);
        inserter.onStep(t1, rate(0, 0, 9000), 0.010);
        inserter.onStep(t2, rate(3000, 0, 0), 0.010);
        Q attitude = now;
        inserter.push(t0 + 0.001, pitch20);
        inserter.insertDue(t2, attitude);
        require(same(attitude, rotVec(0, 0, 9) * pitch20 * rotVec(0, 0, 81) * roll30), "dated inside the first step");
    }
    // dated inside a step: that step splits at the date. The controller's attitude task keeps
    // its own clock, so this is where its dates land.
    {
        // a single-axis step of 5 deg over 10 ms, the date 5 ms in
        AttitudeIncrementInserter inserter;
        inserter.seed(t0);
        inserter.onStep(t1, rate(0, 0, 9000), 0.010);
        Q attitude = integrate(inserter, afterYaw, rate(0, 0, 500), 0.010, t2);
        inserter.push(t1 + 0.005, pitch20);
        require(inserter.insertDue(t2, attitude) == 1, "inserted");
        const Q yawHalf = rotVec(0, 0, 2.5);
        require(same(attitude, afterYaw * yawHalf * pitch20 * yawHalf), "dated inside a step: split there");
        // a 200 / 250 deg/s roll-pitch step of 5 ms, the date 2.7 ms in (27 mdeg of rotation
        // misplaced by 1.1 deg of pitch if the whole step were taken as "before")
        AttitudeIncrementInserter multi;
        multi.seed(t0);
        const Eigen::Vector3d w = rate(200, 250, 0);
        Q turned = integrate(multi, afterYaw, w, 0.005, t1 + 0.005);
        multi.push(t1 + 0.0027, pitch20);
        require(multi.insertDue(t1 + 0.005, turned) == 1, "inserted");
        require(same(turned, afterYaw * body_gyro_step(w, 0.0027) * pitch20 * body_gyro_step(w, 0.0023)),
                "dated inside a roll-pitch step: split there");
    }
    // Seeding. The controller applies an increment, then builds the IMU frame that contains
    // it and announces it just before that frame.
    {
        // heard before the seed frame: in the controller's attitude the strapdown starts from
        AttitudeIncrementInserter inserter;
        inserter.push(t0 - 0.001, pitch20);
        inserter.seed(t0);
        inserter.onStep(t1, rate(0, 0, 9000), 0.010);
        Q attitude = yaw90;
        require(inserter.insertDue(t1, attitude) == 0, "an increment heard before the seed is dropped");
        require(same(attitude, yaw90), "... and the attitude is left alone");
        // heard after the seed frame although dated at or before its time: the frame the
        // seed came from was built before it was applied - it is not in that attitude
        AttitudeIncrementInserter late;
        late.seed(t0);
        late.onStep(t1, rate(0, 0, 9000), 0.010);
        require(late.push(t0, pitch20), "an increment heard after the seed is kept");
        Q late_attitude = yaw90;
        require(late.insertDue(t1, late_attitude) == 1, "... and inserted before everything since");
        require(same(late_attitude, pitch20 * yaw90), "inserted at the seed time");
    }
    // arrival order and latency do not matter
    {
        const Q pitch10 = rotVec(0, 10, 0);
        Q early, late, shuffled;
        {
            AttitudeIncrementInserter inserter;   // both heard of before the strapdown got there
            inserter.seed(t0 - 0.030);
            inserter.push(t1 + 0.001, pitch20);
            inserter.push(t0 + 0.001, pitch10);
            Q attitude = Q::Identity();
            attitude = integrate(inserter, attitude, rate(0, 0, 9000), 0.010, t1);
            const int first = inserter.insertDue(t1, attitude);
            attitude = integrate(inserter, attitude, rate(3000, 0, 0), 0.010, t2);
            require(first + inserter.insertDue(t2, attitude) == 2, "both inserted once their time came");
            early = attitude;
        }
        {
            AttitudeIncrementInserter inserter;   // heard of after everything, newest first
            inserter.seed(t0);
            Q attitude = Q::Identity();
            attitude = integrate(inserter, attitude, rate(0, 0, 9000), 0.010, t1);
            attitude = integrate(inserter, attitude, rate(3000, 0, 0), 0.010, t2);
            inserter.push(t1 + 0.001, pitch20);
            inserter.push(t0 + 0.001, pitch10);
            inserter.insertDue(t2, attitude);
            late = attitude;
        }
        {
            AttitudeIncrementInserter inserter;   // one in the middle of the flight, one at the end
            inserter.seed(t0);
            Q attitude = Q::Identity();
            attitude = integrate(inserter, attitude, rate(0, 0, 9000), 0.010, t1);
            inserter.push(t0 + 0.001, pitch10);
            inserter.insertDue(t1, attitude);
            attitude = integrate(inserter, attitude, rate(3000, 0, 0), 0.010, t2);
            inserter.push(t1 + 0.001, pitch20);
            inserter.insertDue(t2, attitude);
            shuffled = attitude;
        }
        const Q expected = rotVec(0, 0, 9) * pitch10 * rotVec(0, 0, 81) * rotVec(3, 0, 0) * pitch20 * rotVec(27, 0, 0);
        require(same(early, expected) && same(late, expected) && same(shuffled, expected),
                "the same increments give the same attitude whenever they arrived");
    }
    // an increment dated ahead of the strapdown attitude waits for its time
    {
        AttitudeIncrementInserter inserter;
        inserter.seed(t0);
        inserter.onStep(t1, rate(0, 0, 9000), 0.010);
        inserter.onStep(t2, rate(3000, 0, 0), 0.010);
        inserter.push(t2 + 0.005, pitch20);
        Q attitude = now;
        require(inserter.insertDue(t2, attitude) == 0, "dated ahead: not yet");
        require(same(attitude, now), "... the attitude is left alone");
        attitude = integrate(inserter, attitude, rate(0, 0, 500), 0.010, t2 + 0.010);
        require(inserter.insertDue(t2 + 0.010, attitude) == 1, "inserted once the attitude reached that time");
        // Dated 5 ms into that step: in the middle of it.
        require(same(attitude, now * rotVec(0, 0, 2.5) * pitch20 * rotVec(0, 0, 2.5)), "dated inside the new step");
    }
    // nothing to turn, or not a number: ignored
    {
        AttitudeIncrementInserter inserter;
        inserter.seed(t0);
        inserter.push(t1, Q::Identity());
        inserter.push(t1, Q(NAN, 0, 0, 1));
        inserter.push(NAN, pitch20);
        inserter.push(1e300, Q(0, 0, 0, 0));
        inserter.onStep(NAN, rate(1, 0, 0), 0.01);
        inserter.onStep(t1, rate(1, 0, 0), -0.01);
        Q attitude = now;
        require(inserter.insertDue(t2, attitude) == 0 && same(attitude, now), "garbage is ignored");
    }
    // older than what is remembered: the remembered steps are what it can be taken across
    {
        AttitudeIncrementInserter inserter;
        inserter.seed(t0);
        Q attitude = Q::Identity();
        Q forgotten = Q::Identity();
        const double dt = 0.005;
        for (int i = 0; i < 20; ++i) {
            attitude = integrate(inserter, attitude, rate(0, 0, 1.0 / dt), dt, t0 + dt * (i + 1));
            if (i < 4)
                forgotten = forgotten * rotVec(0, 0, 1);
        }
        inserter.push(t0 + 0.001, pitch20);
        require(inserter.insertDue(t0 + 20 * dt, attitude) == 1, "still inserted");
        // G = the last 16 steps only, so the result is the first 4 steps, then the rest as if
        // the increment had been dated after them
        require(same(attitude, forgotten * pitch20 * rotVec(0, 0, 16)), "best effort across the remembered steps");
    }

    // End to end at 200 Hz in a 200 / 250 deg/s roll-pitch: 2.7 ms into frame 200 the body
    // makes a 60 deg step about y that the gyro does not carry. The increment is dated at
    // that instant and arrives four frames late. The strapdown attitude ends where the body
    // really is.
    {
        const Eigen::Vector3d w = rate(200, 250, 0);
        const Q step60 = rotVec(0, 60, 0);
        const double dt = 0.005, into = 0.0027;
        const double t_start = 50.0;
        Q truth = Q::Identity();
        AttitudeIncrementInserter inserter;
        inserter.seed(t_start);
        Q strapdown = Q::Identity();
        for (int k = 1; k <= 400; ++k) {
            const double t = t_start + k * dt;
            truth = (truth * body_gyro_step(w, k == 200 ? into : dt)).normalized();
            if (k == 200)
                truth = (truth * step60).normalized();   // the rotation the gyro does not carry
            if (k == 200)
                truth = (truth * body_gyro_step(w, dt - into)).normalized();
            strapdown = integrate(inserter, strapdown, w, dt, t);
            if (k == 203)                                 // dated at the instant of the step, heard of 3 frames late
                inserter.push(t_start + 199 * dt + into, step60);
            inserter.insertDue(t, strapdown);
            if (k == 202)
                require(strapdown.angularDistance(truth) > 55 * DEG, "before the increment arrives: the step is missing");
        }
        require(strapdown.angularDistance(truth) < 1e-9, "after it: the strapdown attitude is the body's attitude");
    }

    std::printf("attitude_increment_inserter_test: OK\n");
    return 0;
}
