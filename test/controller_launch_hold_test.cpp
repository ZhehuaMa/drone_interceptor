// Unit tests of the ground-launch boost with the attitude held (AdvancedHybridController,
// src/advanced_hybrid_controller.h): the craft sits on a latch in the attitude it was mounted
// in, so while the latch holds nothing of the guidance is followed, the attitude is held as a
// whole (the rotation back to the launch attitude, whatever the camera boresight) and the thrust
// is a fixed thrust-to-weight along the body axis, the same at any launch inclination.
// The exits by speed and by timeout pinned here are the FALLBACK since 2026-12-03 (no
// accelerometer reading): the designed exit is the latch release seen in the accelerometer,
// pinned by controller_launch_release_test.cpp. These tests pass no accelerometer reading, so
// they are unchanged. The former behaviour (attitude_hold off: pitch toward the target within
// max_tilt_deg of vertical) is pinned by controller_thrust_test.cpp; here it only has to stay
// what it was.
//
//   g++ -std=c++17 -O1 -I/usr/include/eigen3 test/controller_launch_hold_test.cpp -o /tmp/launch_hold && /tmp/launch_hold
#include "../src/advanced_hybrid_controller.h"

#include <cmath>
#include <cstdio>
#include <limits>
#include <stdexcept>
#include <vector>

namespace
{
    int checks = 0;

    void require(bool condition, const char* message)
    {
        ++checks;
        if (!condition)
            throw std::runtime_error(message);
    }

    constexpr double G = 9.81;

    AdvancedHybridController controller_with(double k_att, double k_yaw)
    {
        const double half_v = std::atan((960.0 / 1536.0) * std::tan(36.0 * M_PI / 180.0));
        AdvancedHybridController c(3.5, k_att, k_yaw, 20.0, 65.0, half_v,
                                   36.0 * M_PI / 180.0, 0.65, 12.0, true,
                                   0.0, 3.0, 5.0, 12.0, 2.0, 0.15, 68.0, 30.0);
        c.set_gimbal(true);
        c.set_vertical_climb(20.0, 20.0, 1.5, 2.0);
        c.set_guidance_tuning(2.0, 4.0, 12.0, 0.0, 0.5, 10.0, 0.0);
        return c;
    }

    // The launch attitude: the craft mounted nose-down by `nose_down_deg` on the rail (the
    // AirSim tray: 44 deg), i.e. its thrust axis tilted that far from vertical toward +x.
    Eigen::Matrix3d mounted(double nose_down_deg)
    {
        return Eigen::AngleAxisd(nose_down_deg * M_PI / 180.0, Eigen::Vector3d::UnitY()).toRotationMatrix();
    }

    struct State {
        Eigen::Matrix3d R = Eigen::Matrix3d::Identity();
        double az_bore = 0.0;            // measured camera boresight azimuth (world)
        double los_az_err = 0.0;
        double dz = 0.0;                 // target height over the craft, 30 m ahead
        double t = 0.0;
        double v_z = 0.0;
        Eigen::Vector3d v_own = Eigen::Vector3d::Zero();
        double yaw_ff = 0.0;
    };

    // One control tick: [thrust, wx, wy, wz]; the target 30 m ahead at height dz.
    std::vector<double> tick(AdvancedHybridController& c, const State& s)
    {
        const Eigen::Vector3d relative(30.0, 0.0, s.dz);
        const double elevation = std::atan2(s.dz, 30.0);
        LesoInput leso;
        leso.active = true;
        leso.yaw_rate_ff = s.yaw_ff;
        return c.compute_control(s.R, s.az_bore, s.los_az_err, relative, Eigen::Vector3d::Zero(),
                                 elevation, s.t, 0.0, 35.0, s.v_z, 0.0, 0.0,
                                 Eigen::Vector3d::Zero(), elevation, false, false, leso, s.v_own);
    }

    double rate(const std::vector<double>& cmd)
    {
        return std::hypot(cmd[1], std::hypot(cmd[2], cmd[3]));
    }

    // The controller of controller_thrust_test.cpp (K_att 5, K_yaw 5, max body rate 3 rad/s).
    AdvancedHybridController controller() { return controller_with(5.0, 5.0); }

    void set_hold(AdvancedHybridController& c, double exit_speed = 3.0, double thrust_g = 2.0)
    {
        c.set_launch_boost(8.0, exit_speed, 3.0, 25.0, true, thrust_g);
        c.begin_ground_launch();
    }
}

int run()
{
    // ---- 1. at the launch attitude nothing moves, whatever the inclination ------------------
    // Level, 15, 30, 44 (the AirSim tray) and 60 deg: the first command of the held boost asks
    // for no rotation and holds the heading. The former behaviour moves: mounted level it pitches
    // toward the guidance's demand (~12.9 deg nose-down here, inside the 25 deg cap), from
    // 15 deg on it pitches back toward vertical, at more than 1 rad/s from 30 deg on.
    for (double deg : {0.0, 15.0, 30.0, 44.0, 60.0}) {
        State s; s.R = mounted(deg); s.dz = 10.0; s.los_az_err = 0.2;
        auto hold = controller(); set_hold(hold);
        const auto h = tick(hold, s);
        char msg[160];
        std::snprintf(msg, sizeof msg, "held boost at a %.0f deg launch attitude: no rotation asked (%.3f rad/s)", deg, rate(h));
        require(rate(h) < 1e-9, msg);
        auto former = controller(); former.set_launch_boost(8.0, 3.0, 3.0, 25.0); former.begin_ground_launch();
        const auto f = tick(former, s);
        if (deg == 0.0) {
            std::snprintf(msg, sizeof msg, "former boost mounted level: pitches toward the cap (wy = %.3f)", f[2]);
            require(f[2] > 0.5, msg);
        } else {
            std::snprintf(msg, sizeof msg, "former boost at a %.0f deg launch attitude: the pitch-back toward vertical (wy = %.3f)", deg, f[2]);
            require(f[2] < (deg >= 30.0 ? -1.0 : 0.0), msg);
        }
        std::snprintf(msg, sizeof msg, "held boost at %.0f deg is still on after the first tick", deg);
        require(hold.launch_boost_active(), msg);
    }
    // The first command of the held boost asks for no yaw although the target is 0.2 rad beside
    // the boresight and the LESO yaw lock feeds 0.3 rad/s: the heading is where it was.
    {
        State s; s.los_az_err = 0.2; s.yaw_ff = 0.3; s.dz = 10.0;
        auto c = controller(); set_hold(c);
        const auto h = tick(c, s);
        require(std::abs(h[3]) < 1e-9, "held boost: the LOS azimuth is not chased and the yaw lock is not followed");
        // The camera boresight plays no part: wherever it points to, nothing moves at the launch attitude.
        State a = s; a.az_bore = 2.3; a.los_az_err = 0.4; a.yaw_ff = 0.9;
        auto anywhere = controller(); set_hold(anywhere);
        require(rate(tick(anywhere, a)) < 1e-9, "held boost: the camera boresight does not enter the hold");
        auto former = controller(); former.set_launch_boost(8.0, 3.0, 3.0, 25.0); former.begin_ground_launch();
        const auto f = tick(former, s);
        require(std::abs(f[3] - (5.0 * 0.2 + 0.3)) < 1e-9, "former boost follows the LOS azimuth and the yaw lock (reference for the test)");
    }

    // ---- 2. the boost's thrust is along the body axis, the same at any inclination ------------
    // A co-altitude target (the guidance asks hover thrust): the held boost asks exactly 2 g of
    // thrust-to-weight at every launch attitude, where the former floor (8 m/s^2 of VERTICAL
    // acceleration) asks 8 + g over the cosine of the tilt - 35.6 m/s^2 at 60 deg.
    for (double deg : {0.0, 15.0, 30.0, 44.0, 60.0}) {
        State s; s.R = mounted(deg);
        auto hold = controller(); set_hold(hold);
        const auto h = tick(hold, s);
        char msg[160];
        std::snprintf(msg, sizeof msg, "held boost at %.0f deg on a co-altitude target: thrust %.3f, expected 2 g = %.3f", deg, h[0], 2.0 * G);
        require(std::abs(h[0] - 2.0 * G) < 1e-9, msg);
        auto plain = controller();
        const auto p = tick(plain, s);
        require(p[0] <= 2.0 * G + 1e-9, "reference for the test: without the boost the co-altitude target asks no more than 2 g");
        auto former = controller(); former.set_launch_boost(8.0, 3.0, 3.0, 25.0); former.begin_ground_launch();
        const auto f = tick(former, s);
        std::snprintf(msg, sizeof msg, "former boost at %.0f deg: thrust %.3f, expected (8 + g) / cos(tilt) = %.3f", deg, f[0], (8.0 + G) / std::cos(deg * M_PI / 180.0));
        require(std::abs(f[0] - (8.0 + G) / std::cos(deg * M_PI / 180.0)) < 1e-9, msg);
    }
    // Whatever the guidance asks: a target 10 m up has the guidance ask more than 2 g, and the
    // held boost still asks exactly 2 g - it is the boost's thrust, not a floor under the
    // guidance's demand. (Following the demand along a tilted launch axis was the first version:
    // 25 m/s^2 of vertical demand at 44 deg is 4.9 g along the axis for over a second, and the
    // craft reached the balloon 1.3 s early, climbing 13 m/s, 0.65-0.71 m beside it, in 3 of 4
    // AirSim flights.) The guidance's demand resumes when the boost ends.
    for (double deg : {0.0, 44.0}) {
        State s; s.R = mounted(deg); s.dz = 10.0;
        auto plain = controller();
        const auto p = tick(plain, s);
        require(p[0] > 2.0 * G, "reference for the test: the climb to a target 10 m up asks more than 2 g");
        auto hold = controller(); set_hold(hold);
        const auto h = tick(hold, s);
        char msg[160];
        std::snprintf(msg, sizeof msg, "held boost at %.0f deg, target 10 m up: thrust %.3f, expected 2 g = %.3f (the guidance alone asks %.3f)", deg, h[0], 2.0 * G, p[0]);
        require(std::abs(h[0] - 2.0 * G) < 1e-9, msg);
        // The guidance's thrust is back once the boost ends: a held boost that ends on its first
        // tick (the exit speed is already built) gives the guidance's thrust, to the digit.
        s.v_z = 4.0;
        auto flying = controller(); set_hold(flying);
        const auto f = tick(flying, s);
        auto plain_flying = controller();
        const auto pf = tick(plain_flying, s);
        require(!flying.launch_boost_active() && std::abs(f[0] - pf[0]) < 1e-12,
                "held boost: the guidance's thrust is back once the boost ends");
    }
    // A nearly horizontal launch attitude (80 deg): the throttle law divides by a cosine that is
    // floored there (the body up axis' world-z component at least max(cos(max_tilt + 0.2), 0.25),
    // which is the 0.25 with the 65 deg cap of this controller). The thrust must be expressed
    // with the same floored cosine, or the craft would get less than 2 g: a target 10 m below
    // (the guidance alone asks the 2 m/s^2 throttle minimum).
    {
        State s; s.R = mounted(80.0); s.dz = -10.0;
        auto plain = controller();
        const auto p = tick(plain, s);
        require(p[0] < 2.0 * G, "reference for the test: the descent to a target 10 m below asks less than 2 g");
        auto c = controller(); set_hold(c);
        const auto h = tick(c, s);
        char msg[160];
        std::snprintf(msg, sizeof msg, "held boost at 80 deg, target 10 m below: thrust %.3f, expected 2 g = %.3f (guidance alone %.3f)", h[0], 2.0 * G, p[0]);
        require(std::abs(h[0] - 2.0 * G) < 1e-9, msg);
        require(rate(h) < 1e-9, "held boost at 80 deg: no rotation asked");
    }
    // The thrust is 2 g along the body axis wherever the body actually is, not only at the
    // launch attitude: the throttle law divides by the CURRENT cosine, so must the boost. Mounted
    // 44 deg, the body 20 / 60 / 80 deg off on the next tick (a co-altitude target): exactly 2 g,
    // and the rate command points back toward the launch attitude.
    {
        State s; s.R = mounted(44.0);
        auto c = controller(); set_hold(c);
        tick(c, s);
        for (double body : {20.0, 60.0, 80.0}) {
            s.t += 0.01; s.R = mounted(body);
            const auto h = tick(c, s);
            char msg[160];
            std::snprintf(msg, sizeof msg, "held boost, launch 44 deg, body at %.0f deg: thrust %.4f, expected 2 g = %.3f", body, h[0], 2.0 * G);
            require(std::abs(h[0] - 2.0 * G) < 1e-9, msg);
            std::snprintf(msg, sizeof msg, "held boost, launch 44 deg, body at %.0f deg: the rate command points back toward the launch attitude (wy = %.3f)", body, h[2]);
            require((body < 44.0 && h[2] > 0.0) || (body > 44.0 && h[2] < 0.0), msg);
        }
        require(c.launch_boost_active(), "held boost: still on while the body is off its launch attitude");
    }
    // Another thrust, another value.
    {
        State s; s.R = mounted(44.0);
        auto c = controller(); set_hold(c, 3.0, 2.5);
        require(std::abs(tick(c, s)[0] - 2.5 * G) < 1e-9, "the floor follows launch.thrust_g");
    }

    // ---- 3. a disturbance of the attitude is corrected back toward the launch attitude -------
    // Mounted 44 deg nose-down, the body 4 deg short of it on the next tick: the command is the
    // rate law's, toward the launch attitude (K_att x 4 deg nose-down, nothing else).
    {
        State s; s.R = mounted(44.0); s.dz = 10.0; s.los_az_err = 0.2;
        auto c = controller(); set_hold(c);
        require(rate(tick(c, s)) < 1e-9, "held boost: nothing to correct at the launch attitude");
        s.t = 0.01; s.R = mounted(40.0);
        const auto h = tick(c, s);
        char msg[160];
        std::snprintf(msg, sizeof msg, "held boost, body 4 deg short of the launch attitude: wy = %.4f, expected %.4f", h[2], 5.0 * 4.0 * M_PI / 180.0);
        require(std::abs(h[2] - 5.0 * 4.0 * M_PI / 180.0) < 0.02, msg);
        require(std::abs(h[1]) < 0.02 && std::abs(h[3]) < 0.02, "held boost: a pitch disturbance asks for no roll or yaw");
    }
    // Mounted level, the body rolled 0.1 rad on the next tick: roll back at K_att x 0.1.
    {
        State s; s.dz = 10.0; s.los_az_err = 0.2;
        auto c = controller(); set_hold(c);
        tick(c, s);
        s.t = 0.01; s.R = Eigen::AngleAxisd(0.1, Eigen::Vector3d::UnitX()).toRotationMatrix();
        const auto h = tick(c, s);
        require(std::abs(h[1] + 5.0 * 0.1) < 0.02, "held boost: a roll disturbance is rolled back at K_att x the angle");
        require(std::abs(h[2]) < 0.02 && std::abs(h[3]) < 0.02, "held boost: a roll disturbance asks for no pitch or yaw");
        // A heading disturbance: the body turned 0.05 rad about the vertical is turned back at
        // K_att x 0.05, nothing else - and with K_att 4, K_yaw 7 at 4 x 0.05 (the hold is the
        // attitude law's, not the heading channel's).
        for (double k_att : {5.0, 4.0}) {
            auto d = controller_with(k_att, 7.0); set_hold(d);
            s.R = Eigen::Matrix3d::Identity(); s.t = 0.0; s.az_bore = 0.0;
            tick(d, s);
            s.t = 0.01; s.R = Eigen::AngleAxisd(0.05, Eigen::Vector3d::UnitZ()).toRotationMatrix(); s.az_bore = 1.7;
            const auto y = tick(d, s);
            char msg[160];
            std::snprintf(msg, sizeof msg, "held boost: a heading disturbance of 0.05 rad is turned back at K_att x 0.05 (wz = %.4f, K_att %.0f)", y[3], k_att);
            require(std::abs(y[3] + k_att * 0.05) < 1e-9 && std::abs(y[1]) < 1e-9 && std::abs(y[2]) < 1e-9, msg);
        }
        // Closed loop, a tilted launcher: the body follows the commanded body rates with a 50 ms
        // lag; the camera is mounted on the body, aimed `camera_deg` above the horizon while the
        // craft sits on the tray, and its boresight azimuth is handed in as the node hands it in
        // (boresightAzimuth). A 1 deg disturbance about any body axis decays - about the thrust
        // axis too, with the camera pointed steeply, where the earlier pair "thrust axis +
        // boresight azimuth" fed itself (a 1 deg roll about the thrust axis moved the boresight
        // azimuth by sin(tray) / cos(camera): 1.5 / 2.3 / 4.2 deg of error at 0.3 / 0.8 / 1.5 s
        // on the 44 deg tray with the camera 60 deg up, 30 deg at 1.5 s with it 70 deg up).
        for (double tray : {15.0, 30.0, 44.0, 60.0}) {
            for (double camera_deg : {30.0, 60.0, 80.0}) {
                for (int axis = 0; axis < 3; ++axis) {
                // the craft sits nose-down by `tray`: the camera's elevation in the body frame is
                // the one it has in the world plus the tray angle
                const Eigen::Matrix3d R_b2c = Eigen::AngleAxisd((90.0 - (camera_deg + tray)) * M_PI / 180.0, Eigen::Vector3d::UnitY()).toRotationMatrix();
                State q; q.R = mounted(tray); q.los_az_err = 0.3; q.dz = 10.0;
                auto cl = controller(); set_hold(cl);
                tick(cl, q);                                   // the capture, at the launch attitude
                const Eigen::Matrix3d launch = q.R;
                Eigen::Vector3d seed_body = Eigen::Vector3d::Zero(); seed_body[axis] = 0.0174533;
                q.R = Eigen::AngleAxisd(0.0174533, (launch * seed_body).normalized()) * launch;
                Eigen::Vector3d omega = Eigen::Vector3d::Zero();   // world
                double e03 = 9.0, e08 = 9.0, e15 = 9.0;
                for (int k = 1; k <= 150; ++k) {
                    q.t = 0.01 * k;
                    const Eigen::Matrix3d R_c2n = q.R * R_b2c;
                    q.az_bore = boresightAzimuth(q.R, &R_c2n);
                    const auto cmd = tick(cl, q);
                    const Eigen::Vector3d cmd_world = q.R * Eigen::Vector3d(cmd[1], cmd[2], cmd[3]);
                    omega += (0.01 / 0.05) * (cmd_world - omega);
                    if (omega.norm() > 1e-12)
                        q.R = Eigen::AngleAxisd(std::min(omega.norm() * 0.01, M_PI), omega.normalized()) * q.R;
                    const Eigen::Matrix3d back = launch * q.R.transpose();
                    const double err = 180.0 / M_PI * std::acos(std::clamp(0.5 * (back.trace() - 1.0), -1.0, 1.0));
                    if (k == 30) e03 = err;
                    if (k == 80) e08 = err;
                    if (k == 150) e15 = err;
                }
                    char msg[220];
                    std::snprintf(msg, sizeof msg, "held boost closed loop, launcher %.0f deg, camera %.0f deg up, 1 deg about body axis %d: attitude error %.2f / %.2f / %.2f deg at 0.3 / 0.8 / 1.5 s",
                                  tray, camera_deg, axis, e03, e08, e15);
                    require(e03 < 0.65 && e08 < 0.30 && e15 < 0.15, msg);
                }
            }
        }
    }

    // ---- 4. what ends the held boost -------------------------------------------------------------
    // The speed along the LAUNCH axis: mounted 60 deg, climbing 1.5 m/s while moving at 4 m/s
    // along the launch axis - the craft has left the rail. The climb rate alone (1.5) would not.
    {
        State s; s.R = mounted(60.0); s.v_z = 1.5; s.dz = 10.0;
        s.v_own = 4.0 * (s.R * Eigen::Vector3d::UnitZ());
        auto c = controller(); set_hold(c);
        tick(c, s);
        require(!c.launch_boost_active(), "held boost ends at exit_speed along the launch axis");
        // The same climb, straight up (0.75 m/s along the launch axis): still boosting, floor on
        // (a co-altitude target, so that the guidance alone asks less than the floor).
        s.v_own = Eigen::Vector3d(0.0, 0.0, 1.5); s.dz = 0.0;
        auto k = controller(); set_hold(k);
        const auto still = tick(k, s);
        require(k.launch_boost_active() && std::abs(still[0] - 2.0 * G) < 1e-9,
                "held boost stays on below exit_speed along the launch axis and below the climb rate");
        // No own velocity given: the climb rate alone ends it, as before.
        s.v_own = Eigen::Vector3d::Zero(); s.v_z = 3.5;
        auto q = controller(); set_hold(q);
        tick(q, s);
        require(!q.launch_boost_active(), "held boost ends at exit_speed of climb rate");
        // A speed across the launch axis is not along it.
        s.v_z = 0.0; s.v_own = Eigen::Vector3d(0.0, 5.0, 0.0);
        auto x = controller(); set_hold(x);
        tick(x, s);
        require(x.launch_boost_active(), "held boost: a speed across the launch axis does not end it");
        // The former behaviour does not use the launch axis: still boosting at 1.5 m/s of climb.
        s.v_own = 4.0 * (s.R * Eigen::Vector3d::UnitZ()); s.v_z = 1.5;
        auto former = controller(); former.set_launch_boost(8.0, 3.0, 3.0, 25.0); former.begin_ground_launch();
        tick(former, s);
        require(former.launch_boost_active(), "former boost ends on the climb rate alone (unchanged)");
    }
    // The safety timeout, and the first tick already flying.
    {
        State s; s.R = mounted(44.0);
        auto c = controller(); set_hold(c);
        tick(c, s);
        s.t = 2.99;
        tick(c, s);
        require(c.launch_boost_active(), "held boost: on at 2.99 s after its first tick");
        s.t = 3.01;
        tick(c, s);
        require(!c.launch_boost_active(), "held boost: off past max_duration");
        s.t = 0.0; s.v_z = 4.0;
        auto f = controller(); set_hold(f);
        tick(f, s);
        require(!f.launch_boost_active(), "held boost: a mission that starts with the exit speed already built does not boost");
    }

    // ---- 5. after the boost the guidance is followed ------------------------------------------------
    // Mounted 44 deg nose-down on a co-altitude target 30 m ahead: once the craft flies, the
    // thrust is no longer floored and the attitude reference leaves the launch attitude.
    {
        State s; s.R = mounted(44.0);
        auto c = controller(); set_hold(c);
        const auto first = tick(c, s);
        require(std::abs(first[0] - 2.0 * G) < 1e-9, "held boost: floored while it lasts");
        s.t = 0.01; s.v_z = 4.0;
        const auto next = tick(c, s);
        require(!c.launch_boost_active(), "held boost ends at the exit speed of climb rate");
        require(next[0] < first[0], "held boost: the thrust floor is gone once it ends (a 4 m/s climb on a co-altitude target is braked)");
        // The attitude reference leaves the launch attitude through the reference EMA (0.15 s):
        // the rate command grows over the next ticks toward the guidance's tilt.
        double away = 0.0;
        for (int k = 2; k < 22; ++k) {
            s.t = 0.01 * k; s.v_z = 4.0;
            away = std::max(away, rate(tick(c, s)));
        }
        require(away > 0.3, "held boost: the guidance's tilt is followed once it ends");
        // ... and so are the LOS azimuth and the LESO yaw lock: a level body after the boost with
        // the target 0.1 rad beside the boresight and 0.2 rad/s of yaw feedforward yaws at
        // K_yaw x 0.1 + 0.2, exactly as a controller that never boosted.
        State h; h.los_az_err = 0.1; h.yaw_ff = 0.2; h.v_z = 0.0;
        auto after = controller(); set_hold(after);
        const auto hdg_hold = tick(after, h);
        require(after.launch_boost_active() && std::abs(hdg_hold[3]) < 1e-9,
                "held boost: stays in hold on the first tick before yaw resumption");
        h.t = 0.01; h.v_z = 4.0;
        const auto hdg = tick(after, h);
        auto never_boosted = controller();
        State h_nb; h_nb.los_az_err = 0.1; h_nb.yaw_ff = 0.2; h_nb.v_z = 4.0; h_nb.t = 0.01;
        const auto nb = tick(never_boosted, h_nb);
        require(!after.launch_boost_active() && std::abs(hdg[3] - (5.0 * 0.1 + 0.2)) < 1e-12 && std::abs(hdg[3] - nb[3]) < 1e-12,
                "held boost: the LOS azimuth and the yaw lock are followed again once it ends");
    }

    // ---- 5b. on the rail for a while: the speed exits wait, the timeout flags a stall -------------
    // launch.min_duration: the held boost lasts at least this long after its first tick, the
    // craft's speed notwithstanding (the latch release and the rail transit). The timeout still
    // applies, and the former behaviour does not know the parameter.
    {
        State s; s.R = mounted(44.0); s.v_z = 4.0; s.t = 0.2;
        auto c = controller(); c.set_launch_boost(8.0, 3.0, 3.0, 25.0, true, 2.0, 0.5); c.begin_ground_launch();
        const auto h = tick(c, s);
        require(c.launch_boost_active() && std::abs(h[0] - 2.0 * G) < 1e-9,
                "min_duration: the speed does not end the held boost before it has passed");
        s.t = 0.69;
        tick(c, s);
        require(c.launch_boost_active(), "min_duration: still boosting just before it has passed");
        s.t = 0.71;
        tick(c, s);
        require(!c.launch_boost_active(), "min_duration: the speed ends the held boost once it has passed");
        s.t = 0.2;
        auto k = controller(); k.set_launch_boost(8.0, 3.0, 3.0, 25.0, true, 2.0, 0.5); k.begin_ground_launch();
        tick(k, s);
        s.t = 0.6; s.v_z = 0.0;
        tick(k, s);
        s.t = 3.21;                                  // 3.01 s after the boost's first tick at 0.2 s
        tick(k, s);
        require(!k.launch_boost_active(), "min_duration: the timeout ends the held boost all the same");
        auto f = controller(); f.set_launch_boost(8.0, 3.0, 3.0, 25.0, false, 2.0, 0.5); f.begin_ground_launch();
        s.t = 0.2; s.v_z = 4.0;
        tick(f, s);
        require(!f.launch_boost_active(), "min_duration: not read without the attitude hold");
        for (double bad : {-0.1, 3.0, 4.0, std::numeric_limits<double>::quiet_NaN()}) {
            bool rejected = false;
            try {
                auto x = controller();
                x.set_launch_boost(8.0, 3.0, 3.0, 25.0, true, 2.0, bad);
            } catch (const std::invalid_argument&) {
                rejected = true;
            }
            require(rejected, "a launch min_duration outside [0, max_duration) is rejected");
        }
    }
    // Running out of time with the craft not up to speed - the thrust floor below what the latch
    // needs - is flagged for the node to warn; up to speed on the launch axis at the timeout tick
    // it is not a stall, the former behaviour never flags, a new launch clears it.
    {
        State s; s.R = mounted(44.0);
        auto c = controller(); set_hold(c);
        tick(c, s);
        require(!c.launch_stalled() && std::abs(c.launch_axis_speed()) < 1e-12, "held boost: no stall while it lasts");
        s.t = 3.01; s.v_own = Eigen::Vector3d(0.4, 0.0, 0.2);
        tick(c, s);
        require(!c.launch_boost_active() && c.launch_stalled(), "held boost: out of time with the craft not up to speed is a stall");
        require(std::abs(c.launch_axis_speed() - s.v_own.dot(mounted(44.0).col(2))) < 1e-12, "launch_axis_speed: the craft's speed along the launch thrust axis");
        auto k = controller(); set_hold(k);
        State q; q.R = mounted(44.0);
        tick(k, q);
        q.t = 3.01; q.v_own = 3.5 * (q.R * Eigen::Vector3d::UnitZ());
        tick(k, q);
        require(!k.launch_boost_active() && !k.launch_stalled(), "held boost: up to speed along the launch axis at the timeout is no stall");
        auto f = controller(); f.set_launch_boost(8.0, 3.0, 3.0, 25.0); f.begin_ground_launch();
        State w;
        tick(f, w);
        w.t = 3.01;
        tick(f, w);
        require(!f.launch_boost_active() && !f.launch_stalled(), "former boost: never flags a stall");
        c.begin_ground_launch();
        require(!c.launch_stalled(), "a new launch clears the stall flag");
    }

    // ---- 6. the launch attitude is the one at the first boost tick, captured afresh --------------
    {
        State s; s.R = mounted(44.0); s.dz = 10.0;
        auto c = controller();
        c.set_launch_boost(8.0, 3.0, 3.0, 25.0, true, 2.0);
        c.begin_ground_launch();
        s.R = mounted(20.0);                              // armed on the ground, first tick elsewhere
        require(rate(tick(c, s)) < 1e-9, "the attitude at the first boost tick is the one held");
        s.t = 0.01; s.v_z = 4.0;
        tick(c, s);
        require(!c.launch_boost_active(), "reference for the test: the boost ended");
        c.reset_dynamic_state();                          // the node resets the controller at every mission start
        c.begin_ground_launch();
        s.t = 0.02; s.v_z = 0.0; s.R = mounted(50.0);      // a second launch: mounted differently
        require(rate(tick(c, s)) < 1e-9, "a new launch holds the new attitude, not the old one");
        c.reset_dynamic_state();
        require(!c.launch_boost_active(), "reset disarms the held boost");
        c.begin_ground_launch();
        c.cancel_launch();
        s.t = 0.03; s.R = mounted(10.0);
        tick(c, s);
        require(!c.launch_boost_active(), "cancel disarms the held boost");
        auto never = controller(); never.set_launch_boost(8.0, 3.0, 3.0, 25.0, true, 2.0);
        State grounded; grounded.R = mounted(10.0);
        const auto n = tick(never, grounded);
        require(!never.launch_boost_active() && n[0] <= 2.0 * G + 1e-9 && rate(n) > 0.1,
                "held boost must not fire without a ground launch (the guidance asks for the tilt, no floor)");
    }

    // ---- 7. the former behaviour is what it was ----------------------------------------------------
    // attitude_hold off: the own velocity handed in for the launch axis changes nothing.
    for (double deg : {0.0, 44.0}) {
        State s; s.R = mounted(deg); s.dz = 10.0;
        auto a = controller(); a.set_launch_boost(8.0, 3.0, 3.0, 25.0); a.begin_ground_launch();
        auto b = controller(); b.set_launch_boost(8.0, 3.0, 3.0, 25.0, false, 2.5); b.begin_ground_launch();
        auto c = controller(); c.set_launch_boost(8.0, 3.0, 3.0, 25.0); c.begin_ground_launch();
        for (int k = 0; k < 60; ++k) {
            s.t = k * 0.01; s.v_z = 0.05 * k; s.v_own = Eigen::Vector3d(0.08 * k, 0.0, 0.05 * k);
            const auto ca = tick(a, s), cb = tick(b, s);
            for (int i = 0; i < 4; ++i)
                require(std::abs(ca[i] - cb[i]) < 1e-12,
                        "former boost: the four-argument set_launch_boost is attitude_hold off and thrust_g 2.5");
            s.v_own = Eigen::Vector3d::Zero();
            const auto c0 = tick(c, s);
            s.v_own = Eigen::Vector3d(0.08 * k, 0.0, 0.05 * k);
            for (int i = 0; i < 4; ++i)
                require(std::abs(ca[i] - c0[i]) < 1e-12, "former boost: the own velocity changes nothing there");
        }
    }

    // ---- 7b. pursuit max_yaw_rate does not throttle the body-attitude hold; pi disturbance recovers --
    {
        auto c = controller();
        c.set_max_yaw_rate(0.15);
        set_hold(c);
        State s; s.R = Eigen::Matrix3d::Identity();
        tick(c, s);
        s.t = 0.01; s.R = Eigen::AngleAxisd(0.2, Eigen::Vector3d::UnitZ()).toRotationMatrix();
        const auto hold_z = tick(c, s);
        require(std::abs(hold_z[3] + 5.0 * 0.2) < 1e-9,
                "held boost: max_yaw_rate must not clamp body-Z attitude hold below max_body_rate");
        s.t = 0.02; s.R = Eigen::Matrix3d::Identity(); s.v_z = 4.0; s.los_az_err = 0.2;
        const auto post_z = tick(c, s);
        require(!c.launch_boost_active() && std::abs(post_z[3] - 0.15) < 1e-9,
                "after the held boost ends, max_yaw_rate resumes clamping guidance yaw");
        // Exact 180 deg rotation edge case: sin_angle == 0 must recover on the right axis (both Z and oblique)
        auto pi_c = controller(); set_hold(pi_c);
        State p; p.R = Eigen::Matrix3d::Identity();
        tick(pi_c, p);
        p.t = 0.01; p.R = Eigen::AngleAxisd(M_PI, Eigen::Vector3d::UnitZ()).toRotationMatrix();
        const auto pi_cmd = tick(pi_c, p);
        require(std::abs(pi_cmd[3]) > 2.9 && std::abs(pi_cmd[1]) < 1e-9 && std::abs(pi_cmd[2]) < 1e-9,
                "held boost: exact pi Z rotation must recover cleanly about body Z");
        auto pi_obl = controller(); set_hold(pi_obl);
        State po; po.R = Eigen::Matrix3d::Identity();
        tick(pi_obl, po);
        const Eigen::Vector3d obl_axis = Eigen::Vector3d(1.0, 1.0, 0.0).normalized();
        po.t = 0.01; po.R = Eigen::AngleAxisd(M_PI, obl_axis).toRotationMatrix();
        const auto obl_cmd = tick(pi_obl, po);
        require(std::abs(obl_cmd[1] - obl_cmd[2]) < 1e-9 && std::abs(obl_cmd[1]) > 2.9 && std::abs(obl_cmd[3]) < 1e-9,
                "held boost: oblique pi rotation must recover along the rotation axis");
    }

    // ---- 8. parameters ---------------------------------------------------------------------------------
    for (double bad : {0.0, -1.0, std::numeric_limits<double>::quiet_NaN(), std::numeric_limits<double>::infinity()}) {
        bool rejected = false;
        try {
            auto c = controller();
            c.set_launch_boost(8.0, 3.0, 3.0, 25.0, true, bad);
        } catch (const std::invalid_argument&) {
            rejected = true;
        }
        require(rejected, "an invalid launch thrust floor is rejected");
    }

    std::printf("controller_launch_hold_test: %d checks passed\n", checks);
    return 0;
}

int main()
{
    try {
        return run();
    } catch (const std::exception& e) {
        std::fprintf(stderr, "controller_launch_hold_test: FAILED after %d checks: %s\n", checks, e.what());
        return 1;
    }
}
