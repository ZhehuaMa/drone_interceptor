// Unit tests of the guidance handover after a ground-launch boost (AdvancedHybridController,
// src/advanced_hybrid_controller.h; observer stack src/leso_guidance.h).
//
// Part 1 pins the DEFAULT path (launch.attitude_hold false: the AirSim acceptance scenario, whose
// launch timing is frozen) and the observer stack bit-for-bit against a table recorded from the
// commit before the rail-exit change (test/rail_exit_golden.h): every rail-only branch must leave
// it untouched. Two deterministic 4 s engagements drive compute_control through the former boost,
// the observer quarantine, the legacy lateral law, the cascaded vertical law, the elevation PN and
// the terminal caps; a third drives LesoStack through its quarantine and authority ramp.
//
// Part 2 covers the held-attitude ("rail") launch.
//
//   g++ -std=c++17 -O2 -Wall -Wextra -Wno-unused-parameter -Werror -I/usr/include/eigen3 test/controller_rail_exit_test.cpp -o /tmp/rail_exit && /tmp/rail_exit
#include "../src/advanced_hybrid_controller.h"
#include "../src/leso_guidance.h"

#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <limits>
#include <stdexcept>
#include <string>
#include <vector>

#ifdef RAIL_EXIT_HEAD_GOLDEN
// Recording run against the pre-change source: the same layout the generated header carries.
namespace rail_exit_golden
{
    constexpr int kGoldenRows = 13;
    constexpr int kGoldenValues = 12;
    struct Golden
    {
        const char* name;
        uint64_t hash;
        size_t count;
        int per_row;
        int rows;
        int ticks[kGoldenRows];
        double checkpoint[kGoldenRows][kGoldenValues];
    };
}
#else
#include "rail_exit_golden.h"
#endif

namespace
{
    using rail_exit_golden::Golden;

    int checks = 0;

    void require(bool condition, const std::string& message)
    {
        ++checks;
        if (!condition)
            throw std::runtime_error(message);
    }

    constexpr double kPi = 3.14159265358979323846;
    constexpr double kDeg = kPi / 180.0;
    constexpr double kDt = 0.01;
    constexpr int kTicks = 400;
    constexpr double kFocal = 768.0 / std::tan(36.0 * kDeg);   // AirSim camera 1536x960, FOV 72 deg
    constexpr double kFovHalfV = 480.0 / kFocal;
    constexpr double kFovHalfH = 768.0 / kFocal;

    // The controller exactly as the node configures it for the AirSim interceptor profile
    // (2026-12-03 flight 15710: interceptor_parameters.yaml), minus the launch boost.
    AdvancedHybridController flight_controller()
    {
        AdvancedHybridController c(3.5, 5.0, 5.0, 60.0, 65.0, kFovHalfV, kFovHalfH, 0.65, 12.0, true,
                                   kPi / 2.0, 3.0, 5.0, 12.0, 2.0, 0.15, 68.0, 30.0);
        c.set_a_z_slew(20.0);
        c.set_lateral_decay_floor(0.4);
        c.set_lat_decay_start(25.0);
        c.set_gimbal(true);
        c.set_g(9.80665);
        c.set_vertical_climb(20.0, 20.0, 1.5, 2.0);
        c.set_guidance_tuning(1.5, 4.0, 25.0, 0.1, 0.3, 15.0, 80.0);
        c.set_range_smooth_tc(0.3);
        c.set_apn_gain(0.6, 40.0);
        c.set_vertical_braking(0.0, 0.5);
        c.set_terminal_arrival(1.4, 35.0);
        c.set_arrival_axial_cap(0.0, 4.0);
        c.set_visual_speed_gain(2000.0, 11.0);
        c.set_terminal_speed_floor(12.0, 40.0, 0.6);
        c.set_turn_radius_cap_factor(0.8);
        c.set_axial_deadband(0.05);
        c.set_motion_gate_factor(1.0);
        c.set_lateral_tilt_attenuation(65.0, 85.0);
        c.set_lateral_bank_attenuation(20.0, 45.0);
        c.set_gimbal_nose_up_max(35.0);
        c.set_gimbal_window(20.0, 0.5);
        c.set_max_yaw_rate(0.15);
        return c;
    }

    // Everything compute_control reads at one 100 Hz tick.
    struct Inputs {
        Eigen::Matrix3d R = Eigen::Matrix3d::Identity();
        double az_bore = 0.0, los_az_err = 0.0, los_el = 0.0;
        double v_fwd_body = 0.0, bbox = 0.0, v_z = 0.0, los_rate = 0.0;
        double boresight_el = std::numeric_limits<double>::quiet_NaN();
        Eigen::Vector3d r_est = Eigen::Vector3d::Zero();
        Eigen::Vector3d v_est = Eigen::Vector3d::Zero();
        Eigen::Vector3d a_own = Eigen::Vector3d::Zero();
        Eigen::Vector3d v_own = Eigen::Vector3d::Zero();
        LesoInput leso;
    };

    // A deterministic engagement shaped like the recorded ones: the target ahead (+y), 44 m up,
    // closing from 58 m to 1.5 m; the craft nose-down (thrust axis tilted `tilt` toward the
    // target), gathering speed to 18 m/s; the observer stack silent for the first 2.5 s (the
    // launch quarantine), then the elevation PN owning the vertical channel. `rail` selects the
    // attitude history of the held boost (held until the craft flies, then pitched up) against
    // the former boost's (pitched back from the first tick).
    Inputs engagement(int k, bool rail)
    {
        const double t = k * kDt;
        const double s = k / double(kTicks - 1);
        Inputs in;
        const double r_x = (0.4 * std::sin(0.03 * k) + 0.1 * std::sin(0.21 * k)) * (1.0 - s);
        const double r_y = 1.5 + 56.5 * std::pow(1.0 - s, 1.6);
        const double dz = 44.0 * std::pow(1.0 - s, 1.3) + 0.3 * std::sin(0.05 * k) * (1.0 - s);
        in.r_est = Eigen::Vector3d(r_x, r_y, dz);
        in.v_est = Eigen::Vector3d(0.1 * std::sin(0.2 * k), -16.0 * s, -0.5 * s);
        const double v_fwd = 18.0 * std::min(1.0, t / 1.8) + 0.3 * std::sin(0.17 * k);
        const double v_side = 1.5 * std::sin(0.05 * k) * (1.0 - s);
        const double v_up = (rail ? 15.0 : 19.0) * std::min(1.0, t / 1.7) * (1.0 - 0.9 * s)
                         + 0.2 * std::sin(0.13 * k);
        in.v_own = Eigen::Vector3d(v_side, v_fwd, v_up);
        in.v_z = v_up;
        in.v_fwd_body = std::hypot(v_side, v_fwd);
        const double az_los = std::atan2(r_x, r_y);
        in.az_bore = az_los - 0.02 * std::sin(0.07 * k);
        in.los_az_err = az_los - in.az_bore;
        in.los_el = std::atan2(dz, std::hypot(r_x, r_y));
        in.boresight_el = in.los_el + 0.01 * std::sin(0.11 * k);
        in.bbox = 19.0 + 260.0 * std::pow(s, 2.2) + 0.5 * std::sin(0.9 * k);
        in.los_rate = 0.05 * std::sin(0.09 * k) + 0.02 * std::sin(0.5 * k);
        in.a_own = Eigen::Vector3d(0.5 * std::sin(0.3 * k), 3.0 * std::cos(0.2 * k), 8.0 * (1.0 - s));
        const double tilt_deg = rail
            ? ((t < 0.8) ? 42.8 : std::min(42.8, std::max(20.0, 42.8 - 36.0 * (t - 0.8))))
            : std::max(10.0, 42.8 - 66.0 * t);
        const double bank = (k > 250) ? 0.15 * std::sin(0.04 * k) : 0.0;
        const Eigen::Matrix3d ry = Eigen::AngleAxisd(tilt_deg * kDeg, Eigen::Vector3d::UnitY()).toRotationMatrix();
        const Eigen::Matrix3d rx = Eigen::AngleAxisd(bank, Eigen::Vector3d::UnitX()).toRotationMatrix();
        in.R = ry * rx;
        if (k >= 250) {
            in.leso.active = true;
            in.leso.vertical_pn = (k % 7) != 0;
            in.leso.a_az = 6.0 * std::sin(0.05 * k) * (k > 300 ? 1.5 : 1.0);
            in.leso.a_el = -3.0 + 4.0 * std::sin(0.04 * k);
            in.leso.lam_el = in.los_el - 0.01;
            in.leso.vc_own = 0.95 * v_fwd + 0.2 * std::sin(0.3 * k);
            in.leso.yaw_rate_ff = 0.02 * std::sin(0.2 * k);
        }
        return in;
    }

    constexpr int kEngagementValues = 10;   // thrust, 3 rates, 5 debug figures, speed along the launch axis

    std::vector<double> run_engagement(bool rail)
    {
        AdvancedHybridController c = flight_controller();
        if (rail)
            c.set_launch_boost(8.0, 5.0, 2.0, 35.0, true, 4.0, 0.0);
        else
            c.set_launch_boost(8.0, 3.0, 3.0, 35.0);
        c.begin_ground_launch();
        std::vector<double> values;
        values.reserve(kTicks * kEngagementValues);
        for (int k = 0; k < kTicks; ++k) {
            const Inputs in = engagement(k, rail);
            const std::vector<double> ctrl = c.compute_control(
                in.R, in.az_bore, in.los_az_err, in.r_est, in.v_est, in.los_el, k * kDt,
                in.v_fwd_body, in.bbox, in.v_z, 0.0, in.los_rate, in.a_own, in.boresight_el,
                false, false, in.leso, in.v_own);
            for (int i = 0; i < 4; ++i)
                values.push_back(ctrl[i]);
            values.push_back(c.last_debug_.a_fwd);
            values.push_back(c.last_debug_.v_des_eff);
            values.push_back(c.last_debug_.tilt_fwd_raw);
            values.push_back(c.last_debug_.tilt_fwd);
            values.push_back(c.last_debug_.for_excess);
            values.push_back(c.launch_axis_speed());
        }
        return values;
    }

    // The observer stack exactly as the node configures it for the AirSim profile: 4.5 s at
    // 100 Hz, frames every third tick (33 Hz) carrying a settling LOS, a growing box and a
    // deterministic jitter, the launch quarantine over the first 2.5 s.
    constexpr int kLesoSteps = 450;
    constexpr int kLesoValues = 12;

    leso::LesoParams flight_leso()
    {
        leso::LesoParams p;
        p.N = 5.0;
        p.N_low = 4.0;
        p.a_lat_max = 14.0;
        p.apn_kr = 0.0;
        p.att_eta_on = 0.5;
        p.att_eta_tau = 0.5;
        p.atten_floor = 0.4;
        p.d_ff_gain = 0.0;
        p.eta_q = 0.01;
        p.eta_sigma_frac = 0.15;
        p.eta_r_floor = 0.01;
        p.quarantine_s = 2.5;
        p.wo = 8.0;
        p.x2_ctrl_tau = 0.08;
        p.x2_deadband = 0.004;
        p.sft_enable = false;
        return p;
    }

    std::vector<double> run_leso(const leso::LesoParams& p, double growth = 0.010)
    {
        leso::LesoStack stack(p);
        const double t0 = 100.0;
        stack.reset(t0);
        std::vector<double> values;
        values.reserve(kLesoSteps * kLesoValues);
        for (int i = 0; i < kLesoSteps; ++i) {
            const double t = t0 + i * kDt;
            if (i % 3 == 0) {
                const int f = i / 3;
                const double tf = f * 0.03;
                const double lam_az = 1.57 + 0.02 * std::sin(2.0 * kPi * 0.7 * tf)
                                    + 0.004 * std::sin(2.0 * kPi * 13.0 * tf);
                const double lam_el = 0.65 - 0.09 * f / 150.0 + 0.003 * std::sin(2.0 * kPi * 9.0 * tf);
                const double size = 19.0 * std::exp(growth * f) * (1.0 + 0.01 * std::sin(2.3 * f));
                stack.visionUpdate(lam_az, lam_el, size, kFocal, t0 + tf, t0 + tf + 0.02,
                                   0.93 * size, false);
            }
            const Eigen::Vector3d a_world(12.0 * std::sin(0.7 * i * kDt), 5.0 * std::cos(0.9 * i * kDt),
                                          20.0 - 2.0 * i * kDt);
            const leso::LesoOutput out = stack.step(t, kDt, a_world, 1.3, 60.0, 5.0 + 3.0 * i * kDt);
            const double row[kLesoValues] = {
                out.valid ? 1.0 : 0.0, out.a_az, out.a_el, out.att, out.lam_az, out.lam_el,
                out.x2_az_f, out.x2_el_f, out.eta, out.eta_ema, out.b0, out.eta_meas};
            for (double v : row)
                values.push_back(v);
        }
        return values;
    }

    // ---- the golden table --------------------------------------------------------------
    // One FNV-1a hash over the raw bytes of EVERY value (complete, exact) plus readable
    // checkpoints at the listed rows (layout: rail_exit_golden::Golden).
    uint64_t fnv1a(const std::vector<double>& values)
    {
        uint64_t h = 1469598103934665603ULL;
        for (double v : values) {
            uint64_t bits;
            std::memcpy(&bits, &v, sizeof(bits));
            for (int b = 0; b < 8; ++b) {
                h ^= (bits >> (8 * b)) & 0xFFULL;
                h *= 1099511628211ULL;
            }
        }
        return h;
    }

    const int kEngagementTicks[] = {0, 40, 80, 120, 160, 200, 240, 260, 280, 300, 330, 360, 399};
    const int kLesoTicks[] = {0, 60, 120, 180, 240, 260, 280, 300, 330, 360, 420, 449};

    [[maybe_unused]] void emit(const char* name, const std::vector<double>& values, int per_row,
              const int* ticks, int row_count)
    {
        std::printf("    static const Golden %s = {\n        \"%s\", 0x%016llxULL, %zu, %d, %d,\n        {",
                    name, name, static_cast<unsigned long long>(fnv1a(values)), values.size(),
                    per_row, row_count);
        for (int i = 0; i < row_count; ++i)
            std::printf("%s%d", i ? ", " : "", ticks[i]);
        std::printf("},\n        {\n");
        for (int i = 0; i < row_count; ++i) {
            std::printf("            {");
            for (int j = 0; j < rail_exit_golden::kGoldenValues; ++j)
                std::printf("%s%a", j ? ", " : "", j < per_row ? values[ticks[i] * per_row + j] : 0.0);
            std::printf("}%s\n", i + 1 < row_count ? "," : "");
        }
        std::printf("        }};\n");
    }

    [[maybe_unused]] void compare(const Golden& g, const std::vector<double>& values)
    {
        require(values.size() == g.count, std::string(g.name) + ": value count differs from the golden table");
        require(fnv1a(values) == g.hash,
                std::string(g.name) + ": differs from the commit before the rail-exit change");
        for (int i = 0; i < g.rows; ++i) {
            for (int j = 0; j < g.per_row; ++j) {
                const double a = values[static_cast<size_t>(g.ticks[i]) * g.per_row + j];
                const double b = g.checkpoint[i][j];
                require(a == b, std::string(g.name) + ": checkpoint " + std::to_string(g.ticks[i])
                        + " value " + std::to_string(j) + " differs");
            }
        }
    }
}

#ifndef RAIL_EXIT_HEAD_GOLDEN
// Part 2: the held-attitude ("rail") launch.
namespace
{
    const double t_last = 49 * kDt;    // the last tick lateral_command() reads (ten ticks from 40)

    bool near(double a, double b, double tol = 1e-9)
    {
        return std::abs(a - b) <= tol * std::max(1.0, std::abs(a) + std::abs(b));
    }

    // A rail engagement tick: the craft is off the rail, flying at `speed` along the launch
    // azimuth (+y) with 8 m/s of climb; the target `range` ahead, 44 m up; the observer is still
    // in its launch quarantine (LESO inactive, backend flag set, navigation constant 5).
    Inputs rail_tick(int k, double speed, double range, double los_rate)
    {
        Inputs in = engagement(k, true);
        in.R = Eigen::AngleAxisd(42.8 * kDeg, Eigen::Vector3d::UnitY()).toRotationMatrix();
        in.r_est = Eigen::Vector3d(0.0, range, 44.0);
        in.v_est = Eigen::Vector3d(0.0, -speed, 0.0);
        in.v_own = Eigen::Vector3d(0.0, speed, 8.0);
        in.v_z = 8.0;
        in.v_fwd_body = speed;
        in.az_bore = kPi / 2.0;
        in.los_az_err = 0.0;
        in.los_el = std::atan2(44.0, range);
        in.boresight_el = in.los_el;
        in.bbox = 19.0 + 600.0 / range;      // 29-49 px: below the dither's 80 px gate at every range
        in.los_rate = los_rate;
        in.a_own = Eigen::Vector3d(0.0, 0.0, 8.0);
        in.leso = LesoInput();
        in.leso.backend = true;
        in.leso.pn_n = 5.0;
        return in;
    }

    AdvancedHybridController rail_controller(bool attitude_hold)
    {
        AdvancedHybridController c = flight_controller();
        c.set_launch_boost(8.0, 5.0, 2.0, 35.0, attitude_hold, 4.0, 0.0);
        c.begin_ground_launch();
        return c;
    }

    // Ten identical ticks from `from`; the lateral command of the last (the dither term included).
    double lateral_command(AdvancedHybridController& c, const Inputs& in0, int from = 40)
    {
        double a = 0.0;
        for (int k = from; k < from + 10; ++k) {
            const std::vector<double> ctrl = c.compute_control(
                in0.R, in0.az_bore, in0.los_az_err, in0.r_est, in0.v_est, in0.los_el, k * kDt,
                in0.v_fwd_body, in0.bbox, in0.v_z, 0.0, in0.los_rate, in0.a_own, in0.boresight_el,
                false, false, in0.leso, in0.v_own);
            require(ctrl.size() == 4, "compute_control must return thrust and three rates");
            a = c.last_debug_.a_lat;
        }
        return a;
    }

    double dither(double t)
    {
        return 0.1 * std::sin(2.0 * kPi * 0.3 * t);
    }

    double legacy_n_eff(double range)
    {
        const double r = std::hypot(range, 44.0);
        return (r > 15.0) ? 3.5 - 1.5 * std::min(1.0, std::max(0.0, (r - 15.0) / 35.0)) : 3.5;
    }

    void rail_launch_tests()
    {
        // ---- 1. the gate latches on a held boost only --------------------------------
        {
            AdvancedHybridController held = rail_controller(true);
            AdvancedHybridController former = rail_controller(false);
            require(held.launch_held(), "a held-attitude boost must latch the rail gate");
            require(!former.launch_held(), "the former boost must not latch the rail gate");
            const Inputs in = rail_tick(40, 10.0, 60.0, 0.0);
            held.compute_control(in.R, in.az_bore, in.los_az_err, in.r_est, in.v_est, in.los_el, 0.4,
                                in.v_fwd_body, in.bbox, in.v_z, 0.0, in.los_rate, in.a_own, in.boresight_el,
                                false, false, in.leso, in.v_own);
            require(held.launch_held(), "the rail gate must outlive the boost (it covers the quarantine after it)");
            held.reset_dynamic_state();
            require(!held.launch_held(), "the rail gate must clear with the other launch state");
            AdvancedHybridController airborne = flight_controller();
            airborne.compute_control(in.R, in.az_bore, in.los_az_err, in.r_est, in.v_est, in.los_el, 0.0,
                                    in.v_fwd_body, in.bbox, 8.0, 0.0, in.los_rate, in.a_own, in.boresight_el,
                                    false, false, in.leso, in.v_own);
            require(!airborne.launch_held(), "a mission that never began a ground launch has no rail gate");
        }

        // ---- 2. during the quarantine the legacy law uses the observer's N and the craft's own speed ----
        {
            for (double speed : {2.0, 7.0, 12.0, 16.0, 20.0}) {
                for (double range : {60.0, 40.0, 20.0}) {
                    for (double los_rate : {0.03, 0.05, 0.09}) {
                        AdvancedHybridController c = rail_controller(true);
                        const Inputs in = rail_tick(40, speed, range, los_rate);
                        const double a_rail = lateral_command(c, in);
                        const double v_pn = std::min(60.0, std::max(12.0, speed));
                        const double expected = 5.0 * v_pn * los_rate + dither(t_last);
                        require(near(a_rail, expected),
                                "rail quarantine: lateral command must be N x closing speed x LOS rate (+ dither)");
                        Inputs legacy = in;
                        legacy.leso.backend = false;
                        AdvancedHybridController c2 = rail_controller(true);
                        const double a_legacy = lateral_command(c2, legacy);
                        require(near(a_legacy, legacy_n_eff(range) * 12.0 * los_rate + dither(t_last)),
                                "without the backend flag the former law must be unchanged");
                        require(a_rail > a_legacy, "the rail law must command more than the former law");
                    }
                }
            }
            // the floors: v_pn never below v_pn_ref nor above v_des
            {
                AdvancedHybridController c = rail_controller(true);
                Inputs in = rail_tick(40, 2.0, 60.0, 0.05);
                require(near(lateral_command(c, in), 5.0 * 12.0 * 0.05 + dither(t_last)),
                        "the PN speed is floored at v_pn_ref");
            }
        }

        // ---- 3. the gate needs the held boost, the backend and a finite ownship speed ----
        {
            const Inputs in = rail_tick(40, 16.0, 60.0, 0.05);
            const double legacy_value = legacy_n_eff(60.0) * 12.0 * 0.05 + dither(t_last);
            AdvancedHybridController former = rail_controller(false);
            require(near(lateral_command(former, in), legacy_value),
                    "the former boost keeps the former law even with the backend and a speed given");
            AdvancedHybridController held = rail_controller(true);
            Inputs no_backend = in;
            no_backend.leso.backend = false;
            require(near(lateral_command(held, no_backend), legacy_value),
                    "without the LESO backend (observer never takes over) the former law stays");
            // the node's switch restores the former law on the same controller
            AdvancedHybridController switched = rail_controller(true);
            switched.set_rail_quarantine_pn(false);
            require(near(lateral_command(switched, in), legacy_value),
                    "controller.rail_quarantine_pn off must restore the former law");
            switched.set_rail_quarantine_pn(true);
            require(near(lateral_command(switched, in), 5.0 * 16.0 * 0.05 + dither(t_last)),
                    "controller.rail_quarantine_pn on engages the rail law again");
            // a non-finite ownship speed cannot reach the gate: compare past the boost's timeout
            const double legacy_late = legacy_n_eff(60.0) * 12.0 * 0.05 + dither(259 * kDt);
            AdvancedHybridController c_nan = rail_controller(true);
            Inputs nan_speed = in;
            nan_speed.v_own = Eigen::Vector3d(std::numeric_limits<double>::quiet_NaN(), 16.0, 8.0);
            require(near(lateral_command(c_nan, nan_speed, 250), legacy_late),
                    "a non-finite ownship speed must leave the former law in place");
            AdvancedHybridController c_ok = rail_controller(true);
            require(near(lateral_command(c_ok, in, 250), 5.0 * 16.0 * 0.05 + dither(259 * kDt)),
                    "a finite ownship speed engages the rail law past the timeout exit too");
        }

        // ---- 4. observer stack: the two floors act on the azimuth channel only -------------
        {
            const leso::LesoParams base = flight_leso();
            const std::vector<double> defaults = run_leso(base);
            // far-range authority floor 1.0: a_az is scaled by the former attenuation's eta/stale
            // part only, a_el is untouched
            leso::LesoParams floor = base;
            floor.rail_att_floor_az = 1.0;
            const std::vector<double> floored = run_leso(floor);
            require(floored.size() == defaults.size(), "the floor must not change the stack's output count");
            // row: valid, a_az, a_el, att, lam_az, lam_el, x2_az_f, x2_el_f, eta, eta_ema, b0, eta_meas
            constexpr int kAAz = 1, kAEl = 2, kAtt = 3, kEta = 8, kEtaEma = 9;
            int raised = 0;
            for (size_t i = 0; i < floored.size(); i += kLesoValues) {
                const double att0 = defaults[i + kAtt], att1 = floored[i + kAtt];
                if (defaults[i] == 0.0) {           // not valid yet
                    require(floored[i] == 0.0, "the floor must not make the observer valid earlier");
                    continue;
                }
                const double far = 0.15 + 0.85 * std::min(1.0, std::max(0.0, defaults[i + kEtaEma] / 0.5));
                const double eta_part = (defaults[i + kEta] > 1.0)
                    ? std::min(1.0, std::max(0.4, (3.0 - defaults[i + kEta]) / 2.0)) : 1.0;
                require(near(att0, eta_part * far), "default azimuth attenuation: eta part x far-range ramp");
                require(near(att1, eta_part), "rail floor 1.0: azimuth attenuation is the eta part alone");
                require(near(floored[i + kAAz] * att0, defaults[i + kAAz] * att1, 1e-9),
                        "a_az must scale with the applied attenuation and nothing else");
                for (int j : {kAEl, 4, 5, 6, 7, kEta, kEtaEma, 10, 11})   // a_el, angles, x2 filters, eta, b0, eta_meas
                    require(floored[i + j] == defaults[i + j], "the floor must not touch any other channel");
                if (att1 > att0)
                    ++raised;
            }
            require(raised > 100, "the floor must raise the azimuth authority on most ticks");
            // eta-keyed close-attenuation floor: needs a fast closure for eta to pass 1
            for (double growth : {0.045, 0.090}) {
                const std::vector<double> d0 = run_leso(base, growth);
                leso::LesoParams close = base;
                close.rail_atten_floor_az = 0.7;
                const std::vector<double> d1 = run_leso(close, growth);
                int tapered = 0;
                for (size_t i = 0; i < d0.size(); i += kLesoValues) {
                    if (d0[i] == 0.0)
                        continue;
                    const double far = 0.15 + 0.85 * std::min(1.0, std::max(0.0, d0[i + kEtaEma] / 0.5));
                    const double raw = (d0[i + kEta] > 1.0) ? (3.0 - d0[i + kEta]) / 2.0 : 1.0;
                    const double e0 = std::min(1.0, std::max(0.4, raw));
                    const double e1 = std::min(1.0, std::max(0.7, raw));
                    require(near(d0[i + kAtt], e0 * far), "default: eta-keyed attenuation floored at atten_floor");
                    require(near(d1[i + kAtt], e1 * far), "rail: eta-keyed attenuation floored at the rail floor");
                    require(d1[i + kAEl] == d0[i + kAEl], "the close floor must not touch a_el");
                    if (e1 > e0)
                        ++tapered;
                }
                if (growth > 0.06)
                    require(tapered > 50, "a fast closure must exercise the close attenuation");
            }
            // both floors at their former values are the former schedules (bit-for-bit)
            leso::LesoParams same = base;
            same.rail_att_floor_az = 0.15;
            same.rail_atten_floor_az = 0.4;
            require(fnv1a(run_leso(same)) == rail_exit_golden::kLesoStack.hash,
                    "the rail floors at their former values must reproduce the former stack exactly");
            // out-of-range and non-finite floors fall back to the former schedules' values
            leso::LesoParams bad = base;
            bad.rail_att_floor_az = std::numeric_limits<double>::quiet_NaN();
            bad.rail_atten_floor_az = 7.0;
            const std::vector<double> b = run_leso(bad);
            require(b == defaults, "a non-finite or > 1 rail floor is clamped to a legal attenuation");
            leso::LesoParams over = base;
            over.rail_att_floor_az = 1.5;
            over.rail_atten_floor_az = 1.5;
            const std::vector<double> o = run_leso(over);
            const std::vector<double> one = run_leso(floor);
            require(o == one, "a rail floor above 1 is clamped to 1");
        }

        // ---- 5. the diagnostics the flights are read with -------------------------------------
        {
            AdvancedHybridController c = rail_controller(true);
            const Inputs in = rail_tick(40, 10.0, 60.0, 0.05);
            lateral_command(c, in);
            require(c.last_debug_.a_z_final == c.last_debug_.a_z, "past the boost the vertical command is the guidance's");
            AdvancedHybridController boosting = rail_controller(true);
            Inputs slow = in;
            slow.v_own = Eigen::Vector3d(0.0, 0.0, 0.0);          // still on the rail: the boost runs
            slow.v_z = 0.0;
            const std::vector<double> ctrl = boosting.compute_control(
                slow.R, slow.az_bore, slow.los_az_err, slow.r_est, slow.v_est, slow.los_el, 0.0,
                slow.v_fwd_body, slow.bbox, slow.v_z, 0.0, slow.los_rate, slow.a_own, slow.boresight_el,
                false, false, slow.leso, slow.v_own);
            require(near(ctrl[0], 4.0 * 9.80665), "the held boost commands thrust_g along the body axis");
            // the guidance behind the boost already demands its own +25 (the cascade's rail); the boost
            // replaces it by thrust_g's vertical component
            require(near(boosting.last_debug_.a_z, 25.0), "the cascade behind the boost demands a_z_limit while the craft has no climb");
            require(near(boosting.last_debug_.a_z_final, 4.0 * 9.80665 * std::cos(42.8 * kDeg) - 9.80665),
                    "during the boost the vertical command is the boost's, not the guidance's");
        }
    }
}
#endif

int main(int argc, char** argv)
{
    try {
        const bool record = (argc > 1 && std::string(argv[1]) == "--record");
        const std::vector<double> former = run_engagement(false);
        const std::vector<double> held = run_engagement(true);
        const std::vector<double> stack = run_leso(flight_leso());
        if (record) {
            std::printf("// Generated from the drone_interceptor commit before the rail-exit change by\n"
                        "//   g++ -std=c++17 -O2 -I/usr/include/eigen3 -DRAIL_EXIT_HEAD_GOLDEN test/controller_rail_exit_test.cpp -o /tmp/rail_exit_head && /tmp/rail_exit_head --record > test/rail_exit_golden.h\n"
                        "// Do not edit by hand.\n#pragma once\n#include <cstddef>\n#include <cstdint>\n\n"
                        "namespace rail_exit_golden\n{\n"
                        "    constexpr int kGoldenRows = 13;\n"
                        "    constexpr int kGoldenValues = 12;\n"
                        "    struct Golden\n    {\n"
                        "        const char* name;\n        uint64_t hash;\n        size_t count;\n"
                        "        int per_row;\n        int rows;\n        int ticks[kGoldenRows];\n"
                        "        double checkpoint[kGoldenRows][kGoldenValues];\n    };\n\n");
            emit("kFormerBoost", former, kEngagementValues, kEngagementTicks, 13);
            emit("kHeldBoost", held, kEngagementValues, kEngagementTicks, 13);
            emit("kLesoStack", stack, kLesoValues, kLesoTicks, 12);
            std::printf("}\n");
            std::fprintf(stderr, "controller_rail_exit_test: golden table written\n");
            return 0;
        }
#ifndef RAIL_EXIT_HEAD_GOLDEN
        compare(rail_exit_golden::kFormerBoost, former);
        compare(rail_exit_golden::kHeldBoost, held);
        compare(rail_exit_golden::kLesoStack, stack);
        rail_launch_tests();
#endif
        std::printf("controller_rail_exit_test: %d checks passed\n", checks);
        return 0;
    } catch (const std::exception& e) {
        std::fprintf(stderr, "controller_rail_exit_test: FAILED after %d checks: %s\n", checks, e.what());
        return 1;
    }
}
