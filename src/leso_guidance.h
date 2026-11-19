#pragma once

// LESO guidance backend — gyro-decoupled LOS filter + per-channel 3rd-order
// multi-rate LESO + eta (1/t_go) filter for high-dynamic-target interception.
//
// Pure-Python mirror of record: prototype/leso_core.py (verified closed-loop in
// prototype/sim_test_leso.py — 45/45 hits incl. 8 m/s orbits, 177 dB parasitic
// rotation suppression). Design decisions and their verification:
// doc/leso_dev_plan.md section 4. Highlights:
//   - ZOH held-innovation correction (NOT leso.md's one-shot batch gains —
//     those are 2.76x/3.29x too hot and discretely unstable past wo~25 at
//     30 Hz vision), and NEVER extrapolate the held measurement by x2 (that
//     feeds beta2*age ~ +48/s positive feedback into the x2 row — rails x2).
//   - ENU z-up basis {e_R, e_az, e_el}, right-handed (e_az x e_el = e_R);
//     leso.md's NED basis pasted verbatim mirrors the elevation channel.
//   - b0 = s / L_nom with L_nom = the ESTIMATOR's width state (w_locked):
//     a wrong constant L_nom scales N_eff by L_nom/W_true (0.45 vs the 1.5 m
//     balloon collapses N=4 to N_eff=1.2 -> 3.15 m miss).
//   - eta filter predicts eta += eta^2*dt (exact for constant-V closing; a CV
//     predict under-estimates eta 30-50% mid-course and starves the N*eta
//     lead — the single biggest endgame fix in the prototype sweeps).
//   - Guards: |lam_dot|-scheduled N, eta gain cap, eta-keyed close attenuation,
//     x2 deadband, cos^2(el) zenith guard on the az channel, d-hat feedforward
//     gated on b0 and clamped in ACCELERATION units (default OFF — net-negative
//     in sweeps), stale-vision authority taper, d_max = 15 rad/s^2.

#include <Eigen/Dense>
#include <Eigen/Geometry>

#include <algorithm>
#include <cmath>

#include "utils.h"

namespace leso {

inline constexpr double kDefaultWo = 15.0;   // rad/s (sweeps: 15 beats 22/28)
inline constexpr double kEtaMin = 0.25;      // 1/s  (t_go <= 4 s)
inline constexpr double kEtaMax = 10.0;      // 1/s  (t_go >= 0.1 s)

// ---------------------------------------------------------------------------
// LOS basis (ENU z-up): lambda_az = atan2(q_y, q_x), lambda_el = +asin(q_z).
//   e_R  = [cos el cos az, cos el sin az,  sin el]
//   e_az = [-sin az,       cos az,        0     ]   (horizontal, CCW of LOS)
//   e_el = [-sin el cos az, -sin el sin az, cos el]  (z-comp +cos el: up)
// Right-handed: e_az x e_el = e_R. Channel dynamics (spherical kinematics):
//   ddot_lam = -b0 * a_M_perp + d,  b0 ~ 1/R,  d = a_T_perp/R + 2*eta*lam_dot.
// Sign check (az = el = 0): pursuer accel +e_az (+y) moves r = target - own
// toward -y => lam_az falls => the -b0*a_M term.
// ---------------------------------------------------------------------------
inline Eigen::Vector3d losRAz(double az, double el) {
    return {std::cos(el) * std::cos(az), std::cos(el) * std::sin(az), std::sin(el)};
}
inline Eigen::Vector3d losEAz(double az) {
    return {-std::sin(az), std::cos(az), 0.0};
}
inline Eigen::Vector3d losEEl(double az, double el) {
    return {-std::sin(el) * std::cos(az), -std::sin(el) * std::sin(az), std::cos(el)};
}

// ---------------------------------------------------------------------------
// Per-channel multi-rate 3rd-order LESO. State [x1, x2, x3] =
// [lambda, lambda_dot, d]. IMU-rate PURE predict + POLE-MATCHED ONE-SHOT
// correction per vision frame (see the correction comment in visionUpdate —
// this form replaces both leso.md's Euler batch gains and a ZOH held-
// innovation variant, which carried a staircase bias into d-hat).
// ---------------------------------------------------------------------------
struct LesoChannelConfig {
    double wo = kDefaultWo;          // observer bandwidth [rad/s]
    double d_max = 15.0;             // rad/s^2 clamp on x3 (true d <= ~10)
    double tau_d_relax = 1.5;        // s, x3 relaxation on long dropout
    double x2_max = 3.0;             // rad/s sanity clamp
    double innov_gate = 0.35;        // rad, glitch gate CAP on the innovation
    double stale_hold_s = 1.0;       // s, beyond this vision age: relax x3
    // Measurement-noise governor (AirSim close-range bbox jitter is 10-30x the
    // ROS-harness 1.5 px model; a fixed-wo one-shot correction then rails x2/d
    // and the yaw feedforward slams the boresight around, losing the target).
    // Scale the correction gains down with the EMA innovation magnitude.
    double innov_noise_ref = 0.02;   // rad, innovation |e| EMA considered clean
    double innov_gain_floor = 0.15;  // min gain scale (AirSim detector jitter
                                     // reaches ~0.4 rad/frame at close range)
    double innov_tau = 0.5;          // s, |e| EMA time constant
    int reject_reset_streak = 3;     // consecutive gate rejects -> soft reset
};

class MultiRateLESO3 {
public:
    explicit MultiRateLESO3(const LesoChannelConfig& cfg = LesoChannelConfig())
        : cfg_(cfg) {}

    void reset(double lam0, double t) {
        x_ = Eigen::Vector3d(lam0, 0.0, 0.0);
        t_meas_ = t;
        t_state_ = t;
        initialized_ = true;
    }

    bool initialized() const { return initialized_; }
    double lam() const { return x_(0); }
    double lamDot() const { return x_(1); }
    double dHat() const { return x_(2); }
    double lastMeasT() const { return t_meas_; }
    int gatesRejected() const { return gates_rejected_; }

    // New decoupled measurement at epoch t_meas (observer state at t_state_now).
    // Correction: x += K·e with e = lam_meas − x1(t_meas) (first-order
    // retrodicted; ONE-SHOT, so no positive-feedback path) and the
    // pole-matched closed form over the frame interval T:
    //     m = exp(-wo·T);  K = [1−m³,  3(1−m)²(1+m)/(2T),  (1−m)³/T²]
    // which places ALL eigenvalues of the discrete error map exactly at m
    // (verified numerically to 1e-5 for wo in [12,26], T in [1/60,0.2]) —
    // unconditionally stable for ANY frame gap, unlike the doc's b·T gains
    // (rho>1 past wo≈25.5 at 30 Hz, rho=18 at a 100 ms gap) and free of the
    // ZOH staircase bias (~lam_dot·T/2 into e, integrated by b3 into d-hat).
    // Tiered dropout policy: gap > 0.3 s RESETS (correcting a drifted
    // free-run state kicks x2); the innovation gate is adaptive (10-sigma of
    // measurement noise + predicted x2 drift over the gap, capped by
    // innov_gate); gap > 2 frames decays x3 (stale disturbance info).
    bool visionUpdate(double lam_meas, double t_meas, double t_state_now) {
        if (!initialized_) {
            reset(lam_meas, t_meas);
            return true;
        }
        const double gap = t_meas - t_meas_;
        if (gap > 0.3) {
            reset(lam_meas, t_meas);
            return true;
        }
        const double lag = clamp(t_state_now - t_meas, 0.0, 0.2);
        const double lam_at = x_(0) - x_(1) * lag;
        double e = lam_meas - lam_at;
        while (e > M_PI) e -= 2.0 * M_PI;
        while (e < -M_PI) e += 2.0 * M_PI;
        const double gate = std::min(std::max(10.0 * std::sqrt(0.0015 * 0.0015 +
                                                    x_(1) * x_(1) * gap * gap), 0.05),
                                     cfg_.innov_gate);
        if (std::abs(e) > gate) {
            ++gates_rejected_;
            if (++reject_streak_ >= cfg_.reject_reset_streak) {
                // sustained rejects: the free-running state has diverged from
                // the measurements — snap x1 to the measurement and zero the
                // derivatives rather than coasting on a railed state
                x_(0) = lam_meas;
                x_(1) = 0.0;
                x_(2) = 0.0;
                t_meas_ = t_meas;
                reject_streak_ = 0;
            }
            return false;
        }
        reject_streak_ = 0;
        if (gap > 0.067) {
            x_(2) *= std::exp(-gap / 0.5);
        }
        const double T = clamp(gap, 0.005, 0.3);
        // measurement-noise governor: scale the pole-matched gains with the
        // EMA innovation magnitude (clean -> full gain; noisy detector -> the
        // correction de-tunes instead of railing x2/d)
        const double a_innov = clamp(T / cfg_.innov_tau, 0.0, 1.0);
        innov_ema_ += a_innov * (std::abs(e) - innov_ema_);
        const double gain_scale = clamp(cfg_.innov_noise_ref /
                                            std::max(innov_ema_, 1e-6),
                                        cfg_.innov_gain_floor, 1.0);
        const double m = std::exp(-cfg_.wo * T);
        const double k1 = gain_scale * (1.0 - m * m * m);
        const double k2 = gain_scale * 3.0 * (1.0 - m) * (1.0 - m) * (1.0 + m) / (2.0 * T);
        const double k3 = gain_scale * (1.0 - m) * (1.0 - m) * (1.0 - m) / (T * T);
        // per-frame state-jump caps: K2*e can reach 3.9 rad/s in ONE frame at
        // wo=15/30 Hz — a single launch-phase outlier then rails x2 before any
        // gate reacts (observed x2_el = -3.0 within 0.6 s of launch). Real
        // lam_dot/d changes are <= ~0.1 rad/s and ~1 rad/s^2 per frame.
        x_(0) += k1 * e;
        x_(1) = clamp(clamp(x_(1) + k2 * e, x_(1) - 0.35, x_(1) + 0.35),
                      -cfg_.x2_max, cfg_.x2_max);
        x_(2) = clamp(clamp(x_(2) + k3 * e, x_(2) - 1.5, x_(2) + 1.5),
                      -cfg_.d_max, cfg_.d_max);
        t_meas_ = t_meas;
        return true;
    }

    // One IMU/control-rate tick: PURE predict (a_M_perp measured, d held).
    // Vision older than stale_hold_s: relax d-hat toward 0.
    void step(double dt, double t_now, double b0, double a_M_perp) {
        if (!initialized_ || dt <= 0.0) {
            t_state_ = t_now;
            return;
        }
        const double dx3 = ((t_now - t_meas_) > cfg_.stale_hold_s)
                               ? -x_(2) / cfg_.tau_d_relax : 0.0;
        x_(0) += x_(1) * dt;
        x_(1) = clamp(x_(1) + (x_(2) - b0 * a_M_perp) * dt, -cfg_.x2_max, cfg_.x2_max);
        x_(2) = clamp(x_(2) + dx3 * dt, -cfg_.d_max, cfg_.d_max);
        t_state_ = t_now;
    }

private:
    LesoChannelConfig cfg_;
    Eigen::Vector3d x_ = Eigen::Vector3d::Zero();
    bool initialized_ = false;
    double t_meas_ = -1.0;
    double t_state_ = -1.0;
    double innov_ema_ = 0.0;
    int gates_rejected_ = 0;
    int reject_streak_ = 0;
};

// ---------------------------------------------------------------------------
// Eta (1/t_go) filter: log-scale [xi, eta] Kalman, CV xi / eta^2 propagate.
// ---------------------------------------------------------------------------
struct EtaConfig {
    double q_eta = 0.02;       // (1/s)^2/s process PSD of eta (AirSim yaml 0.01)
    double sigma_px = 2.0;     // px, bbox size additive 1-sigma noise
    double sigma_frac = 0.0;   // MULTIPLICATIVE size noise (AirSim yaml 0.15 — its tracker
                               // over-bound jitter is +-15-25% of the size —
                               // dominant at large bboxes; a px-only model
                               // under-estimates r ~5x and the eta state gets
                               // slammed to its floor, starving PN lead:
                               // observed 14.55 m miss, 2026-11-19)
    double r_var_floor = 0.01; // absolute r floor
};

class EtaFilter {
public:
    explicit EtaFilter(const EtaConfig& cfg = EtaConfig()) : cfg_(cfg) {}

    void reset() { initialized_ = false; t_last_ = -1.0; s_ = 0.01; }

    bool initialized() const { return initialized_; }
    double s() const { return s_; }                       // last size = px/fx (~ W/R)
    double eta() const { return clamp(eta_, kEtaMin, kEtaMax); }
    double etaRaw() const { return eta_; }

    void update(double size_px, double fx, double t) {
        s_ = std::max(size_px, 1.0) / std::max(fx, 1.0);
        const double xi_meas = std::log(std::max(s_, 1e-4));
        // multiplicative + additive size-noise model with a floor (see
        // EtaConfig.sigma_frac)
        const double r_var = std::max({
            std::pow(cfg_.sigma_px / std::max(size_px, 1.0), 2),
            cfg_.sigma_frac * cfg_.sigma_frac,
            cfg_.r_var_floor });
        if (!initialized_) {
            xi_ = xi_meas;
            eta_ = 0.3;
            P_ = Eigen::Matrix2d::Zero();
            P_(0, 0) = r_var;
            P_(1, 1) = 0.25;
            initialized_ = true;
            t_last_ = t;
            return;
        }
        const double dt = clamp(t - t_last_, 0.005, 0.2);
        t_last_ = t;
        // predict: xi += eta*dt; eta += eta^2*dt (exact for constant-V closing;
        // a plain-CV predict under-estimates eta 30-50% mid-course)
        xi_ += eta_ * dt;
        eta_ = clamp(eta_ + eta_ * eta_ * dt, kEtaMin, kEtaMax);
        Eigen::Matrix2d F = Eigen::Matrix2d::Identity();
        F(0, 1) = dt;
        F(1, 1) = 1.0 + 2.0 * eta_ * dt;      // Jacobian of the eta^2 propagate
        Eigen::Matrix2d Q = Eigen::Matrix2d::Zero();
        Q(0, 0) = cfg_.q_eta * dt * dt * dt / 3.0;
        Q(0, 1) = Q(1, 0) = cfg_.q_eta * dt * dt / 2.0;
        Q(1, 1) = cfg_.q_eta * dt;
        P_ = F * P_ * F.transpose() + Q;
        // update on xi
        const double y = xi_meas - xi_;
        const double S = P_(0, 0) + r_var;
        const double k0 = P_(0, 0) / S;
        const double k1 = P_(1, 0) / S;
        xi_ += k0 * y;
        eta_ = clamp(eta_ + k1 * y, kEtaMin, kEtaMax);
        // Joseph form
        Eigen::Matrix2d IKH = Eigen::Matrix2d::Identity();
        IKH(0, 0) -= k0;
        IKH(0, 1) -= 0.0;
        Eigen::Matrix2d K; K << k0, 0.0, k1, 0.0;
        P_ = IKH * P_ * IKH.transpose() + K * Eigen::Matrix2d::Identity() * r_var * K.transpose();
    }

private:
    EtaConfig cfg_;
    double xi_ = 0.0, eta_ = 0.0, s_ = 0.01;
    Eigen::Matrix2d P_ = Eigen::Matrix2d::Identity() * 0.25;
    bool initialized_ = false;
    double t_last_ = -1.0;
};

// ---------------------------------------------------------------------------
// Guidance-side configuration (all node-tunable: leso.* parameters).
// ---------------------------------------------------------------------------
struct LesoParams {
    // normal channel
    double N = 5.5;                // navigation constant at slow LOS
    double N_low = 4.5;            // ... scheduled down to this at fast LOS
    double N_ldot_lo = 0.4;        // rad/s, |lam_dot| scheduling window
    double N_ldot_hi = 1.0;
    double k_nl = 0.5;             // m/s^2 smooth sliding-mode gain
    double delta_nl = 0.05;        // rad/s tanh width
    double d_ff_gain = 0.0;        // d-hat feedforward scale (default OFF)
    double b0_ff_gate = 0.10;      // d-hat ff engages only when b0 > this
    double a_ff_max = 4.0;         // m/s^2 accel clamp on the d-hat feedforward
    double a_lat_max = 12.0;       // m/s^2 per-channel clamp (HARNESS default;
                                   // AirSim yaml overrides to 8 — detector noise)
    // endgame guards
    double eta_gain_cap = 2.5;     // cap on eta in N*eta (= N*Vc/R bound)
    double eta_atten_lo = 1.0;     // eta-keyed close attenuation window
    double eta_atten_hi = 3.0;
    double atten_floor = 0.4;
    double x2_deadband = 0.015;    // rad/s, deadband (HARNESS; AirSim yaml 0.03)
    double x2_ctrl_tau = 0.02;     // s, EMA on the CONTROL-side lam_dot (HARNESS
                                   // default — terminal agility; AirSim yaml 0.35:
                                   // the raw x2 carries the detector's frame jitter)
    double stale_taper_s = 1.5;    // s without vision -> authority taper
    double stale_tau = 1.0;        // s, exponential decay of authority
    // FAR-RANGE authority ramp keyed on b0 (the scale-free range proxy): the
    // launch/pitch-over phase delivers maximally-corrupted detections while
    // b0 ~ 0.02 makes N*eta/b0 ~ 70x — full authority there bang-bangs the
    // attitude before guidance ever settles (AirSim camera-guard aborts
    // within 2 s of airborne). Mirrors the baseline's N_eff range schedule.
    double b0_auth_full = 0.10;    // b0 at/above: full normal authority (~12 m)
    double b0_auth_floor = 0.15;   // authority floor at long range
    // Launch-phase measurement quarantine: seconds after mission start during
    // which vision updates are ACCEPTED but ignored — the pitch-over delivers
    // +-0.5 rad LOS outliers (observed el swings 0.9->0.02 rad in 0.4 s) that
    // poison x2/d before guidance ever engages. 0 = off (harness default).
    double quarantine_s = 0.0;
    // observer / filters
    double wo = kDefaultWo;
    double d_max = 15.0;
    double innov_gate = 0.35;
    double sigma_px = 2.0;
    // eta-filter noise model (see EtaConfig): AirSim tracker size jitter is
    // dominantly MULTIPLICATIVE (+-15-25% over-bound variance), not additive-px
    double eta_q = 0.02;            // (1/s)^2/s (HARNESS; AirSim yaml 0.01)
    double eta_sigma_frac = 0.0;    // multiplicative 1-sigma (HARNESS; AirSim 0.15)
    double eta_r_floor = 0.01;      // absolute r floor
};

// Per-tick guidance output (consumed by AdvancedHybridController + the node).
struct LesoOutput {
    bool valid = false;
    double a_az = 0.0;             // m/s^2, along +e_az (signed)
    double a_el = 0.0;             // m/s^2, along +e_el (signed)
    double yaw_rate_ff = 0.0;      // rad/s, world-z rate feedforward (x2_az)
    double lam_az = 0.0, lam_el = 0.0;
    double lam_az_dot = 0.0, lam_el_dot = 0.0;
    double d_az = 0.0, d_el = 0.0;
    double b0 = 0.0, eta = 0.0, vc_est = 0.0;
    double att = 1.0;              // combined stale/eta attenuation applied
};

class LesoStack {
public:
    explicit LesoStack(const LesoParams& p = LesoParams())
        : p_(p), az_(channelCfg(p)), el_(channelCfg(p)), eta_(etaCfg(p)) {}

    void setParams(const LesoParams& p) {
        p_ = p;
        az_ = MultiRateLESO3(channelCfg(p));
        el_ = MultiRateLESO3(channelCfg(p));
        eta_ = EtaFilter(etaCfg(p));
    }
    void reset(double t_reset = -1.0) {
        az_ = MultiRateLESO3(channelCfg(p_));
        el_ = MultiRateLESO3(channelCfg(p_));
        eta_.reset();
        x2_az_f_ = 0.0;
        x2_el_f_ = 0.0;
        size_idx_ = 0;
        hist_idx_ = 0;
        for (auto& v : size_hist_) v = 0.0;
        for (int i = 0; i < 5; ++i) { az_hist_[i] = 0.0; el_hist_[i] = 0.0; }
        t_reset_ = t_reset;
    }

    bool initialized() const { return az_.initialized() && el_.initialized(); }

    // Decoupled LOS measurement (world frame, from the timestamp-matched camera
    // pose + pixel ray) + bbox size. Returns false when the frame was rejected.
    bool visionUpdate(double lam_az_meas, double lam_el_meas, double size_px,
                      double fx, double t_cam, double t_state_now) {
        // launch-phase quarantine: accept the frame (keeps the tracker/dropout
        // bookkeeping) but leave the observer untouched
        if (p_.quarantine_s > 0.0 && t_cam - t_reset_ < p_.quarantine_s) {
            return true;
        }
        // angle HAMPEL prefilter (passthrough + impulse replacement): AirSim's
        // angle channel carries impulsive +-0.4-0.9 rad single-frame spikes
        // (detector lock jumps during body rotation, 24.7 deg rms frame
        // jitter). A plain median adds ~66 ms lag to fast-smooth LOS rates;
        // Hampel passes the LATEST sample through unless it deviates
        // >3.5 sigma_MAD from the window median — impulses get replaced by
        // the median, smooth signals pass unlagged.
        az_hist_[hist_idx_ % 5] = lam_az_meas;
        el_hist_[hist_idx_ % 5] = lam_el_meas;
        ++hist_idx_;
        const int n_hist = std::min(hist_idx_, 5);
        const double az_h = hampel(az_hist_, n_hist, lam_az_meas);
        const double el_h = hampel(el_hist_, n_hist, lam_el_meas);
        const bool ok_az = az_.visionUpdate(az_h, t_cam, t_state_now);
        const bool ok_el = el_.visionUpdate(el_h, t_cam, t_state_now);
        if (!(ok_az && ok_el)) return false;   // one glitched channel => reject
        // median-of-5 size prefilter: the tracker's over-bound jitter makes
        // single-frame sizes jump +-25% (observed 107.9->133->120 px through
        // closest approach); the median feeds BOTH the eta filter and b0
        size_hist_[size_idx_ % 5] = size_px;
        ++size_idx_;
        double sorted[5];
        const int n = std::min(size_idx_, 5);
        for (int i = 0; i < 5; ++i) sorted[i] = size_hist_[i];
        std::sort(sorted, sorted + 5);
        const double size_med = sorted[n / 2];
        eta_.update(size_med, fx, t_cam);
        return true;
    }

    // One control-rate tick: predict both channels with the measured ownship
    // world accel projected on the current LOS basis, then form the guarded
    // normal-channel commands. L_nom = width prior (the estimator's W state).
    LesoOutput step(double t_now, double dt, const Eigen::Vector3d& a_world,
                    double L_nom) {
        LesoOutput out;
        if (!initialized()) return out;
        const double az = az_.lam(), el = el_.lam();
        const Eigen::Vector3d e_az = losEAz(az);
        const Eigen::Vector3d e_el = losEEl(az, el);
        const double s = eta_.initialized() ? eta_.s() : 0.01;
        const double b0 = clamp(s / std::max(L_nom, 0.05), 0.02, 2.0);
        az_.step(dt, t_now, b0, a_world.dot(e_az));
        el_.step(dt, t_now, b0, a_world.dot(e_el));

        const double eta = eta_.eta();
        out.valid = true;
        out.b0 = b0;
        out.eta = eta;
        out.vc_est = eta / std::max(b0, 1e-6) * L_nom;   // Vc*(L_nom/W_true)
        out.lam_az = az_.lam();
        out.lam_el = el_.lam();
        out.lam_az_dot = az_.lamDot();
        out.lam_el_dot = el_.lamDot();
        out.d_az = az_.dHat();
        out.d_el = el_.dHat();
        out.yaw_rate_ff = out.lam_az_dot;

        // stale-vision authority taper
        const double vis_age = t_now - std::max(az_.lastMeasT(), el_.lastMeasT());
        const double att_stale = std::exp(-std::max(vis_age - p_.stale_taper_s, 0.0) / p_.stale_tau);
        // eta-keyed close attenuation (1 -> atten_floor over [lo, hi])
        const double att_eta = (eta > p_.eta_atten_lo)
            ? clamp((p_.eta_atten_hi - eta) / std::max(p_.eta_atten_hi - p_.eta_atten_lo, 1e-6),
                    p_.atten_floor, 1.0)
            : 1.0;
        // far-range authority ramp (b0-keyed; see LesoParams)
        const double att_far = p_.b0_auth_floor +
            (1.0 - p_.b0_auth_floor) * clamp(b0 / std::max(p_.b0_auth_full, 1e-6), 0.0, 1.0);
        out.att = att_eta * att_stale * att_far;

        // control-side lam_dot: EMA-smoothed + deadbanded inside channelCmd
        const double a_ctrl = clamp(dt / p_.x2_ctrl_tau, 0.0, 1.0);
        x2_az_f_ += a_ctrl * (az_.lamDot() - x2_az_f_);
        x2_el_f_ += a_ctrl * (el_.lamDot() - x2_el_f_);

        out.a_az = channelCmd(x2_az_f_, az_.dHat(), eta, b0) * out.att;
        out.a_az *= clamp(std::cos(el) * std::cos(el), 0.0, 1.0);  // zenith guard
        out.a_el = channelCmd(x2_el_f_, el_.dHat(), eta, b0) * out.att;
        return out;
    }

private:
    // Hampel identifier over the 5-window w (n = valid count): the NEWEST
    // sample passes through unless it deviates > max(3.5*1.4826*MAD, 0.03 rad)
    // from the window median — then the median replaces it. Angle-wrapped.
    static double hampel(const double (&w)[5], int n, double newest) {
        double s[5], d[5];
        for (int i = 0; i < 5; ++i) { s[i] = w[i]; }
        std::sort(s, s + 5);
        const double med = s[n / 2];
        for (int i = 0; i < 5; ++i) d[i] = std::abs(w[i] - med);
        std::sort(d, d + 5);
        const double mad = d[n / 2];
        const double thr = std::max(3.5 * 1.4826 * mad, 0.03);
        double dev = newest - med;
        while (dev > M_PI) dev -= 2.0 * M_PI;
        while (dev < -M_PI) dev += 2.0 * M_PI;
        return std::abs(dev) > thr ? med : newest;
    }

    static LesoChannelConfig channelCfg(const LesoParams& p) {
        LesoChannelConfig c;
        c.wo = p.wo;
        c.d_max = p.d_max;
        c.innov_gate = p.innov_gate;
        return c;
    }
    static EtaConfig etaCfg(const LesoParams& p) {
        EtaConfig e;
        e.sigma_px = p.sigma_px;
        e.sigma_frac = p.eta_sigma_frac;
        e.r_var_floor = p.eta_r_floor;
        e.q_eta = p.eta_q;
        return e;
    }

    double channelCmd(double x2_f, double d_hat, double eta, double b0) const {
        // x2_f: CONTROL-side (EMA-smoothed) lam_dot
        if (std::abs(x2_f) < p_.x2_deadband) x2_f = 0.0;
        // |lam_dot|-scheduled N: slow LOS -> full N (lead precision); fast LOS
        // -> N_low (observer/attitude-lag stability)
        const double n_eff = p_.N - (p_.N - p_.N_low) *
            clamp((std::abs(x2_f) - p_.N_ldot_lo) /
                  std::max(p_.N_ldot_hi - p_.N_ldot_lo, 1e-6), 0.0, 1.0);
        const double eta_g = std::min(eta, p_.eta_gain_cap);
        const double a_pn = n_eff * eta_g * x2_f / std::max(b0, 1e-6);
        // d-hat feedforward: gated on b0 (close range; x3 noise / b0 explodes
        // at range) and clamped in ACCELERATION units
        const double a_dff = (b0 > p_.b0_ff_gate)
            ? clamp(p_.d_ff_gain * d_hat / std::max(b0, 1e-6),
                    -p_.a_ff_max, p_.a_ff_max)
            : 0.0;
        const double a_sm = p_.k_nl * std::tanh(x2_f / p_.delta_nl);
        return clamp(a_pn + a_dff + a_sm, -p_.a_lat_max, p_.a_lat_max);
    }

    LesoParams p_;
    MultiRateLESO3 az_, el_;
    EtaFilter eta_;
    double x2_az_f_ = 0.0;         // control-side smoothed lam_dot
    double x2_el_f_ = 0.0;
    double size_hist_[5] = {0, 0, 0, 0, 0};   // median-of-5 size prefilter
    int size_idx_ = 0;
    double az_hist_[5] = {0, 0, 0, 0, 0};      // Hampel angle windows
    double el_hist_[5] = {0, 0, 0, 0, 0};
    int hist_idx_ = 0;
    double t_reset_ = -1.0;                    // quarantine epoch (mission start)
};

}  // namespace leso
