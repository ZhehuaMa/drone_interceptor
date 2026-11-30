#pragma once

// LESO guidance backend — gyro-decoupled LOS filter + per-channel 3rd-order
// multi-rate LESO + eta (1/t_go) filter for high-dynamic-target interception.
//
// Pure-Python mirror of record: prototype/leso_core.py (verified closed-loop in
// prototype/sim_test_leso.py — 45/45 hits incl. 8 m/s orbits, 177 dB parasitic
// rotation suppression). The mirror covers the observer, the eta filter and the
// channel law; its non-SFT axial chain (k_pursuit on a width-scaled vc_est) is
// prototype-only - the C++ stack has neither, its axial chain is the controller's.
// Design decisions and their verification: doc/leso_dev_plan.md section 4
// (a log: later entries supersede earlier ones). Highlights:
//   - ZOH held-innovation correction (NOT leso.md's one-shot batch gains —
//     those are 2.76x/3.29x too hot and discretely unstable past wo~25 at
//     30 Hz vision), and NEVER extrapolate the held measurement by x2 (that
//     feeds beta2*age ~ +48/s positive feedback into the x2 row — rails x2).
//   - ENU z-up basis {e_R, e_az, e_el}, right-handed (e_az x e_el = e_R);
//     leso.md's NED basis pasted verbatim mirrors the elevation channel.
//   - No estimator state enters the stack. b0 = s / L_nom (s = bbox size /
//     focal length, L_nom a FIXED width prior) scales only the observer's known
//     ownship-acceleration input (b0 ~ 1/R) and the default-OFF d-hat
//     feed-forward gate; every command term is scale-free (PN on the measured
//     ownship closing speed, APN bias on r_hat = Vc_own/eta). Until 2026-11-30
//     the node could feed the IMM-UKF's width state x(9) as L_nom
//     (leso.use_estimator_width); that switch is gone.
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
        hist_n_ = 0;
        hist_head_ = 0;
    }

    bool initialized() const { return initialized_; }
    double lam() const { return x_(0); }
    double lamDot() const { return x_(1); }
    double dHat() const { return x_(2); }
    double lastMeasT() const { return t_meas_; }
    int gatesRejected() const { return gates_rejected_; }
    double lastInnov() const { return last_innov_; }       // rad, last innovation e
    double lastGainScale() const { return last_gain_scale_; }

    // New decoupled measurement at epoch t_meas. The observer state is at t_state_now
    // (>= t_meas: a bbox arrives ~50-100 ms AFTER its exposure), so the correction is
    // applied AT THE MEASUREMENT EPOCH and the state is then re-propagated to now with
    // the stored ownship-acceleration inputs (rewind / correct / replay).
    //
    // Why (2026-11-25, found by replaying a full-rate AirSim recording): the earlier
    // form computed the innovation against a FIRST-ORDER retrodicted state
    // (x1 - x2*lag) but added the pole-matched gains — designed for a correction at the
    // measurement epoch — to the CURRENT state. With lag = 87 ms (the real bbox latency;
    // the harness has 50 ms, which hid it) the innovation decay factor became
    // 1 - k1 - k2*T + k2*lag ~ 0.8-1.0 instead of the designed 0.22: x1 corrected slowly
    // while x2 kept taking full K2*e kicks. Measured on the recording: x2 error rms
    // 0.7-0.9 rad/s while the true LOS rate was 0.03-0.06 (sign agreement 30-45%), so
    // the lateral command was a random +-8 m/s^2 bang-bang.
    //
    // Correction at the epoch: x += K*e, K = [1-m^3, 3(1-m)^2(1+m)/(2T), (1-m)^3/T^2],
    // m = exp(-wo*T), T = frame interval — all eigenvalues of the discrete error map at
    // m (verified to 1e-5), unconditionally stable for any frame gap.
    // Tiered dropout policy: gap > 0.3 s RESETS; the innovation gate is adaptive
    // (10-sigma of measurement noise + predicted x2 drift over the gap, capped by
    // innov_gate); gap > 2 frames decays x3 (stale disturbance info).
    bool visionUpdate(double lam_meas, double t_meas, double t_state_now) {
        if (!initialized_) {
            reset(lam_meas, t_meas);
            return true;
        }
        const double gap = t_meas - t_meas_;
        if (gap <= 0.0) return false;                     // duplicate / out-of-order stamp
        if (gap > 0.3) {
            reset(lam_meas, t_meas);
            return true;
        }

        // ---- locate the interval that contains the measurement epoch
        Eigen::Vector3d x_at = x_;
        int k = -1;                                       // ring index of that interval
        double h = 0.0;                                   // partial step length to t_meas
        double u_k = 0.0;                                 // its input
        for (int n = 0; n < hist_n_; ++n) {
            const int idx = (hist_head_ + hist_n_ - 1 - n) % kHist;   // newest first
            const Snap& sn = hist_[idx];
            if (t_meas >= sn.t0 && t_meas < sn.t0 + sn.dt) {
                k = idx;
                if (sn.has_m && t_meas >= sn.tm) {
                    x_at = Eigen::Vector3d(sn.xm[0], sn.xm[1], sn.xm[2]);
                    h = t_meas - sn.tm;
                } else {
                    x_at = Eigen::Vector3d(sn.x0[0], sn.x0[1], sn.x0[2]);
                    h = t_meas - sn.t0;
                }
                u_k = sn.u;
                break;
            }
        }
        bool in_history = (k >= 0);
        double lead = 0.0;                                 // epoch ahead of the state [s]
        double lag_fb = 0.0;                               // fallback: epoch behind the state
        if (in_history) {
            if (h > 0.0) {                                // Euler partial step to the epoch
                x_at(0) += x_at(1) * h;
                x_at(1) += (x_at(2) - u_k) * h;
            }
        } else if (t_meas < t_state_) {
            // too old for the history (or none recorded yet): second-order retrodiction,
            // and the corrected state is re-propagated to t_state_ below with the last
            // input (the first-order form left x1 short by x2*lag)
            lag_fb = clamp(t_state_ - t_meas, 0.0, 0.2);
            x_at(0) += -x_at(1) * lag_fb + 0.5 * (x_at(2) - u_last_) * lag_fb * lag_fb;
            x_at(1) += -(x_at(2) - u_last_) * lag_fb;
        } else if (t_meas > t_state_) {
            // measurement epoch slightly AHEAD of the state (latency < one control period):
            // the innovation must be taken against the state predicted to the epoch, not
            // against the state at t_state_ — otherwise e carries a -lamdot*delta bias that
            // K2/K3 turn into a frame-rate ripple (seen: 3-frame limit cycle, x3 swinging
            // 0.05..0.48 around a true 0.25 rad/s^2 at lamdot = -1 rad/s)
            lead = std::min(t_meas - t_state_, 0.05);
            x_at(0) += x_at(1) * lead;
        }
        // else (t_meas == t_state_): correct the state in place

        double e = lam_meas - x_at(0);
        while (e > M_PI) e -= 2.0 * M_PI;
        while (e < -M_PI) e += 2.0 * M_PI;
        last_innov_ = e;
        const double gate = std::min(std::max(10.0 * std::sqrt(0.0015 * 0.0015 +
                                                    x_at(1) * x_at(1) * gap * gap), 0.05),
                                     cfg_.innov_gate);
        const double T = clamp(gap, 0.005, 0.3);
        if (std::abs(e) > gate) {
            ++gates_rejected_;
            if (++reject_streak_ < cfg_.reject_reset_streak) return false;
            // sustained rejects: the free-running state has diverged from the
            // measurements — re-initialise AT THE EPOCH (angle = measurement,
            // derivatives zero) and let the replay below carry it forward
            x_at = Eigen::Vector3d(lam_meas, 0.0, 0.0);
            reject_streak_ = 0;
            last_gain_scale_ = 0.0;
        } else {
            reject_streak_ = 0;
            if (gap > 0.067) {
                x_at(2) *= std::exp(-gap / 0.5);
            }
            // measurement-noise governor: scale the pole-matched gains with the
            // EMA innovation magnitude (clean -> full gain; noisy detector -> the
            // correction de-tunes instead of railing x2/d)
            const double a_innov = clamp(T / cfg_.innov_tau, 0.0, 1.0);
            innov_ema_ += a_innov * (std::abs(e) - innov_ema_);
            const double gain_scale = clamp(cfg_.innov_noise_ref /
                                                std::max(innov_ema_, 1e-6),
                                            cfg_.innov_gain_floor, 1.0);
            last_gain_scale_ = gain_scale;
            const double m = std::exp(-cfg_.wo * T);
            const double k1 = gain_scale * (1.0 - m * m * m);
            const double k2 = gain_scale * 3.0 * (1.0 - m) * (1.0 - m) * (1.0 + m) / (2.0 * T);
            const double k3 = gain_scale * (1.0 - m) * (1.0 - m) * (1.0 - m) / (T * T);
            // per-frame state-jump caps: K2*e can reach 3.9 rad/s in ONE frame at
            // wo=15/30 Hz — a single outlier then rails x2 before any gate reacts.
            x_at(0) += k1 * e;
            x_at(1) = clamp(clamp(x_at(1) + k2 * e, x_at(1) - 0.35, x_at(1) + 0.35),
                            -cfg_.x2_max, cfg_.x2_max);
            x_at(2) = clamp(clamp(x_at(2) + k3 * e, x_at(2) - 1.5, x_at(2) + 1.5),
                            -cfg_.d_max, cfg_.d_max);
        }

        // ---- replay forward to the state epoch with the stored inputs
        Eigen::Vector3d x = x_at;
        if (in_history) {
            {
                Snap& sk = hist_[k];
                sk.has_m = true;
                sk.tm = t_meas;
                for (int i = 0; i < 3; ++i) sk.xm[i] = x(i);
                const double rem = (sk.t0 + sk.dt) - t_meas;
                if (rem > 1e-9) {
                    x(0) += x(1) * rem;
                    x(1) += (x(2) - sk.u) * rem;
                }
            }
            // intervals AFTER k, oldest-first: each one restarts from the replayed state
            const int after = (hist_head_ + hist_n_ - 1 - k + kHist) % kHist;
            for (int n = 1; n <= after; ++n) {
                Snap& sn = hist_[(k + n) % kHist];
                for (int i = 0; i < 3; ++i) sn.x0[i] = x(i);
                sn.has_m = false;
                x(0) += x(1) * sn.dt;
                x(1) += (x(2) - sn.u) * sn.dt;
            }
            x(1) = clamp(x(1), -cfg_.x2_max, cfg_.x2_max);
            x(2) = clamp(x(2), -cfg_.d_max, cfg_.d_max);
        } else if (lead > 0.0) {
            // back-date the corrected state to t_state_ so the next step integrates a
            // full period from a consistent epoch
            x(0) -= x(1) * lead;
        } else if (lag_fb > 0.0) {
            // forward-date the corrected epoch state back to t_state_
            x(0) += x(1) * lag_fb + 0.5 * (x(2) - u_last_) * lag_fb * lag_fb;
            x(1) += (x(2) - u_last_) * lag_fb;
            x(1) = clamp(x(1), -cfg_.x2_max, cfg_.x2_max);
        }
        x_ = x;
        t_meas_ = t_meas;
        return true;
    }

    // One IMU/control-rate tick: PURE predict (a_M_perp measured, d held).
    // Vision older than stale_hold_s: relax d-hat toward 0. The interval is recorded
    // so a later-arriving measurement can be processed at its own epoch.
    void step(double dt, double t_now, double b0, double a_M_perp) {
        if (!initialized_ || dt <= 0.0) {
            t_state_ = t_now;
            return;
        }
        const double u = b0 * a_M_perp;
        u_last_ = u;
        push_snap(t_state_, dt, u);
        const double dx3 = ((t_now - t_meas_) > cfg_.stale_hold_s)
                               ? -x_(2) / cfg_.tau_d_relax : 0.0;
        x_(0) += x_(1) * dt;
        x_(1) = clamp(x_(1) + (x_(2) - u) * dt, -cfg_.x2_max, cfg_.x2_max);
        x_(2) = clamp(x_(2) + dx3 * dt, -cfg_.d_max, cfg_.d_max);
        t_state_ = t_now;
    }

private:
    // One predict interval of the state history: state at t0, the input u = b0*a_M_perp
    // applied over [t0, t0+dt], and (if a measurement fell inside it) the corrected
    // state xm at its epoch tm.
    struct Snap {
        double t0 = 0.0, dt = 0.0, u = 0.0;
        double x0[3] = {0.0, 0.0, 0.0};
        bool has_m = false;
        double tm = 0.0;
        double xm[3] = {0.0, 0.0, 0.0};
    };
    static constexpr int kHist = 64;      // 0.64 s at the 100 Hz control rate

    void push_snap(double t0, double dt, double u) {
        if (hist_n_ == kHist) {
            hist_head_ = (hist_head_ + 1) % kHist;
            --hist_n_;
        }
        Snap& s = hist_[(hist_head_ + hist_n_) % kHist];
        s = Snap();
        s.t0 = t0; s.dt = dt; s.u = u;
        for (int i = 0; i < 3; ++i) s.x0[i] = x_(i);
        ++hist_n_;
    }

    LesoChannelConfig cfg_;
    Eigen::Vector3d x_ = Eigen::Vector3d::Zero();
    bool initialized_ = false;
    double t_meas_ = -1.0;
    double t_state_ = -1.0;
    double innov_ema_ = 0.0;
    double last_innov_ = 0.0;
    double last_gain_scale_ = 1.0;
    int gates_rejected_ = 0;
    int reject_streak_ = 0;
    Snap hist_[kHist];
    double u_last_ = 0.0; // last predict input (fallback re-propagation)
    int hist_n_ = 0;      // number of valid intervals
    int hist_head_ = 0;   // ring index of the oldest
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
    double eta_gain_cap = 2.5;     // cap on eta in eta-keyed attenuation only
    double vc_own_floor = 6.0;     // m/s, floor on the ownship-closing PN speed
                                   // (early flight / abeam geometry)
    // Scale-free APN bias: a_bias = (N/2)*kR*R_hat*(d_hat - 2*eta*lamdot),
    // R_hat = Vc_own/eta (survey 2026-11-20: 3.03m -> 0.05m vs 8 m/s^2 target;
    // kR MUST clamp <= 1 — kR=2 destabilizes). 0 disables.
    double apn_kr = 0.5;
    double apn_a_max = 3.0;       // m/s^2 bias clamp
    double eta_atten_lo = 1.0;     // eta-keyed close attenuation window
    double eta_atten_hi = 3.0;
    double atten_floor = 0.4;
    double x2_deadband = 0.015;    // rad/s, deadband (HARNESS; AirSim yaml 0.03)
    double x2_ctrl_tau = 0.02;     // s, EMA on the CONTROL-side lam_dot (HARNESS
                                   // default — terminal agility; AirSim yaml 0.35:
                                   // the raw x2 carries the detector's frame jitter)
    double stale_taper_s = 1.5;    // s without vision -> authority taper
    double stale_tau = 1.0;        // s, exponential decay of authority
    // FAR-RANGE authority ramp keyed on ETA (t_go proxy — scale-free; the
    // b0-keyed form leaked the W prior through L_nom into the trigger): the
    // launch/pitch-over phase delivers maximally-corrupted detections, and
    // full early authority bang-bangs the attitude before guidance settles
    // (AirSim camera-guard aborts within 2 s of airborne). eta ramped through
    // an EMA for gate stability; full authority inside ~2 t_go.
    double att_eta_on = 0.5;       // 1/s: authority ramps up as eta_ema rises
    double att_eta_tau = 0.5;      // s, eta EMA for the ramp
    // ---- Scale-Free Terminal (SFT): tau-law axial + bearing-only vertical.
    // The W-prior error is a near-constant range-scale k that corrupts every
    // r_est-keyed endgame quantity (observed w_est drift 0.56..1.9 -> 3x
    // scale -> early-gated stalls). SFT replaces the axial chain inside the
    // terminal with the CONSTANT-DECELERATION ARRIVAL law in scale-free
    // observables ONLY: Vc_des = 2*a_brk/eta (Vc^2 = 2*a*R with eta = Vc/R —
    // W cancels EXACTLY; eta measured, Vc_meas = OWNSHIP closing speed from
    // the IMU/strapdown own velocity projected on the LOS — no vision scale).
    // Trigger eta >= sft_eta_on (t_go <= 1/eta_on). The vertical rides the
    // bearing-only el channel (collision-course elevation nulling) instead of
    // the r_est-scaled dz cascade.
    bool   sft_enable  = false;
    double sft_eta_on  = 0.55;     // 1/s eta_ema terminal entry (0.8 never fired
                                   // in AirSim: the eta EMA peaked ~0.6 under
                                   // Kalman oscillation — slow_r1 passed at 23 m/s)
    double sft_bpx_on  = 40.0;     // px RANGE gate (median bbox, monotone in R;
                                   // ~35 m for the 1.87 m detector-equivalent width)
    double sft_a_brk   = 4.0;      // m/s^2 design deceleration (slow terminal:
                                   // hits passed at ~13 m/s, misses at 21-24)
    double sft_k_ax    = 1.5;      // axial speed-loop gain
    double sft_a_ax_max = 8.0;     // m/s^2 axial accel clamp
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
    double b0 = 0.0, eta = 0.0;      // size/focal over the fixed width prior (~1/R), 1/t_go
    double att = 1.0;              // combined stale/eta attenuation applied
    bool   sft_active = false;     // scale-free terminal engaged this tick
    double a_R_tau = 0.0;          // m/s^2 tau-law axial accel along e_R
    double el_term_full = 0.0;     // m/s^2 bearing-only vertical (el channel)
    double vc_own = 0.0;           // m/s measured ownship closing (for the
                                   // vertical ride-the-LOS law)
    // diagnostics (published on the debug topic; no control use)
    double x2_az_f = 0.0, x2_el_f = 0.0;   // control-side (EMA) lam_dot
    double eta_ema = 0.0;
    double innov_az = 0.0, innov_el = 0.0; // last observer innovation (rad)
    double gs_az = 1.0, gs_el = 1.0;       // noise-governor gain scale
    double fed_az = 0.0, fed_el = 0.0;     // last measurement fed to the observer
    double fed_t = -1.0;                   // its epoch
    bool   fed_ok = false;                 // accepted by both channels
    double a_pn_az = 0.0, a_bias_az = 0.0; // diagnostic: the two terms of the az command
                                            // before clamps/attenuation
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
        eta_ema_ = 0.0;
        sft_bpx_ok_ = false;
    }

    bool initialized() const { return az_.initialized() && el_.initialized(); }

    // Decoupled LOS measurement (world frame, from the timestamp-matched camera
    // pose + pixel ray) + bbox size. Returns false when the frame was rejected.
    bool visionUpdate(double lam_az_meas, double lam_el_meas, double size_px,
                      double fx, double t_cam, double t_state_now) {
        sft_bpx_ok_ = sft_bpx_ok_ || (p_.sft_bpx_on > 0.0 && size_px >= p_.sft_bpx_on);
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
        // Hampel only on a FULL window: the ring's zero-initialized slots
        // otherwise poison the median for the first 4 frames after every
        // reset (median=0 replaced real measurements with 0 -> phantom
        // negative lam_dot -> reverse turn; python mirror uses a growing
        // list and never had this)
        const double az_h = (hist_idx_ >= 5) ? hampel(az_hist_, 5, lam_az_meas) : lam_az_meas;
        const double el_h = (hist_idx_ >= 5) ? hampel(el_hist_, 5, lam_el_meas) : lam_el_meas;
        const bool ok_az = az_.visionUpdate(az_h, t_cam, t_state_now);
        const bool ok_el = el_.visionUpdate(el_h, t_cam, t_state_now);
        fed_az_ = az_h; fed_el_ = el_h; fed_t_ = t_cam;
        fed_ok_ = ok_az && ok_el;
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
    // normal-channel commands. L_nom = fixed width prior, m: with the bbox size it
    // scales the observer's known input only (b0 = s / L_nom ~ 1/R). No estimator state.
    LesoOutput step(double t_now, double dt, const Eigen::Vector3d& a_world,
                    double L_nom, double v_des_cruise, double vc_own) {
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
        // far-range authority ramp: ETA-keyed (scale-free), EMA-smoothed
        eta_ema_ += clamp(dt / std::max(p_.att_eta_tau, 1e-3), 0.0, 1.0) * (eta - eta_ema_);
        const double att_far = 0.15 + 0.85 * clamp(eta_ema_ / std::max(p_.att_eta_on, 1e-6), 0.0, 1.0);
        out.att = att_eta * att_stale * att_far;
        // the elevation channel (vertical PN) keeps full close-range authority: the
        // eta-keyed attenuation exists to damp the horizontal close-range weave, and
        // cutting the vertical law to 0.4 inside t_go < 1 s is what let the LOS
        // elevation rate run away in the terminal (2026-11-25)
        const double att_el = att_stale * att_far;

        // control-side lam_dot: EMA-smoothed + deadbanded inside channelCmd
        const double a_ctrl = clamp(dt / p_.x2_ctrl_tau, 0.0, 1.0);
        x2_az_f_ += a_ctrl * (az_.lamDot() - x2_az_f_);
        x2_el_f_ += a_ctrl * (el_.lamDot() - x2_el_f_);

        out.a_az = channelCmd(x2_az_f_, az_.dHat(), eta, b0, vc_own,
                              &out.a_pn_az, &out.a_bias_az) * out.att;
        out.a_az *= clamp(std::cos(el) * std::cos(el), 0.0, 1.0);  // zenith guard
        out.a_el = channelCmd(x2_el_f_, el_.dHat(), eta, b0, vc_own) * att_el;
        // ownship closing + filtered elevation for the controller's vertical law
        // (this assignment was lost in a later patch and the controller's
        // `leso.vc_own > 1.0` gates were dead until 2026-11-25 — found from a
        // full-rate recording: lout.vc_own == 0 in every debug frame)
        out.vc_own = vc_own;
        out.x2_az_f = x2_az_f_; out.x2_el_f = x2_el_f_; out.eta_ema = eta_ema_;
        out.innov_az = az_.lastInnov(); out.innov_el = el_.lastInnov();
        out.gs_az = az_.lastGainScale(); out.gs_el = el_.lastGainScale();
        out.fed_az = fed_az_; out.fed_el = fed_el_; out.fed_t = fed_t_; out.fed_ok = fed_ok_;
        // Scale-free terminal tau law (axial): constant-deceleration arrival
        // expressed with eta only; vc_own is ownship closing (no vision scale)
        // Trigger on the SUSTAINED eta EMA (raw eta spikes to 1-3 at 60 m from
        // Kalman transients on small bboxes — a spike-triggered tau law braked
        // the closure at 60 m and stalled it at 40.05 m, deterministically).
        // DUAL-AND trigger: eta_ema confirmation (τ dynamics, spike-resistant)
        // AND a monotone RANGE gate (median bbox px — no filter dynamics; the
        // eta Kalman STARTUP spike (1.67 at 57 m in probe) must not fire the
        // tau law at mid-course: 60 m braking = 17-45 m stall, measured).
        // bpx 55 px ~= 35 m for the 1.87 m detector width: braking 23->9 m/s^2
        // over ~28 m reaches the floor near 7 m.
        if (p_.sft_enable && eta_ema_ >= p_.sft_eta_on && sft_bpx_ok_) {
            out.sft_active = true;
            // floor the commanded speed at the terminal floor so a residual
            // eta overestimate cannot brake below a kinetic pass
            const double vc_des = std::max(std::min(v_des_cruise,
                                                    2.0 * p_.sft_a_brk / std::max(eta_ema_, 1e-3)),
                                           0.45 * v_des_cruise);
            out.a_R_tau = clamp(p_.sft_k_ax * (vc_des - vc_own),
                                -p_.sft_a_ax_max, p_.sft_a_ax_max) * out.att;
            out.el_term_full = out.a_el * std::cos(el);  // bearing-only vertical
        }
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

    double channelCmd(double x2_f, double d_hat, double eta, double b0,
                      double vc_own, double* pn_out = nullptr, double* bias_out = nullptr) const {
        // x2_f: CONTROL-side (EMA-smoothed) lam_dot.
        // PN product on the OWNSHIP closing speed (survey 2026-11-20, passive-
        // seeker practice): a = N*Vc_own*lam_dot with Vc_own = v_own . e_R —
        // the vision scale (eta_hat spikes, b0 = s/L_nom) leaves the law
        // ENTIRELY. k_own = Vc_own/Vc_true in [0.6,1.6] for <=4.5 m/s targets
        // keeps N_eff inside the [2.5,6] stability corridor by construction.
        // (The old N*eta_hat*x2/b0 product hit 562x effective gain on an eta
        // spike at 60 m and spun the vehicle around the target.)
        if (std::abs(x2_f) < p_.x2_deadband) x2_f = 0.0;
        const double n_eff = p_.N - (p_.N - p_.N_low) *
            clamp((std::abs(x2_f) - p_.N_ldot_lo) /
                  std::max(p_.N_ldot_hi - p_.N_ldot_lo, 1e-6), 0.0, 1.0);
        const double v_pn = std::max(vc_own, p_.vc_own_floor);
        double a_pn = n_eff * v_pn * x2_f;
        if (pn_out) *pn_out = a_pn;
        // scale-free APN bias (orbit-lead compensation, W-free)
        if (p_.apn_kr > 0.0 && eta_ema_ >= p_.sft_eta_on) {
            const double r_hat = v_pn / std::max(eta, 1e-3);
            const double d_eff = clamp(d_hat - 2.0 * eta * x2_f, -4.0, 4.0);
            const double a_bias = 0.5 * n_eff * p_.apn_kr * r_hat * d_eff;
            const double a_bias_c = clamp(a_bias, -p_.apn_a_max, p_.apn_a_max);
            if (bias_out) *bias_out = a_bias_c;
            a_pn += a_bias_c;
        }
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
    double eta_ema_ = 0.0;                      // authority-ramp eta EMA
    bool   sft_bpx_ok_ = false;                 // direct bbox terminal trigger (latched)
    double size_hist_[5] = {0, 0, 0, 0, 0};   // median-of-5 size prefilter
    int size_idx_ = 0;
    double az_hist_[5] = {0, 0, 0, 0, 0};      // Hampel angle windows
    double el_hist_[5] = {0, 0, 0, 0, 0};
    int hist_idx_ = 0;
    double t_reset_ = -1.0;                    // quarantine epoch (mission start)
    double fed_az_ = 0.0, fed_el_ = 0.0, fed_t_ = -1.0;   // last fed measurement
    bool fed_ok_ = false;
};

}  // namespace leso
