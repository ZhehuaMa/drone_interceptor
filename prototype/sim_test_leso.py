#!/usr/bin/env python3
"""Closed-loop pure-Python testbed for the LESO guidance core (leso_core.py).

Mirrors prototype/ros2_sim_node.py's plant exactly (first-order body-rate
tracking, thrust along body-z, drag, semi-strapdown pitch gimbal with 0.1 s
lag + 5 deg down-gaze bias, pinhole projection, pixel noise) so behavior here
transfers to the ROS harness / AirSim.

Ablation A/B inside this file (both share the SAME gyro-decoupled LOS, eta
filter, attitude tail — isolates the observer contribution):
  --backend leso : full LESO-APN (d-hat feedforward + tanh term)
  --backend png  : d_ff_gain=0, k_nl=0 (pure scale-free PN through the eta/b0)
The C++ IMM-UKF baseline-of-record comes from the ROS harness scenarios
(ros2_sim_*_summary.txt) — P3 does that A/B in-harness.

Extra beyond ros2_sim_node: modeled vision latency (bbox stamped at capture,
delivered later — exercises the camera-pose ring retrodiction), and a
decoupling self-test (leso.md stage-1: static target + injected attitude
shake; lambda must stay flat to >=20 dB).

Run:  python3 sim_test_leso.py --scenario all
      python3 sim_test_leso.py --scenario orbit_fast --backend png --seed 3
"""

from __future__ import annotations

import argparse
import math
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from leso_core import (  # noqa: E402
    CameraPoseRing, EtaConfig, GuidanceConfig, LesoConfig, LesoGuidance,
    clamp, decoupled_los, los_basis, pixel_ray_rdf, wrap_angle,
)

G = 9.80665
DRAG_COEFF = 0.1125
RATE_TAU = 0.02
CTRL_RATE = 100.0
CAM_RATE = 30.0
GIMBAL_TAU = 0.1
GIMBAL_BIAS = math.radians(5.0)
CAM_W, CAM_H = 1536, 960
CAM_FOV_DEG = 72.0
FX = FY = (CAM_W / 2.0) / math.tan(math.radians(CAM_FOV_DEG) / 2.0)
FOV_HALF_H = math.atan2(CAM_W / 2.0, FX)
FOV_HALF_V = math.atan2(CAM_H / 2.0, FX)
R_B2C_BASE = np.array([[0.0, -1.0, 0.0], [0.0, 0.0, -1.0], [1.0, 0.0, 0.0]])
INTERCEPT_RANGE = 1.0
T0 = 1.0   # sim epoch offset: the pose ring rejects t <= 0 (mirrors C++)


def Rx(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[1, 0, 0], [0, c, -s], [0, s, c]])


def skew(w):
    return np.array([[0.0, -w[2], w[1]], [w[2], 0.0, -w[0]], [-w[1], w[0], 0.0]])


def R_to_euler(R):
    pitch = math.atan2(-R[2, 0], math.hypot(R[2, 1], R[2, 2]))
    roll = math.atan2(R[2, 1], R[2, 2])
    yaw = math.atan2(R[1, 0], R[0, 0])
    return roll, pitch, yaw


def R_to_quat(R):
    tr = R[0, 0] + R[1, 1] + R[2, 2]
    if tr > 0:
        s = math.sqrt(tr + 1.0) * 2
        w = 0.25 * s
        x = (R[2, 1] - R[1, 2]) / s
        y = (R[0, 2] - R[2, 0]) / s
        z = (R[1, 0] - R[0, 1]) / s
    elif R[0, 0] > R[1, 1] and R[0, 0] > R[2, 2]:
        s = math.sqrt(1.0 + R[0, 0] - R[1, 1] - R[2, 2]) * 2
        w = (R[2, 1] - R[1, 2]) / s; x = 0.25 * s
        y = (R[0, 1] + R[1, 0]) / s; z = (R[0, 2] + R[2, 0]) / s
    elif R[1, 1] > R[2, 2]:
        s = math.sqrt(1.0 + R[1, 1] - R[0, 0] - R[2, 2]) * 2
        w = (R[0, 2] - R[2, 0]) / s; x = (R[0, 1] + R[1, 0]) / s
        y = 0.25 * s; z = (R[1, 2] + R[2, 1]) / s
    else:
        s = math.sqrt(1.0 + R[2, 2] - R[0, 0] - R[1, 1]) * 2
        w = (R[1, 0] - R[0, 1]) / s; x = (R[0, 2] + R[2, 0]) / s
        y = (R[1, 2] + R[2, 1]) / s; z = 0.25 * s
    q = np.array([w, x, y, z])
    return q / np.linalg.norm(q)


class Plant:
    """Quadrotor + gimbal, mirrors ros2_sim_node.step_quadrotor/update_gimbal."""

    def __init__(self, pos0, yaw0=0.0):
        self.pos = np.array(pos0, dtype=float)
        self.vel = np.zeros(3)
        cy, sy = math.cos(yaw0), math.sin(yaw0)
        self.R_b2n = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]])
        self.omega = np.zeros(3)
        self.gimbal_pitch = GIMBAL_BIAS

    def step(self, throttle, omega_cmd, dt):
        self.omega = self.omega + (np.asarray(omega_cmd, float) - self.omega) * (dt / RATE_TAU)
        w = self.omega * dt
        ang = float(np.linalg.norm(w))
        if ang > 1e-9:
            k = w / ang
            dR = np.eye(3) + math.sin(ang) * skew(k) + (1 - math.cos(ang)) * skew(k) @ skew(k)
            self.R_b2n = self.R_b2n @ dR
            U, _, Vt = np.linalg.svd(self.R_b2n)
            self.R_b2n = U @ Vt
        a_world = self.R_b2n @ np.array([0, 0, throttle]) - np.array([0, 0, G])
        a_world = a_world - DRAG_COEFF * self.vel
        self.vel = self.vel + a_world * dt
        self.pos = self.pos + self.vel * dt
        return a_world

    def step_gimbal(self, dt):
        own_pitch = R_to_euler(self.R_b2n)[1]
        servo_cmd = -own_pitch + GIMBAL_BIAS
        alpha = 1.0 - math.exp(-dt / GIMBAL_TAU)
        self.gimbal_pitch += alpha * (servo_cmd - self.gimbal_pitch)
        return self.gimbal_pitch

    def camera_pose(self):
        """RDF camera->world rotation incl. gimbal (used for q_C_W ring)."""
        R_b2c = Rx(self.gimbal_pitch) @ R_B2C_BASE
        return self.R_b2n @ R_b2c.T

    def project(self, target_pos, target_width):
        rel = target_pos - self.pos
        R_n2c = Rx(self.gimbal_pitch) @ R_B2C_BASE @ self.R_b2n.T
        p = R_n2c @ rel
        if p[2] <= 0.5:
            return None
        u = FX * p[0] / p[2]
        v = FY * p[1] / p[2]
        s = FX * target_width / p[2]
        in_fov = (abs(math.atan2(p[0], p[2])) < FOV_HALF_H and
                  abs(math.atan2(p[1], p[2])) < FOV_HALF_V)
        return u, v, s, in_fov


# ---------------------------------------------------------------------------
# Scenarios: (target0, vel_fn(t)->world vel, uav0, uav_yaw, sim_time,
#             width, noise_px, noise_size, dropout=(a,b), detect_min_px)
# ---------------------------------------------------------------------------
def orbit_vel(radius, speed, phase0=0.0):
    def vel(t):
        a = speed * t / radius + phase0
        return np.array([-speed * math.sin(a), speed * math.cos(a), 0.0])
    return vel


def jink_vel(amp, freq, v_close):
    def vel(t):
        return np.array([v_close, amp * math.sin(2 * math.pi * freq * t), 0.6 * math.sin(2 * math.pi * freq * 0.5 * t)])
    return vel


SCENARIOS = {
    'hover':      dict(t0=[40, 0, 10], vel=lambda t: np.zeros(3), uav0=[0, 0, 10],
                       T=20.0, width=1.5, noise=1.5, noise_s=2.0),
    'crossing':   dict(t0=[50, 20, 12], vel=lambda t: np.array([-3.0, 2.0, 0.0]),
                       uav0=[0, 0, 10], T=25.0, width=1.5, noise=1.5, noise_s=2.0),
    # C++ ros2_sim 'maneuvering' equivalent: CT radius 15, speed 4.5, omega=0.3
    # (C++ IMM-UKF baseline-of-record: intercepted 5.17 s, min range 0.06 m)
    'maneuvering': dict(t0=[45, 0, 10], vel=orbit_vel(15.0, 4.5),
                        uav0=[0, 0, 10], T=25.0, width=1.5, noise=1.5, noise_s=2.0),
    # AirSim balloon ceiling (radius 10, 5 m/s) and headroom (8 m/s)
    'orbit_5':    dict(t0=[60, 0, 12], vel=orbit_vel(10.0, 5.0),
                       uav0=[0, 0, 10], T=25.0, width=1.5, noise=1.5, noise_s=2.0),
    'orbit_fast': dict(t0=[60, 0, 12], vel=orbit_vel(10.0, 8.0),
                       uav0=[0, 0, 10], T=25.0, width=1.5, noise=1.5, noise_s=2.0),
    # extreme: 10 m/s^2 centripetal (2x AirSim ceiling)
    'ct_hard':    dict(t0=[55, 0, 11], vel=orbit_vel(10.0, 10.0),
                       uav0=[0, 0, 10], T=25.0, width=1.5, noise=1.5, noise_s=2.0),
    'jink':       dict(t0=[45, 0, 11], vel=jink_vel(4.0, 0.4, -5.0),
                       uav0=[0, 0, 10], T=25.0, width=1.5, noise=1.5, noise_s=2.0),
    'dropout':    dict(t0=[40, 5, 10], vel=lambda t: np.array([-2.0, 1.0, 0.0]),
                       uav0=[0, 0, 10], T=25.0, width=1.5, noise=1.5, noise_s=2.0,
                       dropout=(6.0, 8.0)),
    'noise':      dict(t0=[35, 0, 10], vel=lambda t: np.zeros(3), uav0=[0, 0, 10],
                       T=25.0, width=1.5, noise=5.0, noise_s=6.0),
    'wrong_w':    dict(t0=[40, 0, 10], vel=lambda t: np.zeros(3), uav0=[0, 0, 10],
                       T=25.0, width=0.6, noise=1.5, noise_s=2.0),  # L_nom 1.0 vs 0.6
    # AirSim-detector analog: multiplicative size over-bound jitter (observed
    # +-15-25% single-frame, e.g. 107.9->133->120 px) on the orbit scenario
    'orbit_5_noisy': dict(t0=[60, 0, 12], vel=orbit_vel(10.0, 5.0),
                          uav0=[0, 0, 10], T=25.0, width=1.5, noise=1.5,
                          noise_s=2.0, size_frac_noise=0.18),
    # + impulsive ANGLE outliers: 12% of frames the bbox center jumps to a
    # uniform random point (detector lock jump during body rotation) — the
    # AirSim failure driver (24.7 deg rms frame jitter)
    'orbit_5_spiky': dict(t0=[60, 0, 12], vel=orbit_vel(10.0, 5.0),
                          uav0=[0, 0, 10], T=25.0, width=1.5, noise=1.5,
                          noise_s=2.0, size_frac_noise=0.18, ang_spike_p=0.12),
}


def integrate_target(scen, dt, T):
    """Precompute target trajectory (vel_fn may be path-dependent via orbit)."""
    ts = [0.0]
    ps = [np.array(scen['t0'], float)]
    vs = [np.array(scen['vel'](0.0), float)]
    n = int(round(T / dt))
    for i in range(n):
        t = i * dt
        v = np.array(scen['vel'](t + dt), float)
        ps.append(ps[-1] + 0.5 * (vs[-1] + v) * dt)   # trapezoid
        vs.append(v)
        ts.append((i + 1) * dt)
    return np.array(ts), np.array(ps), np.array(vs)


def run_scenario(name, backend='leso', seed=0, vision_latency=0.05,
                 wo=15.0, L_nom=None, v_des=20.0, verbose=False,
                 d_ff=None, N=None, terminal_floor=None, eta_gain_cap=None):
    rng = np.random.default_rng(seed)
    scen = SCENARIOS[name]
    dt = 1.0 / CTRL_RATE
    ts, tpos, tvel = integrate_target(scen, dt, scen['T'])

    plant = Plant(scen['uav0'])
    ring = CameraPoseRing()
    cfg = GuidanceConfig(v_des=v_des)
    if L_nom is not None:
        cfg.L_nom = L_nom
    if d_ff is not None:
        cfg.d_ff_gain = d_ff
    if N is not None:
        cfg.N_az = cfg.N_el = N
    if terminal_floor is not None:
        cfg.terminal_floor = terminal_floor
    if eta_gain_cap is not None:
        cfg.eta_gain_cap = eta_gain_cap
    if backend == 'png':
        cfg.d_ff_gain = 0.0
        cfg.k_nl = 0.0
    if backend == 'sft':
        cfg.sft_enable = True
    gui = LesoGuidance(cfg, LesoConfig(wo=wo), EtaConfig(sigma_px=scen['noise_s']))

    log = {k: [] for k in ('t', 'range', 'lam_az_t', 'lam_el_t', 'lam_az_hat',
                           'lam_az_dot', 'lam_el_dot', 'd_az_hat', 'd_az_true',
                           'eta_hat', 'eta_true', 'fov_ok', 'bank', 'vc_true',
                           'd_el_hat', 'd_el_true', 'pitch', 'roll')}
    min_range = 1e9
    min_range_t = None
    min_range_miss = None   # (d_az, d_el) miss decomposition at closest approach
    intercepted_t = None
    dropped_frames = 0
    rejected_frames = 0
    v_fov_viol = 0.0
    prev_a_world = np.zeros(3)

    cam_period = 1.0 / CAM_RATE
    next_cam_t = 0.0
    pending = []   # (deliver_t, t_cam, u, v, s)
    guidance_started = False

    for i in range(len(ts)):
        t = T0 + ts[i]
        # ---- target truth at t
        tgt = tpos[i]
        rel = tgt - plant.pos
        rng_ = float(np.linalg.norm(rel))
        min_range = min(min_range, rng_)
        if rng_ < INTERCEPT_RANGE and intercepted_t is None:
            intercepted_t = t
        lam_az_t = math.atan2(rel[1], rel[0])
        lam_el_t = math.asin(clamp(rel[2] / max(rng_, 0.1), -1, 1))
        if rng_ < min_range + 1e-9:
            min_range_t = t
            _, e_az_v, e_el_v = los_basis(lam_az_t, lam_el_t)
            min_range_miss = (float(np.dot(rel, e_az_v)), float(np.dot(rel, e_el_v)))
        # true quantities for diagnostics
        _, e_az_v, e_el_v = los_basis(lam_az_t, lam_el_t)
        vc_true = 0.0
        if i + 1 < len(ts):
            r1 = tpos[i + 1] - plant.pos - plant.vel * dt   # approx next rel
            vc_true = (rng_ - float(np.linalg.norm(r1))) / dt
        a_t_perp_az = 0.0
        if i + 1 < len(ts):
            a_t = (tvel[i + 1] - tvel[i]) / dt
            a_t_perp_az = float(np.dot(a_t, e_az_v))
        d_true_az = a_t_perp_az / max(rng_, 1.0)   # (+ 2*eta*lamdot term; diag only)

        # ---- camera capture (stamped at t_cam = t, delivered with latency)
        if t >= next_cam_t - 1e-9:
            next_cam_t += cam_period
            proj = plant.project(tgt, scen['width'])
            if proj is not None:
                u, v, s, in_fov = proj
                u += rng.normal(0, scen['noise'])
                v += rng.normal(0, scen['noise'])
                sfn = float(scen.get('size_frac_noise', 0.0))
                if sfn > 0.0:
                    s *= math.exp(rng.normal(0.0, sfn))   # multiplicative jitter
                asp = float(scen.get('ang_spike_p', 0.0))
                if asp > 0.0 and rng.random() < asp:
                    u += rng.uniform(-0.35, 0.35) * CAM_W
                    v += rng.uniform(-0.35, 0.35) * CAM_H
                s = max(1.0, s + rng.normal(0, scen['noise_s']))
                dop = scen.get('dropout')
                ok = in_fov and not (dop and dop[0] <= t < dop[1])
                if ok:
                    pending.append((t + vision_latency, t, u, v, s))
                else:
                    dropped_frames += 1
        for j, (deliver_t, t_cam, u, v, s) in enumerate(list(pending)):
            if deliver_t <= t + 1e-9:
                q_c2w = ring.at(t_cam)
                R_c2w = plant.camera_pose()
                if q_c2w is None:
                    q_c2w = R_to_quat(R_c2w)
                if not gui.vision_update(u, v, s, FX, FY, q_c2w, t_cam):
                    rejected_frames += 1
                pending.pop(0)
            else:
                break

        # ---- plant pose ring + boresight az + fov margin
        q_c2w_now = R_to_quat(plant.camera_pose())
        ring.add(t, q_c2w_now)
        R_c2w = plant.camera_pose()
        bore = R_c2w[:, 2]
        az_bore = math.atan2(bore[1], bore[0])
        bore_el = math.asin(clamp(bore[2], -1, 1))
        el_off = abs(wrap_angle(lam_az_t * 0 + (lam_el_t - bore_el)))
        v_margin = clamp(1.0 - el_off / (0.65 * FOV_HALF_V), 0.0, 1.0)
        in_vfov = el_off < FOV_HALF_V

        # ---- guidance + plant step (a_world fed back one tick late — mirrors
        # the real system using the current IMU sample in the next predict)
        vc_own = float(plant.vel.dot(rel / max(rng_, 0.1)))
        omega_cmd, thrust, dbg = gui.compute_control(
            t, plant.R_b2n, prev_a_world, az_bore, v_margin, vc_own=vc_own)
        prev_a_world = plant.step(thrust, omega_cmd, dt)
        plant.step_gimbal(dt)

        # FOV violation accounting (after attitude update is minor; use pre-step)
        if gui.leso_az.initialized and not in_vfov:
            v_fov_viol += dt

        roll, pitch, _ = R_to_euler(plant.R_b2n)
        bank = abs(float(plant.R_b2n[2, 1]))
        if guidance_started or gui.leso_az.initialized:
            guidance_started = True
            log['t'].append(t)
            log['range'].append(rng_)
            log['lam_az_t'].append(lam_az_t)
            log['lam_el_t'].append(lam_el_t)
            log['lam_az_hat'].append(dbg.lam_az)
            log['lam_az_dot'].append(dbg.lam_az_dot)
            log['lam_el_dot'].append(dbg.lam_el_dot)
            log['d_az_hat'].append(dbg.d_az)
            log['d_az_true'].append(d_true_az)
            log['d_el_hat'].append(dbg.d_el)
            log['d_el_true'].append(0.0)
            log['eta_hat'].append(dbg.eta)
            log['eta_true'].append(max(vc_true, 0.0) / max(rng_, 1.0))
            log['fov_ok'].append(1.0 if in_vfov else 0.0)
            log['bank'].append(bank)
            log['vc_true'].append(vc_true)
            log['pitch'].append(math.degrees(pitch))
            log['roll'].append(math.degrees(roll))

        if intercepted_t is not None:
            break
        if verbose and i % (10 * CTRL_RATE) == 0:
            print(f"  t={t:5.1f} r={rng_:6.2f} lam_az={lam_az_t:+.3f} "
                  f"hat={dbg.lam_az:+.3f} lamdot={dbg.lam_az_dot:+.3f} "
                  f"d={dbg.d_az:+.2f} eta={dbg.eta:.2f} bank={math.degrees(bank):4.1f}")

    out = dict(scenario=name, backend=backend, seed=seed, wo=wo,
               min_range=min_range, min_range_t=min_range_t,
               min_range_miss=min_range_miss,
               intercepted=intercepted_t is not None,
               intercept_t=intercepted_t, dropped=dropped_frames,
               rejected=rejected_frames, fov_viol_s=v_fov_viol, log=log)
    return out


def summarize(res):
    log = res['log']
    n = len(log['t'])
    s = f"[{res['scenario']:>10s}|{res['backend']:4s}|wo{res['wo']:4.0f}|s{res['seed']}] " \
        f"miss={res['min_range']:6.2f}m hit={'Y' if res['intercepted'] else 'N'}"
    if res['intercepted']:
        s += f" t={res['intercept_t']:5.1f}s"
    if n > 50:
        arr = lambda k: np.asarray(log[k])
        lamdot = arr('lam_az_dot')
        s += f" |lamdot|p95={np.percentile(np.abs(lamdot), 95):.3f}"
        s += f" fov_viol={res['fov_viol_s']:.2f}s"
        s += f" drop={res['dropped']} rej={res['rejected']}"
    return s


def decoupling_test(wo=22.0, amp_deg=30.0, freq=0.5, T=12.0):
    """leso.md stage-1: static target 5 m ahead; command a pitch/roll shake;
    the decoupled lambda must stay flat (>=20 dB suppression of the parasitic
    rotation) while the raw pixel bearing swings wildly.

    Translation LOCKED and gimbal FROZEN (strict strapdown camera) so the only
    lambda motion is the parasitic rotation the decoupling must remove."""
    dt = 1.0 / CTRL_RATE
    plant = Plant([0, 0, 0])
    ring = CameraPoseRing()
    gui = LesoGuidance(GuidanceConfig(), LesoConfig(wo=wo))
    tgt = np.array([5.0, 0.0, 0.0])
    lam_raw, lam_dec = [], []
    for i in range(int(T / dt)):
        t = T0 + i * dt
        ring.add(t, R_to_quat(plant.camera_pose()))
        proj = plant.project(tgt, 1.5)
        if proj is not None:
            u, v, s, _ = proj
            q = ring.at(t)
            los = decoupled_los(q, pixel_ray_rdf(u, v, FX, FY))
            lam_dec.append(los.az)
            lam_raw.append(math.atan2(u / FX, 1.0))
            gui.vision_update(u, v, s, FX, FY, q, t)
        # inject attitude shake (rate amplitude = amp*2pi*f); translation frozen
        rate_amp = math.radians(amp_deg) * 2 * math.pi * freq
        omega_inj = np.array([rate_amp * math.cos(2 * math.pi * freq * t),
                              rate_amp * math.sin(2 * math.pi * freq * t), 0.0])
        plant.step(0.0, omega_inj, dt)     # throttle 0: attitude-only integration
        plant.pos = np.zeros(3)            # translation LOCKED (rig semantics)
        plant.vel = np.zeros(3)
        gui.compute_control(t, plant.R_b2n, np.zeros(3), 0.0, 1.0)
    lam_dec = np.array(lam_dec)
    lam_raw = np.array(lam_raw)
    sig_raw = np.std(lam_raw[20:])
    sig_dec = np.std(lam_dec[20:])
    lamdot = np.abs(gui.leso_az.lam_dot)
    db = 20 * math.log10(max(sig_raw, 1e-9) / max(sig_dec, 1e-9))
    return dict(db_suppression=db, sig_raw=sig_raw, sig_dec=sig_dec,
                final_lamdot=lamdot,
                passed=(db >= 20.0 and lamdot <= 0.05))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--scenario', default='all')
    ap.add_argument('--backend', default='both', choices=['leso', 'png', 'sft', 'both'])
    ap.add_argument('--seed', type=int, default=0)
    ap.add_argument('--seeds', type=int, default=1, help='run N seeds, report min/mean')
    ap.add_argument('--wo', type=float, default=15.0)
    ap.add_argument('--v-des', type=float, default=20.0)
    ap.add_argument('--latency', type=float, default=0.05)
    ap.add_argument('--verbose', action='store_true')
    args = ap.parse_args()

    print(f"fx={FX:.1f} fov_half_h={math.degrees(FOV_HALF_H):.1f} "
          f"fov_half_v={math.degrees(FOV_HALF_V):.1f}")
    dt = decoupling_test()
    print(f"DECOUPLING TEST: {dt['db_suppression']:.1f} dB suppression "
          f"(raw sigma {math.degrees(dt['sig_raw']):.2f} deg -> decoupled "
          f"{math.degrees(dt['sig_dec']):.3f} deg), final |lamdot|={dt['final_lamdot']:.4f} "
          f"=> {'PASS' if dt['passed'] else 'FAIL'}")

    names = list(SCENARIOS) if args.scenario == 'all' else [args.scenario]
    backends = ['leso', 'png'] if args.backend == 'both' else [args.backend]
    for name in names:
        for be in backends:
            results = [run_scenario(name, be, seed=args.seed + k, wo=args.wo,
                                    v_des=args.v_des, vision_latency=args.latency,
                                    verbose=args.verbose)
                       for k in range(max(1, args.seeds))]
            for r in results:
                print(summarize(r))


if __name__ == '__main__':
    main()
