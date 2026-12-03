#!/usr/bin/env python3
"""Python reference of EtaSlopeEstimator (src/leso_guidance.h): the optical-expansion estimate of
the LESO backend. The C++ must reproduce it frame for frame; this file also prints the golden
tables of test/leso_eta_slope_test.cpp:

    python3 test/leso_eta_slope_reference.py            # GOLDEN (raw boxes), GOLDEN_FILTER (tracker-filtered),
                                                         # GOLDEN_GATE (the gate), GOLDEN_MARK (the tracker's mark)

Rule for rule (names as in the C++): a robust least-squares parabola of ln(sqrt(width * height))
over an eta-dependent window of frame stamps, evaluated at the newest frame it uses; the tracker's
box-size filter undone from the fitted slope; the newest frame gated against the last fit carried
to its stamp (level steps removed - closer in by moving the older frames to the new level, far out
by skipping the settling time and starting the fit over on the settled frames -, a box that
stopped growing let back in; the tracker's own re-initialisation mark starts the skip at once); the estimate
carried to "now" in closed form. Uses numpy for the fit only.
"""
import math
import sys

import numpy as np

FRAME = 1.0 / 30.0                  # kSizeFramePeriod: the tracker's frame period
K_CAPACITY = 160                    # frames in the ring
K_MIN_FRAMES = 5                    # a parabola is worth fitting from 5 points
K_REANCHOR = 4                      # gated frames in a row that make a level step
REANCHOR_HOLD = 0.3                  # s, no second level step within this of the last one
DEFAULT = dict(window_min=0.3, window_max=1.5, window_gain=0.4, reject_sigma=3.0, carry_max=0.5, eta_max=20.0,
               eta_start=0.15, size_tau=0.10, gate_frames=12, gate_min=0.03, gate_grow=1.0,
               gate_px=3.0, width_carry_cap=0.75, settle_time=0.4, settle_growth=0.15)
# the configuration the node runs (etaSlopeCfg of the node's leso.* defaults): the struct defaults
CHOSEN = {}


def undo(slope, u=0.0, tau=DEFAULT["size_tau"], hi=DEFAULT["eta_max"], frame=FRAME):
    """(expansion, size over filtered size) from the slope s of ln(size) at the newest frame, the
    tracker's box-size filter (time constant tau at frame period D) undone; see undoSizeFilter."""
    if tau <= 0.0:
        return min(max(slope, 0.0), hi), 1.0
    g = math.exp(-min(max(slope, -0.9 / tau), 60.0 / frame) * frame)          # e^{-s D}
    level = min(max(1.0 + (tau / frame) * (1.0 - g), 0.5), 1.0 + tau / frame)
    if slope <= 0.0:
        return min(max(slope, 0.0), hi), level
    k = level / (tau * g)
    b = max(k - u, 2.0 * math.sqrt(k * slope))
    return min(max(2.0 * k * slope / (b + math.sqrt(max(b * b - 4.0 * k * slope, 0.0))), 0.0), hi), level


def _median(v):
    s = sorted(v); n = len(s)
    return s[n // 2] if n % 2 == 1 else 0.5 * (s[n // 2 - 1] + s[n // 2])


class SlopeEta:
    """update() is the C++ update(width_px, height_px, t_stamp); eta(t, u) and width_at(t, u) the reads."""

    def __init__(self, **kw):
        self.p = dict(DEFAULT)
        self.p.update(kw)
        self.kw = kw
        self.CXX = False                 # True: read as the C++ does before the first fit (0.0, not nan)
        self.reset()

    def reset(self):
        self.ts = []; self.y = []; self.flag = []          # the ring, oldest first
        self.n_off = 0; self.off = [0.0] * K_REANCHOR; self.t_run = None; self.t_since = None
        self.predicted_run = self.y_run = 0.0; self.n_still = 0; self.stopped = False; self.t_reanchor = -1.0
        self.t_settle = None                                # frames before this are skipped (a level step far out)
        self.fresh = False                                 # a skip just ended: the first new fit waits for two more frames
        self.n_reinit = 0                                  # boxes the tracker marked as re-initialised whose settling time was skipped
        self.has_fit = False; self.t_meas = None           # t_meas: stamp of the newest frame of the last fit
        self.window = 0.0; self.sigma = 0.0; self.nfit = 0
        self.eta_meas = 0.0; self.slope = 0.0; self.coef = (0.0, 0.0, 0.0)   # y = a + b x + c x^2, x = (stamp - t_meas) / window
        self.t_latest = None; self.t_width = None; self.width_latest = 0.0; self.size_latest = 0.0
        self.n_gated = 0; self.n_reanchored = 0; self.n_released = 0

    def _predict(self, k):
        """(ln of the filtered size the last fit and the tracker's filter expect k frame periods after
        the fit if the tracker kept running, the same if it stalled and steps once now), or None"""
        p = self.p
        if k < 1 or k > p["gate_frames"]:
            return None
        e0, level = undo(self.slope, 0.0, p["size_tau"], p["eta_max"])
        if e0 <= 0.0 or e0 * k * FRAME >= 0.9:                 # a shrinking box, or faster than the model holds
            return None
        lr = FRAME / (p["size_tau"] + FRAME) if p["size_tau"] > 0.0 else 1.0
        m0 = math.exp(self.coef[0]); s0 = m0 * level
        m = m0
        for i in range(1, k + 1):
            m = m * (1.0 - lr) + lr * (s0 / (1.0 - e0 * i * FRAME))
        y_run = math.log(max(m, 1.0))
        y_stall = math.log(max(m0 * (1.0 - lr) + lr * s0 / (1.0 - e0 * k * FRAME), 1.0))
        return (y_run, y_stall) if (math.isfinite(y_run) and math.isfinite(y_stall)) else None

    def _unflag_run(self):
        """the frames of the current run of gated frames go back into the fits"""
        for i in range(len(self.ts)):
            if self.flag[i] and self.ts[i] >= self.t_run:
                self.flag[i] = False
        self.n_off = 0

    def push(self, sx, sy, ts, u=0.0, tracker_reinit=False):
        p = self.p
        if self.ts and ts < self.ts[-1]:
            return False
        if not (sx > 1.0 and sy > 1.0):                        # a degenerate box is no measurement
            return False
        size = math.sqrt(sx * sy)
        if not (math.isfinite(size) and math.isfinite(ts)):
            return False
        # the same measurement a moment later (a replayed frame within 4 ms): no new information
        if self.ts and ts - self.t_latest < 0.12 * FRAME:
            return False
        # A level step far out is the tracker re-initialising its box, which then settles for about settle_time:
        # the frames of that time are no measurement of the expansion and are not stored - the last fit is
        # carried -, and the first frame after them starts a new stretch (the gap rule below): the fit restarts
        # on the settled frames. The tracker says so itself (tracker_reinit), or the gate finds it (the re-anchor
        # below, after four gated frames). Only with a fit to carry, and only where the box grows less than
        # settle_growth over the settling time (closer in the frames are worth more than the stale fit).
        if tracker_reinit and self.has_fit and p["settle_time"] > 0.0 and \
                undo(self.slope, 0.0, p["size_tau"], p["eta_max"])[0] * p["settle_time"] <= p["settle_growth"]:
            span = max(p["settle_time"], 3.0 * FRAME)
            self.t_settle = max(self.t_settle, ts + span) if self.t_settle is not None else (ts + span)
            self.n_off = 0
            self.n_reinit += 1
        if self.t_settle is not None:
            if ts < self.t_settle:
                return True
            self.t_settle = None
            self.fresh = True
            self.stopped = False
            self.flag = [False] * len(self.ts)
        # a gap of three frames or more (a dropout, not a lost frame): what came before it is not
        # fitted together with what comes after
        if not self.ts or ts - self.t_latest >= 2.5 * FRAME:
            self.t_since = ts
        if len(self.ts) == K_CAPACITY:
            del self.ts[0]; del self.y[0]; del self.flag[0]
        self.ts.append(ts); self.y.append(math.log(size)); self.flag.append(False)
        self.t_latest = ts
        self.u = u
        # this frame's growth (ln size) and what the last fit grows the box by per frame: dy also
        # tells a box that stopped growing (the target is passed) from one that changed level
        dy = predicted = 0.0
        if self.has_fit and len(self.ts) >= 2:
            predicted = undo(self.slope, 0.0, p["size_tau"], p["eta_max"])[0] * FRAME
            dy = self.y[-1] - self.y[-2]                                 # this frame's growth, ln size
        slowing = self.has_fit and len(self.ts) >= 2 and ((predicted >= 0.02 and dy < 0.5 * predicted) or dy < -p["gate_min"])   # the window only
        gated = False
        if p["gate_frames"] > 0 and self.has_fit and not self.fresh:
            k = max(1, int(math.floor((ts - self.t_meas) / FRAME + 0.5)))
            pred = self._predict(k)
            if pred is not None:
                y_run, y_stall = pred
                offset = self.y[-1] - y_run
                e0 = undo(self.slope, 0.0, p["size_tau"], p["eta_max"])[0]
                # what a tracker that stalled meanwhile could explain: only where it can have stalled (fewer
                # frames delivered since the newest frame of the last fit than frame periods passed; a run of
                # gated frames is not a delivery gap). The fit's residual is not in the threshold.
                delivered = sum(1 for q in range(len(self.ts) - 2, -1, -1) if self.ts[q] > self.t_meas)
                stall = 1.1 * abs(y_stall - y_run) if delivered < k - 1 else 0.0
                threshold = max(max(p["gate_min"], max(p["gate_grow"] * e0 * FRAME, p["gate_px"] / size)), stall)
                if self.stopped:
                    # the box was found stopped (the target is passed): nothing is gated until a frame is
                    # consistent with the fit again
                    if abs(offset) <= threshold:
                        self.stopped = False
                elif abs(offset) > threshold:
                    self.flag[-1] = True
                    self.n_gated += 1
                    if self.n_off == 0:
                        self.t_run = ts                          # the run this frame starts or goes on
                        self.predicted_run = predicted
                        self.y_run = self.y[-1]
                        self.n_still = 0
                    self.off[self.n_off % K_REANCHOR] = offset
                    self.n_off += 1
                    # two gated frames in a row that do not grow and sit below the carried fit: the box stopped
                    # (the target is passed). Below the fit tells it from a kick inside the tracker's filter.
                    self.n_still = self.n_still + 1 if (offset < 0.0 and dy < max(0.25 * self.predicted_run, 0.003)) else 0
                    # in a row with the same offset, or growing on about as before the change: a
                    # level step (re-anchor); otherwise below the fit or of both signs: the box
                    # stopped growing or a transient passed (take the frames as they are);
                    # otherwise above the fit: hold, as the fit stands, up to 3 x K_REANCHOR - then as they are
                    if self.n_still >= 2:
                        self._unflag_run()
                        self.n_released += 1
                        self.stopped = True
                    elif self.n_off >= K_REANCHOR:
                        ordered = sorted(self.off)
                        med = 0.5 * (ordered[K_REANCHOR // 2 - 1] + ordered[K_REANCHOR // 2])
                        same_sign = ordered[0] > 0.0 or ordered[-1] < 0.0
                        agree = ordered[-1] - ordered[0] <= max(0.4 * abs(med), 0.02)
                        grown_per_frame = (self.y[-1] - self.y_run) / (K_REANCHOR - 1)
                        grows_as_before = 0.25 * self.predicted_run <= grown_per_frame <= 1.75 * self.predicted_run + 0.02
                        # not within REANCHOR_HOLD of the last one: for ~0.3 s after a re-initialisation the tracker's
                        # filter builds its lag up again, and those frames below the fit would pass for a second step
                        step_removed = same_sign and (agree or grows_as_before) and ts - self.t_reanchor >= REANCHOR_HOLD
                        if step_removed and p["settle_time"] > 0.0 and \
                                undo(self.slope, 0.0, p["size_tau"], p["eta_max"])[0] * p["settle_time"] <= p["settle_growth"]:
                            # far out: the box is still settling on its new level - the frames of the settling
                            # time are skipped (above), the last fit is carried, the fit restarts on the settled
                            # frames alone; the frames of the run stay out
                            self.t_reanchor = ts
                            # (a decision that came late leaves at least three frame periods after the last stored frame)
                            self.t_settle = max(self.t_run + p["settle_time"], ts + 3.0 * FRAME)
                            self.n_off = 0
                            self.n_reanchored += 1
                        elif step_removed:
                            self.t_reanchor = ts
                            for i in range(len(self.y)):
                                if self.flag[i]:
                                    if self.ts[i] >= self.t_run:
                                        self.flag[i] = False
                                else:
                                    self.y[i] += med
                            self.n_off = 0
                            self.n_reanchored += 1
                        elif not (med > 0.0 and same_sign) or self.n_off >= 3 * K_REANCHOR:
                            self._unflag_run()
                            self.n_released += 1
                else:
                    self.n_off = 0
                gated = True
        if not gated:
            self.n_off = 0
            # nothing to predict from (the last fit is older than the horizon): the flags would only
            # keep the fit from resuming
            if self.has_fit and p["gate_frames"] > 0 and ts - self.t_meas > p["gate_frames"] * FRAME:
                self.flag = [False] * len(self.ts)
        if not self.flag[-1]:                                   # the width held for b0
            level = undo(self.slope, 0.0, p["size_tau"], p["eta_max"])[1] if self.has_fit else 1.0
            self.width_latest = max(sx, 1.0) * level
            self.t_width = ts
        while len(self.ts) > 1 and self.ts[0] < ts - p["window_max"] - 0.2:
            del self.ts[0]; del self.y[0]; del self.flag[0]
        span_all = ts - self.ts[0]
        if span_all < p["window_min"]:
            return True                                          # start-up: no full short window yet
        # long when eta is small and short when it is large; kept as it was when the box does not grow
        if not self.has_fit or self.fresh:
            window = min(max(p["window_gain"] / p["eta_start"], p["window_min"]), p["window_max"])
        elif self.slope > 0.0 and not slowing:
            window = min(max(p["window_gain"] / max(self.eta_meas, 0.02), p["window_min"]), p["window_max"])
        else:
            window = self.window                              # the box does not grow, or slows down: as it was
        window = min(window, span_all)
        oldest = max(ts - window, self.t_since)
        # without the gated frames; fewer than a fit needs: no fit, the last one stands and is carried
        idx = [i for i in range(len(self.ts) - 1, -1, -1) if self.ts[i] >= oldest and not self.flag[i]]
        # after a skip the first fit waits for two more frames: the robust pass needs seven to reject a bad frame,
        # and until the fit is made the gate is blind (the last fit is older than its horizon)
        if len(idx) < K_MIN_FRAMES + (2 if self.fresh else 0):
            return True
        t_ref = self.ts[idx[0]]                                  # idx is newest first; evaluated at its newest frame
        d = np.array([self.ts[i] for i in idx]) - t_ref
        x = np.array([self.y[i] for i in idx])

        def fit(d, x):
            xx = d / window
            with np.errstate(all="ignore"):
                c, b, a = np.polyfit(xx, x, 2)                 # highest power first
            if not (np.isfinite(a) and np.isfinite(b) and np.isfinite(c)):
                return None
            return float(a), float(b), float(c)

        f = fit(d, x)
        if f is None:
            return True
        a, b, c = f
        in_fit = True                                                   # is the newest frame kept by the robust pass?
        if p["reject_sigma"] > 0.0 and len(idx) >= K_MIN_FRAMES + 2:
            r = x - (a + b * d / window + c * (d / window) ** 2)
            med = _median(r); mad = _median([abs(v - med) for v in r])
            threshold = max(p["reject_sigma"] * 1.4826 * mad, 0.004)
            keep = [q for q in range(len(idx)) if abs(r[q]) <= threshold]
            if K_MIN_FRAMES <= len(keep) < len(idx):
                d, x = d[keep], x[keep]
                in_fit = keep[0] == 0
                f = fit(d, x)
                if f is None:
                    return True
                a, b, c = f
        xx = d / window
        r = x - (a + b * xx + c * xx * xx)
        self.sigma = float(np.sqrt(np.mean(r * r))) if len(d) > 3 else 0.0
        self.slope = b / window                                    # what the filtered size does
        self.eta_meas, level = undo(self.slope, 0.0, p["size_tau"], p["eta_max"])
        if idx[0] == len(self.ts) - 1 and in_fit:                   # this frame is in the fit: its width is held
            self.width_latest = max(sx, 1.0) * level
        self.window = window; self.nfit = len(d); self.coef = (a, b, c)
        self.t_meas = t_ref
        self.has_fit = True
        self.fresh = False
        return True

    def eta(self, t, u=None):
        """expansion at time t: the fitted value carried over dt = t - t_fit (at most carry_max)
        with d eta / dt = eta^2 + u eta"""
        if not self.has_fit:
            return 0.0 if self.CXX else np.nan
        p = self.p
        dt = min(max(t - self.t_meas, 0.0), p["carry_max"])
        uu = self.u if u is None else u
        uu = uu if (np.isfinite(uu) and abs(uu) > 1e-9) else 0.0
        e0 = undo(self.slope, uu, p["size_tau"], p["eta_max"])[0]
        if uu != 0.0:
            ud = min(max(uu * dt, -30.0), 30.0); g = math.exp(ud)
            den = 1.0 - e0 * (g - 1.0) / uu
            if den <= 0.1:
                return p["eta_max"]
            return min(e0 * g / den, p["eta_max"])
        if e0 * dt >= 0.9:
            return p["eta_max"]
        return min(e0 / (1.0 - e0 * dt), p["eta_max"])

    def width_at(self, t, u=0.0):
        """the newest ungated width (the size filter undone) grown on to time t, by at most 4x"""
        if not self.ts:
            return 0.0
        p = self.p
        # grown from the frame whose width is held; while newer frames are gated (not held) only
        # over the latency since the newest of them
        dt = min(max(min(t - self.t_width, (t - self.t_latest) + 0.10), 0.0), p["carry_max"])
        if not self.has_fit:
            return self.width_latest
        uu = u if (np.isfinite(u) and abs(u) > 1e-9) else 0.0
        e0 = undo(self.slope, uu, p["size_tau"], p["eta_max"])[0]
        return self.width_latest / max(1.0 - e0 * dt, 1.0 - p["width_carry_cap"])


# --------------------------------------------------------------------------------------------------
# The sequences of the golden tests
# --------------------------------------------------------------------------------------------------
FX = 1057.0613149
W = 1.3


def lcg(k):
    return ((1103515245 * k + 12345) % 2147483648) / 2147483648.0 - 0.5


def raw_sequence(spike=True, gap=True):
    """30 Hz, R = 70 - 10 tau - 1.5 tau^2, 3 % noise on width and height, a +40 % box on frame 60,
    frames 80..86 missing: (frame, stamp, width, height, R)"""
    out = []
    for k in range(140):
        if gap and 80 <= k <= 86:
            continue
        tau = k / 30.0; t = 20.0 + k / 30.0
        R = 70.0 - 10.0 * tau - 1.5 * tau * tau
        w = math.floor(W * FX / R * (1.0 + 0.03 * lcg(k + 1)) * 1000.0 + 0.5) / 1000.0
        h = math.floor(1.35 * W * FX / R * (1.0 + 0.03 * lcg(k + 17)) * 1000.0 + 0.5) / 1000.0
        if spike and k == 60:
            w = math.floor(w * 1.4 * 1000.0 + 0.5) / 1000.0
            h = math.floor(h * 1.4 * 1000.0 + 0.5) / 1000.0
        out.append((k, t, w, h, R))
    return out


def filtered_sequence(lr=0.25):
    """The same approach without noise, its exact sizes through the tracker's size filter
    (nanotrack: size <- size (1 - lr) + regressed lr): (frame, stamp, width, height, R, true eta)"""
    out = []; wf = hf = None
    for k in range(140):
        tau = k / 30.0; t = 20.0 + k / 30.0
        R = 70.0 - 10.0 * tau - 1.5 * tau * tau
        w, h = W * FX / R, 1.35 * W * FX / R
        if wf is None:
            wf, hf = w, h
        else:
            wf, hf = wf * (1.0 - lr) + w * lr, hf * (1.0 - lr) + h * lr
        out.append((k, t, wf, hf, R, (10.0 + 3.0 * tau) / R))
    return out


def tables():
    raw = raw_sequence()
    e = SlopeEta(size_tau=0.0, gate_frames=0)                  # the raw sequence is not the tracker's filtered size
    raw_rows = []
    for k, t, w, h, R in raw:
        e.push(w, h, t, 0.0)
        if k in (4, 8, 9, 10, 30, 59, 60, 61, 62, 63, 79, 87, 88, 89, 95, 110, 120, 124):
            width = e.width_at(t + 0.09) if e.has_fit else max(w, 1.0)
            # as the C++ struct Golden: frame, stamp, eta, window, residual, eta(t+.09,u=.3), eta(t+.09,u=0),
            # eta(t+.6,u=.3), width at t+.09, R, frames in the fit
            raw_rows.append((k, t, e.eta_meas, e.window, e.sigma, e.eta(t + 0.09, 0.3), e.eta(t + 0.09, 0.0),
                             e.eta(t + 0.6, 0.3), width, R, e.nfit))
    print("    // Output of: python3 test/leso_eta_slope_reference.py   (the reference, size_tau = 0, on referenceSequence())")
    print("    const Golden GOLDEN[] = {")
    for r in raw_rows:
        # before the first fit the reference reads nan where the C++ reads 0.0: print 0.0 (those cells are not compared)
        cells = ", ".join("0.0000000000" if (isinstance(v, float) and v != v) else ("%.6f" % v if isinstance(v, float) and v > 1000.0 else ("%.10f" % v if isinstance(v, float) else str(v))) for v in r)
        print("        {%s}," % cells)
    print("    };")
    e = SlopeEta()
    rows = []
    for k, t, w, h, R, eta_true in filtered_sequence():
        e.push(w, h, t, 0.0)
        if k in (9, 10, 30, 60, 79, 100, 110, 120, 124):
            rows.append((k, e.nfit, t, e.eta_meas, e.window, e.eta(t + 0.09, 0.3), e.eta(t + 0.09, 0.0), e.width_at(t + 0.09), R, eta_true))
    print()
    print("    // Output of: python3 test/leso_eta_slope_reference.py   (the reference with its defaults on filtered_sequence())")
    print("    //   frame, frames in the fit, stamp, eta at the newest frame, window, eta(t+.09,u=.3), eta(t+.09,u=0),")
    print("    //   width at t+.09, R at the stamp, true eta at the stamp")
    print("    const GoldenFilter GOLDEN_FILTER[] = {")
    for r in rows:
        print("        {%s}," % ", ".join("%.10f" % v if isinstance(v, float) else str(v) for v in r))
    print("    };")


def gate_table():
    """GOLDEN_GATE of the C++ test: the raw sequence with the gate on (size_tau = 0). frame, frames in the
    fit, eta at the newest frame, window, frames gated so far, width at t + .09"""
    e = SlopeEta(size_tau=0.0)
    rows = []
    for k, t, w, h, R in raw_sequence():
        e.push(w, h, t, 0.0)
        if k in (59, 60, 61, 62, 63, 79, 87, 88):
            rows.append((k, e.nfit, e.eta_meas, e.window, e.n_gated, e.width_at(t + 0.09)))
    print()
    print("    // Output of: python3 test/leso_eta_slope_reference.py   (the reference with the gate on, size_tau = 0,")
    print("    //   on referenceSequence(): the +40 % box of frame 60 is gated)")
    print("    //   frame, frames in the fit, eta at the newest frame, window, frames gated so far, width at t + .09")
    print("    const GoldenGate GOLDEN_GATE[] = {")
    for r in rows:
        print("        {%s}," % ", ".join("%.10f" % v if isinstance(v, float) else str(v) for v in r))
    print("    };")


def mark_sequence(step=1.08, at=30):
    """The raw sequence without the spike and without the gap, the tracker re-initialising its box on frame `at`:
    the published size x `step` from there on (a step the gate alone does not catch: 3 px of a 23-px box is 13 %),
    that frame marked: (frame, stamp, width, height, R)"""
    out = []
    for k in range(140):
        tau = k / 30.0; t = 20.0 + k / 30.0
        R = 70.0 - 10.0 * tau - 1.5 * tau * tau
        w = math.floor(W * FX / R * (1.0 + 0.03 * lcg(k + 1)) * 1000.0 + 0.5) / 1000.0
        h = math.floor(1.35 * W * FX / R * (1.0 + 0.03 * lcg(k + 17)) * 1000.0 + 0.5) / 1000.0
        if k >= at:
            w = math.floor(w * step * 1000.0 + 0.5) / 1000.0
            h = math.floor(h * step * 1000.0 + 0.5) / 1000.0
        out.append((k, t, w, h, R))
    return out


def mark_table():
    """GOLDEN_MARK of the C++ test: mark_sequence() through the reference with the gate on (size_tau = 0), frame 30
    marked. frame, frames in the fit, eta at the newest frame, window, frames gated so far, level steps removed so
    far, marked boxes skipped so far, width at t + .09"""
    e = SlopeEta(size_tau=0.0)
    rows = []
    for k, t, w, h, R in mark_sequence():
        e.push(w, h, t, 0.0, tracker_reinit=(k == 30))
        if k in (29, 30, 31, 35, 40, 41, 42, 43, 47, 48, 49, 55, 60, 79):
            rows.append((k, e.nfit, e.eta_meas, e.window, e.n_gated, e.n_reanchored, e.n_reinit, e.width_at(t + 0.09)))
    print()
    print("    // Output of: python3 test/leso_eta_slope_reference.py   (the reference with the gate on, size_tau = 0,")
    print("    //   on mark_sequence(): the tracker re-initialises its box on frame 30, +8 % from there, and marks that frame)")
    print("    //   frame, frames in the fit, eta at the newest frame, window, frames gated so far, level steps removed so far,")
    print("    //   marked boxes skipped so far, width at t + .09")
    print("    const GoldenMark GOLDEN_MARK[] = {")
    for r in rows:
        print("        {%s}," % ", ".join("%.10f" % v if isinstance(v, float) else str(v) for v in r))
    print("    };")


if __name__ == "__main__":
    tables()
    gate_table()
    mark_table()
