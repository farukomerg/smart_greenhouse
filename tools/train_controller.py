#!/usr/bin/env python3
"""Train the small on-board decision network (fan speed, fan time, pump time).

    pip install numpy
    python train_controller.py

1. A simple physical greenhouse model is randomised thousands of times.
2. For every random situation all sensible fan/pump actions are simulated and the
   cheapest one (comfort + electricity + water) becomes the training label.
3. A 467-parameter neural network learns to copy those decisions and is written
   to SmartGreenhouse/controller_model.h for the ESP32.

The training data is SIMULATED. Adjust GREENHOUSE below once you have measured
how fast your own greenhouse warms up, dries out and reacts to the pump.
"""
from pathlib import Path
import numpy as np

rng = np.random.default_rng(42)
OUT = Path(__file__).resolve().parent.parent / "SmartGreenhouse" / "controller_model.h"

STEP_MIN = 5            # one decision every 5 minutes
PUMP_MAX_S = 8.0        # longest single watering
GREENHOUSE = dict(      # (min, max) of every randomised property
    leak=(0.015, 0.035),   # heat/moisture exchange with the fan off, 1/min
    fan=(0.10, 0.25),      # extra exchange at full fan speed, 1/min
    sun=(0.15, 0.40),      # solar heating at noon, degC/min
    evap=(0.10, 0.35),     # moisture given off by soil and leaves, g/m3/min
    dry=(0.006, 0.016),    # soil drying, %/min in daytime
    pump=(1.0, 2.5),       # soil moisture gained per second of pumping, %/s
)
# network inputs: scale = value that maps to 1.0
SCALE = np.array([10, 50, 20, 20, 50, 5, 20, 10], float)
SHIFT = np.array([0, 50, 1013, 0, 50, 0, 0, 0], float)
NAMES = ["temperature - target", "humidity %", "pressure hPa", "soil - target",
         "water level %", "temperature change next 1 h", "humidity change next 1 h", "soil change next 4 h"]


def sat(T):                                         # water vapour at 100 % RH, g/m3
    return 216.7 * 6.112 * np.exp(17.62 * T / (243.12 + T)) / (273.15 + T)


def new_greenhouses(n):
    g = {k: rng.uniform(*v, n) for k, v in GREENHOUSE.items()}
    g.update(rhout=rng.uniform(.35, .75, n), cloud=rng.uniform(0, 1, n), tset=rng.uniform(18, 28, n), sset=rng.uniform(35, 70, n))
    # The outside air is cooler than the target, so that ventilating helps.
    g.update(tamp=rng.uniform(1, 4, n)); g.update(tmean=g["tset"] - g["tamp"] - rng.uniform(0, 8, n))
    return g


def step(g, s, hour, flow, dt=1.0):                 # advance one minute
    T, AH, S = s
    sun = np.maximum(0, np.sin(2 * np.pi * (hour - 6) / 24)) * (1 - .7 * g["cloud"])
    Tout = g["tmean"] + g["tamp"] * np.sin(2 * np.pi * (hour - 9) / 24)
    ex = g["leak"] + g["fan"] * flow
    rh = np.clip(AH / sat(T), 0, 1)
    T2 = T + dt * (ex * (Tout - T) + g["sun"] * sun)
    AH2 = AH + dt * (g["evap"] * (.25 + sun) * np.clip(S, 0, 60) / 60 * (1 - rh) - ex * (AH - g["rhout"] * sat(Tout)))
    return T2, np.minimum(AH2, sat(T2)), np.maximum(0, S - dt * g["dry"] * (.2 + sun) * np.clip(T / 25, .3, 2))


def climate_cost(T, rh, tset):
    p = lambda x: np.maximum(0, x) ** 2
    return p((T - tset - 1.5) / 2) + p((tset - 3 - T) / 2) + p((rh - 80) / 8) + .5 * p((40 - rh) / 12)


def features(g, T, rh, P, S, W, dT, dRH, dS):
    x = np.stack([T - g["tset"], rh, P, S - g["sset"], W, dT, dRH, dS], 1)
    return np.clip((x - SHIFT) / SCALE, -2, 2)


def make_data(n):
    g = new_greenhouses(n)
    hour = rng.uniform(0, 24, n)
    T = g["tset"] + rng.normal(0, 5, n)
    rh = rng.uniform(25, 99, n)
    S = np.clip(g["sset"] + rng.normal(0, 10, n), 2, 98)
    W = rng.uniform(5, 100, n)
    P = 1021 - 16 * g["cloud"] + rng.normal(0, 4, n)
    start = (T, rh / 100 * sat(T), S)

    def roll(flow, minutes):
        s, c = start, 0
        for m in range(minutes):
            s = step(g, s, hour + m / 60, flow)
            c = c + climate_cost(s[0], 100 * s[1] / sat(s[0]), g["tset"])
        return s, c / minutes

    free, _ = roll(0.0, 60)
    dT = free[0] - T + rng.normal(0, .7, n)          # the forecaster is not perfect either
    dRH = 100 * free[1] / sat(free[0]) - rh + rng.normal(0, 3, n)
    best, yf = np.full(n, 1e9), np.zeros((n, 2))
    for speed in [0, .4, .5, .6, .7, .8, .9, 1.0]:
        for dur in ([0] if speed == 0 else [.25, .5, .75, 1.0]):
            c = roll(speed * dur, 30)[1] + .15 * dur * speed ** 3 + .02 * dur
            m = c < best
            best[m], yf[m] = c[m], (speed, dur)
    s, c4 = start, 0
    drop = []
    for m in range(240):
        s = step(g, s, hour + m / 60, 0.2)
        drop.append(s[2] - S)
    dS = drop[-1] + rng.normal(0, .8, n)
    best, yp = np.full(n, 1e9), np.zeros(n)
    for sec in np.arange(0, PUMP_MAX_S + .1, .5):
        lvl = S + g["pump"] * sec + np.array(drop)[::20] - g["sset"]
        c = (np.maximum(0, -lvl / 4) ** 2 + np.maximum(0, (lvl - 4) / 3) ** 2).mean(0)
        c = c + sec * (.03 + .25 * np.maximum(0, (25 - W) / 25)) + .1 * (sec > 0)
        m = c < best
        best[m], yp[m] = c[m], sec / PUMP_MAX_S
    return features(g, T, rh, P, S, W, dT, dRH, dS), np.column_stack([yf, yp])


def forward(p, X):
    a = np.tanh(X @ p[0] + p[1]); b = np.tanh(a @ p[2] + p[3])
    return a, b, 1 / (1 + np.exp(-(b @ p[4] + p[5])))


def train(X, Y, epochs=60, bs=256, lr=4e-3):
    dims = [(8, 16), (16, 16), (16, 3)]
    p = [q for i, o in dims for q in (rng.normal(0, 1 / np.sqrt(i), (i, o)), np.zeros(o))]
    m, v, t = [np.zeros_like(q) for q in p], [np.zeros_like(q) for q in p], 0
    for ep in range(epochs):
        idx = rng.permutation(len(X)); rate = lr * .5 * (1 + np.cos(np.pi * ep / epochs))
        for k in range(0, len(X) - bs + 1, bs):
            x, y = X[idx[k:k + bs]], Y[idx[k:k + bs]]
            a, b, o = forward(p, x)
            e = (o - y) / bs                                   # cross-entropy gradient
            eb = e @ p[4].T * (1 - b * b); ea = eb @ p[2].T * (1 - a * a)
            t += 1
            for i, gr in enumerate([x.T @ ea, ea.sum(0), a.T @ eb, eb.sum(0), b.T @ e, e.sum(0)]):
                m[i] = .9 * m[i] + .1 * gr; v[i] = .999 * v[i] + .001 * gr * gr
                p[i] = p[i] - rate * (m[i] / (1 - .9 ** t)) / (np.sqrt(v[i] / (1 - .999 ** t)) + 1e-8)
    return p


def decode(o, cold=False):                                       # same rules as the ESP32 firmware
    speed, dur, pump = o[:, 0].copy(), o[:, 1].copy(), o[:, 2] * PUMP_MAX_S
    off = (speed * dur < .08) | cold                 # cold = more than 3 C below target and not humid
    speed = np.where(off, 0, np.maximum(speed, .4)); dur = np.where(off, 0, np.maximum(dur, .1))
    return speed, dur, np.where(pump < 1, 0, pump)


def closed_loop(policy, n=300, days=7, seed=7):
    """Run whole greenhouses for a week and compare control strategies."""
    global rng
    keep, rng = rng, np.random.default_rng(seed)
    g = new_greenhouses(n)
    s = (g["tset"].copy(), .6 * sat(g["tset"]), g["sset"].copy())
    W, P = np.full(n, 80.), 1021 - 16 * g["cloud"]
    hist, ok, energy, water, wait, hot, humid = [], [], 0, 0, np.zeros(n), [], []
    for k in range(days * 24 * 60 // STEP_MIN):
        hour = k * STEP_MIN / 60
        T, S = s[0] + rng.normal(0, .3, n), s[2] + rng.normal(0, .5, n)
        rh = np.clip(100 * s[1] / sat(s[0]) + rng.normal(0, 2, n), 0, 100)
        hist.append((T, rh, S))
        if policy == "threshold":
            flow = np.where((T > g["tset"] + 1.5) | (rh > 80), 1., 0.)
            speed, dur, pump = flow, flow, np.where(S < g["sset"] - 4, 5., 0.)
        else:
            q = [np.mean([h[i] for h in hist[-3:]], 0) for i in range(3)]
            old = [np.mean([h[i] for h in hist[-9:-6]], 0) if len(hist) > 9 else q[i] for i in range(3)]
            slope = [(q[i] - old[i]) / 30 for i in range(3)]    # trend fallback, per minute
            x = features(g, T, rh, P, S, W, np.clip(slope[0] * 60, -5, 5), np.clip(slope[1] * 60, -20, 20),
                         np.clip(slope[2] * 240, -10, 2))
            speed, dur, pump = decode(forward(policy, x)[2], (T < g["tset"] - 3) & (rh < 85))
        pump = np.where(wait > 0, 0, pump); wait = np.where(pump > 0, 2, np.maximum(0, wait - 1))
        s = (s[0], s[1], np.minimum(100, s[2] + g["pump"] * pump))
        energy, water = energy + dur * speed ** 3, water + pump
        for m in range(STEP_MIN):
            s = step(g, s, hour + m / 60, speed * dur)
        if k > 288:
            ok.append(np.abs(s[2] - g["sset"]) < 6); hot.append(np.maximum(0, s[0] - g["tset"] - 2)); humid.append(s[1] / sat(s[0]) > .85)
    rng = keep
    return dict(soil_in_band=100 * np.mean(ok), avg_overheat_C=np.mean(hot), humid=100 * np.mean(humid),
                fan_energy=np.mean(energy) / days, pump_s_per_day=np.mean(water) / days)


def export(p, X):
    f = lambda a: "{" + ",".join("%.6gf" % v if "." in "%.6g" % v or "e" in "%.6g" % v else "%.1ff" % v for v in np.ravel(a)) + "}"
    t = forward(p, X[:4])[2]
    OUT.write_text(f"""// Generated by tools/train_controller.py - do not edit.
// Decision network: 8 inputs -> 16 -> 16 -> 3 outputs, {sum(q.size for q in p)} parameters.
// Trained on a simulated greenhouse.
// Inputs : {", ".join(NAMES)}
// Outputs: fan speed 0..1, fan on-time 0..1 of the {STEP_MIN} min window, pump 0..1 of {PUMP_MAX_S:g} s
#pragma once
#include <math.h>
#define CTRL_STEP_MIN {STEP_MIN}
#define CTRL_PUMP_MAX_S {PUMP_MAX_S:.1f}f

static const float CTRL_SHIFT[8] = {f(SHIFT)};
static const float CTRL_SCALE[8] = {f(SCALE)};
static const float CTRL_W1[128] = {f(p[0].T)};
static const float CTRL_B1[16] = {f(p[1])};
static const float CTRL_W2[256] = {f(p[2].T)};
static const float CTRL_B2[16] = {f(p[3])};
static const float CTRL_W3[48] = {f(p[4].T)};
static const float CTRL_B3[3] = {f(p[5])};
// self-test: scaled inputs and the outputs Python computed for them
static const float CTRL_TEST_X[32] = {f(X[:4])};
static const float CTRL_TEST_Y[12] = {f(t)};

inline void ctrlDense(const float* w, const float* b, const float* x, int in, int out, float* y) {{
  for (int o = 0; o < out; o++) {{
    float s = b[o];
    for (int i = 0; i < in; i++) s += *w++ * x[i];
    y[o] = s;
  }}
}}

inline void ctrlRunScaled(const float x[8], float y[3]) {{
  float a[16], b[16];
  ctrlDense(CTRL_W1, CTRL_B1, x, 8, 16, a);
  for (float& v : a) v = tanhf(v);
  ctrlDense(CTRL_W2, CTRL_B2, a, 16, 16, b);
  for (float& v : b) v = tanhf(v);
  ctrlDense(CTRL_W3, CTRL_B3, b, 16, 3, y);
  for (int i = 0; i < 3; i++) y[i] = 1.0f / (1.0f + expf(-y[i]));
}}

inline void ctrlRun(const float raw[8], float y[3]) {{
  float x[8];
  for (int i = 0; i < 8; i++) {{
    x[i] = (raw[i] - CTRL_SHIFT[i]) / CTRL_SCALE[i];
    if (x[i] > 2) x[i] = 2;
    if (x[i] < -2) x[i] = -2;
  }}
  ctrlRunScaled(x, y);
}}

inline bool ctrlSelfTest() {{
  float y[3];
  for (int k = 0; k < 4; k++) {{
    ctrlRunScaled(CTRL_TEST_X + 8 * k, y);
    for (int i = 0; i < 3; i++) if (fabsf(y[i] - CTRL_TEST_Y[3 * k + i]) > 1e-3f) return false;
  }}
  return true;
}}
""", encoding="utf-8")


if __name__ == "__main__":
    print("Simulating training data ...")
    X, Y = make_data(40000)
    Xt, Yt = make_data(5000)
    print("Training ...")
    net = train(X, Y)
    err = np.abs(forward(net, Xt)[2] - Yt).mean(0)
    print("Mean error on new situations: fan speed %.0f %%, fan time %.0f %%, pump %.2f s" % (100 * err[0], 100 * err[1], err[2] * PUMP_MAX_S))
    export(net, Xt)
    print("Saved", OUT)
    for name, pol in (("simple thresholds", "threshold"), ("neural network", net)):
        r = closed_loop(pol)
        print("%-18s soil within 6%% of target %.0f %% of the time | overheating %.2f C | above 85 %% humidity %.0f %% of the time | fan energy %.1f | pump %.1f s/day" %
              (name, r["soil_in_band"], r["avg_overheat_C"], r["humid"], r["fan_energy"], r["pump_s_per_day"]))
