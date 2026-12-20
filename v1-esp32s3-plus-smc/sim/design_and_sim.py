"""
LQR design + nonlinear simulation for two SMC-board demos:
  1) Rotary (Furuta) inverted pendulum, incl. energy-based swing-up
  2) Single-wheel (wide-drum) pitch balancer

Key idea: a stepper is a *kinematic* actuator. We don't command torque, we command
motion. So the control input u is an ACCELERATION:
    Furuta : u = arm angular acceleration      [rad/s^2]
    Drum   : u = wheel ground acceleration     [m/s^2]
Firmware integrates u -> speed -> step rate. As long as the motor has enough
torque to follow (no lost steps, which the AS5600L checks), the plant is a
pendulum on an accelerating pivot, and the motor/mass parameters drop out.

Run:  python3 design_and_sim.py      (writes PNG plots + prints C gains)
"""
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from scipy.linalg import solve_discrete_are
from scipy.signal import cont2discrete

G = 9.81
rng = np.random.default_rng(1)


def dlqr(A, B, Q, R, dt):
    Ad, Bd, *_ = cont2discrete((A, B, np.eye(4), np.zeros((4, 1))), dt)
    P = solve_discrete_are(Ad, Bd, Q, R)
    K = np.linalg.solve(R + Bd.T @ P @ Bd, Bd.T @ P @ Ad)
    eig = np.linalg.eigvals(Ad - Bd @ K)
    return K.ravel(), eig


def wrap(a):
    return (a + np.pi) % (2 * np.pi) - np.pi


# ---------------------------------------------------------------------------
# 1) FURUTA PENDULUM
# ---------------------------------------------------------------------------
# Parameters (edit to match your build)
F = dict(
    r=0.1455,      # motor axis -> pendulum beam centre [m] (cad/smc_parts.py)
    L=0.30,        # pendulum rod length [m] (uniform rod assumed)
    dt=0.002,      # control period [s] (500 Hz = SMC comms-task poll rate over CAN)
    u_max=300.0,   # arm accel limit [rad/s^2]  (torque budget, see README)
    w_max=35.0,    # arm speed limit [rad/s]    (~5.5 rev/s)
    b=0.47,        # pendulum pivot damping [1/s] (fitted from the real swing records)
)
F["Le"] = 0.19                     # printed beam + 3x M4 tip weights (rod alone: 2/3*L)
F["c"] = 0.75                     # m*l^2/J for uniform rod (centrifugal coupling)

# State x = [alpha, alpha_dot, theta, theta_dot], theta = 0 upright
A = np.array([[0, 1, 0, 0],
              [0, 0, 0, 0],
              [0, 0, 0, 1],
              [0, 0, G / F["Le"], 0]])
B = np.array([[0], [1], [0], [-F["r"] / F["Le"]]])
# Softer than the first design (R 1e-3): the real SMC command->motion delay is 40-60 ms
# with occasional spikes; these gains stay stable up to ~60 ms (see README).
Qf = np.diag([5.0, 0.5, 100.0, 2.0])
Rf = np.array([[3e-2]])
Kf, eigf = dlqr(A, B, Qf, Rf, F["dt"])


def pend_predictor(dt, Le, r):
    """Exact 2x2 discretisation of the linearised pendulum, input = arm accel."""
    A2 = np.array([[0, 1], [G / Le, 0]])
    B2 = np.array([[0], [-r / Le]])
    Phi, Gam, *_ = cont2discrete((A2, B2, np.eye(2), np.zeros((2, 1))), dt)
    return Phi, Gam.ravel()


def furuta_sim(K, T=6.0, theta0=0.0, swingup=False, delay=2, noise=True,
               push_t=None, cmd_arm=False, pred=0):
    """delay   : true actuation delay [samples]
    cmd_arm : controller uses its OWN commanded arm angle/speed (like the
              firmware, which integrates what it sent) instead of the true ones
    pred    : predictor horizon [samples]: the pendulum state is propagated
              this far ahead with the not-yet-effective commands (0 = off)"""
    p = F
    dt = p["dt"]
    n = int(T / dt)
    Phi, Gam = pend_predictor(dt, p["Le"], p["r"])
    ac, wc = 0.0, 0.0              # commanded arm angle / speed (firmware's view)
    u_sent = [0.0] * max(pred, 1)  # recent commands, oldest first
    # true state
    al, ald, th, thd = 0.0, 0.0, (np.pi - 0.02 if swingup else theta0), 0.0
    th_meas_prev = th
    thd_f = 0.0
    u_hist = [0.0] * (delay + 1)
    mode = "swing" if swingup else "lqr"
    log = np.zeros((n, 6))
    for k in range(n):
        t = k * dt
        # --- sensor (AS5600: 12-bit, small noise) ---
        q = 2 * np.pi / 4096
        th_m = th + (rng.normal(0, 0.0015) if noise else 0)
        th_m = np.round(th_m / q) * q
        # derivative + 1st-order LPF (~60 Hz), same as firmware
        raw_d = wrap(th_m - th_meas_prev) / dt
        th_meas_prev = th_m
        a_f = dt / (dt + 1 / (2 * np.pi * 60))
        thd_f += a_f * (raw_d - thd_f)
        th_w = wrap(th_m)

        # --- controller ---
        a_arm, w_arm = (ac, wc) if cmd_arm else (al, ald)
        th_c, thd_c = th_w, thd_f
        if pred and mode == "lqr":
            z = np.array([th_w, thd_f])
            for ui in u_sent[-pred:]:
                z = Phi @ z + Gam * ui
            th_c, thd_c = z
        if mode == "swing":
            # Same as firmware: Le 0.172 measured from the swing records, full pumping
            # accel while energy is short, pump only in the lower half of the swing.
            E = 0.5 * 0.172 * thd_f ** 2 + G * (np.cos(th_w) - 1)  # 0 at upright
            c = np.cos(th_w)
            gate = np.clip(-3 * c, 0, 1) if E > -2.5 else 1.0   # whole swing until ~45 deg from top
            u = 60.0 * np.clip(3 * (E - 2.5), -1, 1) * np.tanh(thd_f * c / 0.5) * gate
            if abs(thd_f) < 0.05 and abs(c + 1) < 0.01:
                u += 60.0                         # kick if hanging dead still
            u += -30.0 * a_arm - 8.0 * w_arm      # keep arm near centre
            u = np.clip(u, -60, 60)
            if abs(th_w) < np.radians(30):
                mode = "lqr"
        else:
            x = np.array([a_arm, w_arm, th_c, thd_c])
            u = float(-K @ x)
            if abs(th_w) > 0.8:      # fell over -> stop
                mode = "fallen"
        if mode == "fallen":
            u = np.clip(-w_arm / dt, -p["u_max"], p["u_max"])
        u = float(np.clip(u, -p["u_max"], p["u_max"]))
        # speed limit applied by integrator, as in firmware
        if (w_arm >= p["w_max"] and u > 0) or (w_arm <= -p["w_max"] and u < 0):
            u = 0.0
        wc += u * dt
        ac += wc * dt
        u_sent.append(u)
        u_sent = u_sent[-max(pred, 1):]
        u_hist.append(u)
        ua = u_hist.pop(0)          # actuation delay

        # --- plant (pendulum on accelerating pivot, + Furuta centrifugal term) ---
        dist = 0.0
        if push_t is not None and push_t <= t < push_t + 0.02:
            dist = 40.0  # rad/s^2 tap on the pendulum
        for _ in range(5):          # sub-steps
            h = dt / 5
            thdd = (G * np.sin(th) - p["r"] * ua * np.cos(th)) / p["Le"] \
                + p["c"] * ald ** 2 * np.sin(th) * np.cos(th) - p["b"] * thd + dist
            ald += ua * h
            al += ald * h
            thd += thdd * h
            th += thd * h
        log[k] = [t, al, wrap(th), u, ald, {"swing": 0, "lqr": 1, "fallen": 2}[mode]]
    return log


# ---------------------------------------------------------------------------
# 2) SINGLE-WHEEL DRUM BALANCER (pitch only)
# ---------------------------------------------------------------------------
D = dict(
    # Estimated for the printed "hub motor" body in cad/ (48 mm NEMA17 + SMC +
    # cradle + plates + 3S ~180 g battery on the top tray). Weigh/measure yours!
    R=0.0505,      # drum + TPU tire radius [m]
    l=0.077,       # axle -> body centre of mass [m]
    m=0.79,        # body mass (everything except the drum/tire) [kg]
    Jcm=0.0071,    # body inertia about its COM [kg m^2]
    dt=0.0025,     # 400 Hz (BNO085 report rate), below the SMC's 500 Hz command ceiling
    u_max=6.0,     # ground accel limit [m/s^2]
    v_max=1.5,     # ground speed limit [m/s]
)
D["Le"] = (D["Jcm"] + D["m"] * D["l"] ** 2) / (D["m"] * D["l"])

# State x = [x, x_dot, theta, theta_dot], theta = 0 upright, +theta = leaning forward (+x)
Ad = np.array([[0, 1, 0, 0],
               [0, 0, 0, 0],
               [0, 0, 0, 1],
               [0, 0, G / D["Le"], 0]])
Bd = np.array([[0], [1], [0], [-1 / D["Le"]]])
Qd = np.diag([4.0, 2.0, 300.0, 5.0])
Rd = np.array([[0.05]])
Kd, eigd = dlqr(Ad, Bd, Qd, Rd, D["dt"])


def drum_sim_fw(K, T=6.0, theta0=np.radians(5), delay=2, push_t=2.5, pred=0, imu_bias=0.0):
    """Firmware-faithful drum: the SMC executes the MOTOR (wheel-relative-to-body)
    speed w = v/R - tilt_rate, 'delay' samples late. The controller, like
    main_drum.cpp, uses its own commanded v and motor angle. pred = predictor
    horizon [samples] for tilt/tilt-rate (0 = off)."""
    p = D
    dt = p["dt"]
    n = int(T / dt)
    R, Le = p["R"], p["Le"]
    Phi, Gam = pend_predictor(dt, Le, 1.0)        # tilt model, input = ground accel
    th, thd, phi, phid = theta0, 0.0, 0.0, 0.0     # true tilt, motor angle/speed
    x_true = 0.0
    v, phic = 0.0, 0.0                             # controller: commanded v, motor angle
    w_hist = [0.0] * (delay + 1)
    u_sent = [0.0] * max(pred, 1)
    log = np.zeros((n, 5))
    for k in range(n):
        t = k * dt
        th_m = th + imu_bias + rng.normal(0, np.radians(0.1))
        thd_m = thd + rng.normal(0, np.radians(0.5))
        th_c, thd_c = th_m, thd_m
        if pred:
            z = np.array([th_m, thd_m])
            for ui in u_sent[-pred:]:
                z = Phi @ z + Gam * ui
            th_c, thd_c = z
        xs = np.array([R * (phic + th_c), v, th_c, thd_c])
        u = float(np.clip(-K @ xs, -p["u_max"], p["u_max"]))
        if (v >= p["v_max"] and u > 0) or (v <= -p["v_max"] and u < 0):
            u = 0.0
        v += u * dt
        w = v / R - thd_c                          # motor speed command
        phic += w * dt
        u_sent.append(u); u_sent = u_sent[-max(pred, 1):]
        w_hist.append(w)
        w_act = w_hist.pop(0)                      # what the SMC runs now
        dist = 25.0 if (push_t is not None and push_t <= t < push_t + 0.05) else 0.0
        for _ in range(5):
            h = dt / 5
            phidd = (w_act - phid) / dt            # stepper reaches the new speed within a sample
            # wheel rolls: x'' = R (phi'' + th''); body: Le th'' = g sin th - x'' cos th
            thdd = (G * np.sin(th) - R * phidd * np.cos(th) + Le * dist) / (Le + R * np.cos(th))
            phid += phidd * h
            phi += phid * h
            thd += thdd * h
            th += thd * h
            x_true += R * (phid + thd) * h
        if abs(th) > np.radians(60):
            log[k:] = [t, x_true, th, u, v]
            break
        log[k] = [t, x_true, th, u, v]
    return log


def drum_sim(K, T=6.0, theta0=np.radians(5), delay=2, push_t=2.5, imu_bias=0.0):
    # delay=2 samples = 5 ms: CAN frame + SMC comms poll (<=2 ms) + control drain (<=1 ms)
    p = D
    dt = p["dt"]
    n = int(T / dt)
    x, xd, th, thd = 0.0, 0.0, theta0, 0.0
    u_hist = [0.0] * (delay + 1)
    log = np.zeros((n, 7))
    for k in range(n):
        t = k * dt
        th_m = th + imu_bias + rng.normal(0, np.radians(0.1))   # BNO085 game RV
        thd_m = thd + rng.normal(0, np.radians(0.5))            # calibrated gyro
        xs = np.array([x, xd, th_m, thd_m])   # x, xd from step counter (exact)
        u = float(np.clip(-K @ xs, -p["u_max"], p["u_max"]))
        if (xd >= p["v_max"] and u > 0) or (xd <= -p["v_max"] and u < 0):
            u = 0.0
        if abs(th_m) > np.radians(35):
            u = np.clip(-xd / dt, -p["u_max"], p["u_max"])
        u_hist.append(u)
        ua = u_hist.pop(0)
        dist = 0.0
        if push_t is not None and push_t <= t < push_t + 0.05:
            dist = 25.0  # rad/s^2 shove on the body
        for _ in range(5):
            h = dt / 5
            thdd = (G * np.sin(th) - ua * np.cos(th)) / p["Le"] + dist
            xd += ua * h
            x += xd * h
            thd += thdd * h
            th += thd * h
        # motor (relative) speed the firmware must command, in rev/s
        motor_rps = (xd / p["R"] - thd) / (2 * np.pi)
        # motor torque estimate: wheel + whole-body inertial load (rough)
        torque = (0.9 * ua + p["m"] * p["l"] * thdd * 0) * p["R"] \
            + p["m"] * G * p["l"] * np.sin(th)
        log[k] = [t, x, th, u, xd, motor_rps, torque]
    return log


# ---------------------------------------------------------------------------
if __name__ == "__main__":
    np.set_printoptions(precision=3, suppress=True)
    print("=== FURUTA ===  Le=%.3f m" % F["Le"])
    print("K =", Kf, " |eig|max =", np.abs(eigf).max())
    print("=== DRUM ===  Le=%.3f m" % D["Le"])
    print("K =", Kd, " |eig|max =", np.abs(eigd).max())

    # Furuta: catch from 6 deg + tap
    lf = furuta_sim(Kf, T=5, theta0=np.radians(6), push_t=2.5)
    # Furuta: swing-up
    ls = furuta_sim(Kf, T=6, swingup=True)
    ok_catch = abs(lf[-250:, 2]).max() < np.radians(2)
    ok_swing = ls[-1, 5] == 1 and abs(ls[-250:, 2]).max() < np.radians(3)
    print("Furuta catch OK:", ok_catch, " max |u| = %.0f rad/s^2, max |arm| = %.0f deg"
          % (abs(lf[:, 3]).max(), np.degrees(abs(lf[:, 1]).max())))
    print("Furuta swing-up OK:", ok_swing, " captured at t=%.2fs, max |arm| = %.0f deg"
          % (ls[np.argmax(ls[:, 5] == 1), 0], np.degrees(abs(ls[:, 1]).max())))

    # Latency robustness: controller ESP32 -> CAN -> SMC adds ~2-5 ms
    for dl in (1, 2, 3, 4):
        a = furuta_sim(Kf, T=4, theta0=np.radians(6), delay=dl)
        b = drum_sim(Kd, T=4, delay=dl, push_t=None)
        print("  delay %d samples: Furuta(%.0f ms) %s | Drum(%.1f ms) %s" % (
            dl, dl * F["dt"] * 1e3, "OK" if abs(a[-250:, 2]).max() < 0.035 else "FAIL",
            dl * D["dt"] * 1e3, "OK" if abs(b[-200:, 2]).max() < 0.035 else "FAIL"))

    ld = drum_sim(Kd)
    ld_bias = drum_sim(Kd, imu_bias=np.radians(1.0), push_t=None)
    print("Drum OK:", abs(ld[-400:, 2]).max() < np.radians(2),
          " max |u| = %.1f m/s^2, max motor %.1f rev/s, peak torque %.2f Nm"
          % (abs(ld[:, 3]).max(), abs(ld[:, 5]).max(), abs(ld[:, 6]).max()))
    print("Drum with 1 deg IMU mount offset: settles %.0f cm away from start (why the trim matters)"
          % (ld_bias[-1, 1] * 100))

    # ---- plots (useful as B-roll / explainer graphics in the video) ----
    fig, ax = plt.subplots(3, 1, figsize=(9, 8), sharex=True)
    ax[0].plot(lf[:, 0], np.degrees(lf[:, 2])); ax[0].set_ylabel("pendulum θ [deg]")
    ax[1].plot(lf[:, 0], np.degrees(lf[:, 1])); ax[1].set_ylabel("arm α [deg]")
    ax[2].plot(lf[:, 0], lf[:, 3]); ax[2].set_ylabel("arm accel cmd [rad/s²]")
    ax[2].set_xlabel("time [s]")
    ax[0].set_title("Furuta pendulum: catch from 6° + tap at 2.5 s (LQR, 500 Hz via CAN)")
    for a in ax: a.grid(alpha=.3)
    fig.tight_layout(); fig.savefig("furuta_catch.png", dpi=120)

    fig, ax = plt.subplots(3, 1, figsize=(9, 8), sharex=True)
    ax[0].plot(ls[:, 0], np.degrees(ls[:, 2])); ax[0].set_ylabel("pendulum θ [deg]\n(0 = upright)")
    ax[1].plot(ls[:, 0], np.degrees(ls[:, 1])); ax[1].set_ylabel("arm α [deg]")
    ax[2].plot(ls[:, 0], ls[:, 5]); ax[2].set_ylabel("mode\n0=swing 1=LQR")
    ax[2].set_xlabel("time [s]")
    ax[0].set_title("Furuta pendulum: energy-based swing-up, then LQR catch")
    for a in ax: a.grid(alpha=.3)
    fig.tight_layout(); fig.savefig("furuta_swingup.png", dpi=120)

    fig, ax = plt.subplots(4, 1, figsize=(9, 10), sharex=True)
    ax[0].plot(ld[:, 0], np.degrees(ld[:, 2])); ax[0].set_ylabel("tilt θ [deg]")
    ax[1].plot(ld[:, 0], ld[:, 1] * 100); ax[1].set_ylabel("position [cm]")
    ax[2].plot(ld[:, 0], ld[:, 3]); ax[2].set_ylabel("accel cmd [m/s²]")
    ax[3].plot(ld[:, 0], ld[:, 5]); ax[3].set_ylabel("motor speed [rev/s]")
    ax[3].set_xlabel("time [s]")
    ax[0].set_title("Single-wheel drum balancer: start at 5°, shove at 2.5 s (LQR, 400 Hz)")
    for a in ax: a.grid(alpha=.3)
    fig.tight_layout(); fig.savefig("drum_balance.png", dpi=120)

    # ---- C snippet for firmware ----
    print("\n// paste into firmware/src/config.h if you change parameters")
    print("#define FURUTA_K {%.4ff, %.4ff, %.4ff, %.4ff}" % tuple(Kf))
    print("#define DRUM_K   {%.4ff, %.4ff, %.4ff, %.4ff}" % tuple(Kd))
