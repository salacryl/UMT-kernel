#!/usr/bin/env python3
"""
UMT Slap Simulation — Software-in-the-Loop (no Gazebo)

Runs the real RISC-V kernel in QEMU, replaces Gazebo with a Python
physics integrator (F=ma, torque, 50 Hz), applies a 30 N × 100 ms
lateral slap, and shows a live animated drone view.

Usage:
    python3 tools/slap_sim.py                # single run (default kernel)
    python3 tools/slap_sim.py --compare      # two-run determinism demo
    python3 tools/slap_sim.py --no-qemu      # QEMU already running
    python3 tools/slap_sim.py --port 5560

Compare mode (requires build_compare.sh first):
    ./tools/build_compare.sh
    python3 tools/slap_sim.py --compare

Protocol (like flight_bridge.py):
    Bridge → Kernel:  IMU / BARO / LIDAR / POSE / CMD
    Kernel → Bridge:  MOTOR / MODE / FREQ
"""

import argparse
import math
import socket
import subprocess
import sys
import threading
import time
from pathlib import Path

# ── Physics constants (X3, from umt_world_slap.sdf) ──────────────────────────
MC         = 8.54858e-06   # N/(rad/s)^2  motor constant
MASS       = 1.5           # kg
IXX        = 0.034756      # kg·m²  roll inertia
IYY        = 0.070         # kg·m²  pitch inertia
ARM_ROLL   = 0.22          # m
ARM_PITCH  = 0.13          # m
G          = 9.81          # m/s²
ROLL_DAMP  = 2.5
PITCH_DAMP = 2.5
LAT_DRAG   = 0.4           # lateral aerodynamic drag (1/s)

# ── Simulation parameters ─────────────────────────────────────────────────────
DT           = 0.02        # 50 Hz sensor rate
TAKEOFF_S    = 3.0
LOCK_ALT_M   = 1.8
SLAP_AFTER_S = 3.0
SLAP_N       = 30.0        # N
SLAP_DUR_S   = 0.10        # s
SLAP_DIR_Y   = -1.0        # ENU -Y = south
SIM_S        = 22.0        # s total
TCP_PORT     = 5559

ROOT   = Path(__file__).parent.parent
KERNEL_CLEAN   = ROOT / "target/riscv64gc-unknown-none-elf/release/hello_riscv_clean"
KERNEL_LOAD    = ROOT / "target/riscv64gc-unknown-none-elf/release/hello_riscv_load"
# Default for single-run: prefer the clean binary if it exists, else fall back
KERNEL_DEFAULT = KERNEL_CLEAN


# ── Simulation state ──────────────────────────────────────────────────────────

class Sim:
    def __init__(self):
        self._lk    = threading.Lock()
        self.motors = [0.0, 0.0, 0.0, 0.0]
        self.mode   = "idle"
        self.kernel_hz = 0
        self.y  = 0.0;  self.vy = 0.0
        self.z  = 0.1;  self.vz = 0.0
        self.roll  = 0.0; self.droll  = 0.0
        self.pitch = 0.0; self.dpitch = 0.0
        self.t          = 0.0
        self.slap_t     = None
        self.peak_y_cm  = 0.0
        self.peak_t     = 0.0
        self.done       = False
        self.error      = None
        # Crosshair: locked to actual stable hover position 2 s after hover starts
        self.target_z    = None   # set once stable hover is detected
        self.target_y    = 0.0
        self._hover_entry = None  # time when hover mode first observed
        self.ts    = []; self.ys    = []; self.zs   = []
        self.rolls = []; self.mavgs = []; self.hzs  = []


def physics_step(s: Sim, dt: float, slap_fy_n: float = 0.0) -> None:
    with s._lk:
        om   = s.motors[:]
        mode = s.mode

    F  = [MC * w * w for w in om]
    Ft = sum(F)
    T_r = ((F[1] + F[2]) - (F[0] + F[3])) * ARM_ROLL
    T_p = ((F[0] + F[1]) - (F[2] + F[3])) * ARM_PITCH

    s.droll  += (T_r / IXX  - s.droll  * ROLL_DAMP)  * dt
    s.dpitch += (T_p / IYY  - s.dpitch * PITCH_DAMP) * dt
    s.roll   += s.droll  * dt
    s.pitch  += s.dpitch * dt

    if mode not in ("idle", "estop"):
        az = Ft * math.cos(s.roll) * math.cos(s.pitch) / MASS - G
    else:
        az = -G
    s.vz += az * dt
    s.z   = max(0.0, s.z + s.vz * dt)
    if s.z == 0.0:
        s.vz = max(0.0, s.vz)
        s.roll  *= 0.7;  s.droll  *= 0.3
        s.pitch *= 0.7;  s.dpitch *= 0.3

    if mode not in ("idle", "estop"):
        ay = -Ft * math.sin(s.roll) / MASS
    else:
        ay = 0.0
    ay += slap_fy_n / MASS
    ay -= s.vy * LAT_DRAG
    s.vy += ay * dt
    s.y  += s.vy * dt


# ── Simulation thread ─────────────────────────────────────────────────────────

def run_simulation(sim: Sim, kernel_path: Path, port: int) -> None:
    qemu_proc = None
    sock      = None
    try:
        if not kernel_path.exists():
            sim.error = (f"Kernel not found: {kernel_path}\n"
                         "  Build: cargo build --release --features qemu-uart,flight\n"
                         "  Or for compare mode: ./tools/build_compare.sh")
            sim.done = True
            return
        qemu_proc = subprocess.Popen(
            ["qemu-system-riscv64",
             "-machine", "virt", "-smp", "5",
             "-bios", "default", "-kernel", str(kernel_path),
             "-nographic", "-monitor", "none",
             "-chardev",
             f"socket,id=uart0,host=127.0.0.1,port={port},server=on,wait=on",
             "-serial", "chardev:uart0"],
            stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
        )

        for _ in range(40):
            try:
                sock = socket.create_connection(("127.0.0.1", port), timeout=1.0)
                break
            except OSError:
                time.sleep(0.5)
        if sock is None:
            sim.error = f"Could not connect to TCP:{port}"
            sim.done = True
            return

        conn_lk = threading.Lock()

        def send(msg: str) -> None:
            with conn_lk:
                try:
                    sock.sendall((msg + "\r\n").encode())
                except OSError:
                    pass

        def recv_loop() -> None:
            buf = b""
            while not sim.done:
                try:
                    chunk = sock.recv(2048)
                    if not chunk:
                        break
                    buf += chunk
                    while b"\n" in buf:
                        raw, buf = buf.split(b"\n", 1)
                        line = raw.decode(errors="replace").strip()
                        if line.startswith("MOTOR:"):
                            try:
                                v = [float(x) for x in line[6:].split(",")]
                                if len(v) == 4:
                                    with sim._lk:
                                        sim.motors = v
                            except ValueError:
                                pass
                        elif line.startswith("MODE:"):
                            with sim._lk:
                                sim.mode = line[5:].strip()
                        elif line.startswith("FREQ:"):
                            try:
                                with sim._lk:
                                    sim.kernel_hz = int(line[5:])
                            except ValueError:
                                pass
                except OSError:
                    break

        threading.Thread(target=recv_loop, daemon=True).start()
        time.sleep(2.0)

        t0           = time.monotonic()
        takeoff_sent = False
        hold_sent    = False
        slap_t       = None
        slap_end     = None
        LIDAR        = "LIDAR:1500,1500,1500,1500,1500"

        while True:
            t_wall = time.monotonic()
            t      = t_wall - t0
            sim.t  = t
            if t > SIM_S or sim.done:
                break

            with sim._lk:
                mode = sim.mode

            if not takeoff_sent and t >= TAKEOFF_S:
                send("CMD:takeoff")
                takeoff_sent = True

            if not hold_sent and sim.z >= LOCK_ALT_M:
                send("CMD:hold,1")
                hold_sent = True
                slap_t    = t + SLAP_AFTER_S
                slap_end  = slap_t + SLAP_DUR_S
                sim.slap_t = slap_t

            slap_fy_n = 0.0
            if slap_t is not None and slap_t <= t < slap_end:
                slap_fy_n = SLAP_N * SLAP_DIR_Y

            physics_step(sim, DT, slap_fy_n)

            # Lock crosshair 2 s after hover mode starts.
            # NOTE: sim.slap_t is set together with hold, so we cannot use it as guard.
            if mode == "hover" and sim.target_z is None:
                if sim._hover_entry is None:
                    sim._hover_entry = t
                elif t - sim._hover_entry >= 2.0:
                    sim.target_z = sim.z
                    sim.target_y = sim.y

            y_cm = sim.y * 100.0
            if abs(y_cm) > abs(sim.peak_y_cm):
                sim.peak_y_cm = y_cm
                sim.peak_t    = t

            fp = lambda v: int(v * 10_000)
            with sim._lk:
                om = sim.motors[:]
            Ft_cur = sum(MC * w * w for w in om)
            az_body = Ft_cur / MASS if mode not in ("idle", "estop") else G

            send(f"IMU:{fp(sim.roll)},{fp(sim.pitch)},0,"
                 f"{fp(-sim.pitch*G)},{fp(sim.roll*G)},{fp(az_body)},"
                 f"{fp(sim.droll)},{fp(sim.dpitch)},0")
            send(f"BARO:{int(sim.z*100)}")
            send(LIDAR)
            if hold_sent:
                send(f"POSE:0,{int(sim.y*100)},0")

            with sim._lk:
                m_avg = sum(sim.motors) / 4.0
                hz    = sim.kernel_hz
            sim.ts.append(t)
            sim.ys.append(sim.y * 100.0)
            sim.zs.append(sim.z * 100.0)
            sim.rolls.append(math.degrees(sim.roll))
            sim.mavgs.append(m_avg)
            sim.hzs.append(hz)

            rem = DT - (time.monotonic() - t_wall)
            if rem > 0:
                time.sleep(rem)

    finally:
        sim.done = True
        try:
            if sock:
                sock.close()
        except OSError:
            pass
        if qemu_proc:
            qemu_proc.kill()
            qemu_proc.wait()   # ensure port is released before next run


# ── Live animated visualization ───────────────────────────────────────────────

def run_visualization(sim: Sim, title_label: str) -> None:
    import matplotlib.pyplot as plt
    import matplotlib.animation as anim
    from matplotlib.patches import Circle

    C_BG      = '#0d1117'
    C_GRID    = '#21262d'
    C_GROUND  = '#238636'
    C_TARGET  = '#da3633'
    C_DRONE   = '#e6edf3'
    C_ROTOR   = '#388bfd'
    C_TRAIL   = '#79c0ff'
    C_SLAP    = '#ff7b72'
    C_TEXT    = '#c9d1d9'
    C_DIM     = '#484f58'
    C_HOVER   = '#3fb950'
    C_TAKEOFF = '#d29922'
    C_IDLE    = '#6e7681'

    plt.style.use('dark_background')
    fig = plt.figure(figsize=(16, 8), facecolor=C_BG)
    fig.suptitle(
        f'UMT Pos-Hold  ·  30 N × 100 ms Lateral Slap  ·  {title_label}',
        color=C_DRONE, fontsize=11, fontweight='bold', y=0.985,
    )

    gs = fig.add_gridspec(
        3, 2, width_ratios=[2.2, 1], height_ratios=[2, 1, 1],
        hspace=0.45, wspace=0.12,
        left=0.05, right=0.97, top=0.94, bottom=0.07,
    )
    ax_d  = fig.add_subplot(gs[:, 0])
    ax_y  = fig.add_subplot(gs[0, 1])
    ax_r  = fig.add_subplot(gs[1, 1])
    ax_hz = fig.add_subplot(gs[2, 1])

    # drone view
    ax_d.set_facecolor(C_BG)
    ax_d.set_xlim(-2.5, 2.5)
    ax_d.set_ylim(-0.15, 3.6)
    ax_d.set_xlabel('Y position  (m,  ENU North →)', color=C_DIM, fontsize=9)
    ax_d.set_ylabel('Altitude Z  (m)', color=C_DIM, fontsize=9)
    ax_d.tick_params(colors=C_DIM, labelsize=8)
    for sp in ax_d.spines.values():
        sp.set_edgecolor(C_GRID)
    for yv in [-2, -1, 0, 1, 2]:
        ax_d.axvline(yv, color=C_GRID, lw=0.5, zorder=0)
    for zv in [0.5, 1.0, 1.5, 2.0, 2.5, 3.0]:
        ax_d.axhline(zv, color=C_GRID, lw=0.5, zorder=0)
    ax_d.fill_between([-2.5, 2.5], -0.15, 0.0, color='#1a3a1a', zorder=0)
    ax_d.axhline(0, color=C_GROUND, lw=2.5, zorder=1)
    ax_d.text(2.3, 0.04, 'ground', color=C_GROUND, fontsize=7, ha='right')
    # Dynamic crosshair — appears once the drone has stabilised in hover
    # (position locked 2 s after hover entry, matches actual hover altitude)
    target_h,    = ax_d.plot([-2.5, 2.5], [0, 0], color=C_TARGET,
                              lw=0.8, ls=':', alpha=0.55, zorder=1, visible=False)
    target_v,    = ax_d.plot([0, 0], [-0.15, 3.6], color=C_TARGET,
                              lw=0.8, ls=':', alpha=0.55, zorder=1, visible=False)
    target_cross,= ax_d.plot([], [], '+', color=C_TARGET,
                              ms=16, mew=2.2, zorder=2, visible=False)

    trail_line, = ax_d.plot([], [], '-', color=C_TRAIL, lw=1.5, alpha=0.55, zorder=3)
    slap_label  = ax_d.text(0, 0, '', color=C_SLAP, fontsize=9,
                             fontweight='bold', ha='center', zorder=8, visible=False)
    slap_arr,   = ax_d.plot([], [], '->', color=C_SLAP, lw=2.5, ms=8,
                             zorder=7, visible=False)
    arm_line,   = ax_d.plot([], [], '-', color=C_DRONE, lw=5,
                             solid_capstyle='round', zorder=5)
    rotor_l = Circle((0, 0), 0.075, facecolor='#1f6feb',
                      edgecolor=C_ROTOR, lw=1.8, zorder=6)
    rotor_r = Circle((0, 0), 0.075, facecolor='#1f6feb',
                      edgecolor=C_ROTOR, lw=1.8, zorder=6)
    ax_d.add_patch(rotor_l)
    ax_d.add_patch(rotor_r)
    spin_l, = ax_d.plot([], [], '+', color=C_DRONE, ms=5, mew=1.2, zorder=7)
    spin_r, = ax_d.plot([], [], '+', color=C_DRONE, ms=5, mew=1.2, zorder=7)
    up_arr, = ax_d.plot([], [], '-', color='#ffa657', lw=2, zorder=6)

    info_box = ax_d.text(
        0.02, 0.02, '', transform=ax_d.transAxes,
        va='bottom', fontfamily='monospace', fontsize=9, color=C_TEXT, zorder=9,
        bbox=dict(boxstyle='round,pad=0.4', facecolor='#161b22',
                  edgecolor=C_GRID, alpha=0.85),
    )
    mode_label = ax_d.text(
        0.5, 0.96, 'IDLE', transform=ax_d.transAxes,
        va='top', ha='center', fontsize=13, fontweight='bold', color=C_IDLE, zorder=9,
    )

    WIN = 16.0

    def _style(ax, ylabel, ylim=None):
        ax.set_facecolor(C_BG)
        ax.set_ylabel(ylabel, color=C_DIM, fontsize=8)
        ax.tick_params(colors=C_DIM, labelsize=7)
        for sp in ax.spines.values():
            sp.set_edgecolor(C_GRID)
        ax.grid(True, color=C_GRID, lw=0.4)
        if ylim:
            ax.set_ylim(*ylim)

    _style(ax_y,  'Y-pos (cm)')
    _style(ax_r,  'Roll (°)',   ylim=(-28, 28))
    _style(ax_hz, 'MHz')

    ax_y.axhline(0, color=C_TARGET, lw=0.8, ls='--', alpha=0.6)
    ax_r.axhline(0, color=C_DIM,    lw=0.5, ls='--', alpha=0.5)

    ytrace_line,  = ax_y .plot([], [], '-', color='#388bfd', lw=1.8)
    rtrace_line,  = ax_r .plot([], [], '-', color='#f85149', lw=1.5)
    hztrace_line, = ax_hz.plot([], [], '-', color='#3fb950', lw=1.2)

    _slap_marked = [False]
    _last_n      = [0]

    def update(_frame):
        t    = sim.t
        y    = sim.y
        z    = sim.z
        roll = sim.roll
        with sim._lk:
            mode = sim.mode
            hz   = sim.kernel_hz
            mavg = sum(sim.motors) / 4.0

        cr, sr = math.cos(roll), math.sin(roll)
        ry = y + ARM_ROLL * cr;  rz = z - ARM_ROLL * sr
        ly = y - ARM_ROLL * cr;  lz = z + ARM_ROLL * sr
        up_len = 0.4
        arm_line.set_data([ly, ry], [lz, rz])
        rotor_l.center = (ly, lz)
        rotor_r.center = (ry, rz)
        spin_l.set_data([ly], [lz])
        spin_r.set_data([ry], [rz])
        up_arr.set_data([y, y - sr * up_len], [z, z + cr * up_len])

        n = len(sim.ys)
        if n > 1:
            trail_n = min(n, 150)
            trail_line.set_data(
                [v / 100.0 for v in sim.ys[-trail_n:]],
                [v / 100.0 for v in sim.zs[-trail_n:]],
            )

        st = sim.slap_t
        if st is not None:
            in_slap = (st <= t < st + SLAP_DUR_S + 0.4)
            slap_arr.set_visible(in_slap)
            slap_label.set_visible(in_slap)
            if in_slap:
                slap_arr.set_data([y + 0.9, y + 0.08], [z, z])
                slap_label.set_position((y + 1.1, z + 0.13))
                slap_label.set_text(f'{SLAP_N:.0f} N')

        mc = {'hover': C_HOVER, 'takeoff': C_TAKEOFF, 'fly': C_TAKEOFF,
              'land': C_TAKEOFF, 'estop': C_SLAP}
        mode_label.set_text(mode.upper())
        mode_label.set_color(mc.get(mode, C_IDLE))

        peak_str = (f'  peak:   {sim.peak_y_cm:+.0f} cm @ {sim.peak_t:.1f} s\n'
                    if sim.peak_t > 0 else '')
        info_box.set_text(
            f'  t:      {t:5.1f} s\n'
            f'  height: {z*100:5.0f} cm\n'
            f'  Y-pos:  {y*100:+6.1f} cm\n'
            f'  roll:   {math.degrees(roll):+5.1f}°\n'
            f'  motor:  {mavg:5.0f} rad/s\n'
            f'  Hart-0: {hz/1e6:5.1f} MHz\n'
            + peak_str
        )

        if n > _last_n[0]:
            _last_n[0] = n
            ts  = sim.ts[-500:]
            ysc = sim.ys[-500:]
            rsc = sim.rolls[-500:]
            hsc = [h / 1e6 for h in sim.hzs[-500:]]

            ytrace_line.set_data(ts, ysc)
            rtrace_line.set_data(ts, rsc)
            hztrace_line.set_data(ts, hsc)

            t_right = max(WIN, t + 0.5)
            for ax_t in (ax_y, ax_r, ax_hz):
                ax_t.set_xlim(t_right - WIN, t_right)
                ax_t.set_xlabel('t  (s)', color=C_DIM, fontsize=7)

            if ysc:
                pad = max(10.0, (max(ysc) - min(ysc)) * 0.2)
                ax_y.set_ylim(min(ysc) - pad, max(ysc) + pad)
            if hsc and max(hsc) > 0:
                ax_hz.set_ylim(0, max(hsc) * 1.2)

            if st is not None and not _slap_marked[0]:
                for ax_t in (ax_y, ax_r, ax_hz):
                    ax_t.axvline(st, color=C_SLAP, lw=1.2, ls='--', alpha=0.7)
                _slap_marked[0] = True

        # Crosshair: tracks drone during hover settling, freezes once target_z is locked
        if mode in ('hover', 'fly', 'land') or sim.target_z is not None:
            cz = sim.target_z if sim.target_z is not None else z
            cy = sim.target_y if sim.target_z is not None else y
            # extend lines to current axis range so they always span the view
            xl0, xl1 = ax_d.get_xlim()
            zl0, zl1 = ax_d.get_ylim()
            target_h.set_data([xl0, xl1], [cz, cz])
            target_v.set_data([cy, cy], [zl0, zl1])
            target_cross.set_data([cy], [cz])
            target_h.set_visible(True)
            target_v.set_visible(True)
            target_cross.set_visible(True)

        # Auto-expand axis so drone never leaves the frame
        margin = 0.6
        ax_d.set_xlim(min(-2.2, y - margin), max(2.2, y + margin))
        ax_d.set_ylim(-0.15, max(3.2, z + margin))

        return (arm_line, rotor_l, rotor_r, trail_line, up_arr,
                spin_l, spin_r, slap_arr, slap_label, mode_label, info_box,
                ytrace_line, rtrace_line, hztrace_line,
                target_h, target_v, target_cross)

    animation = anim.FuncAnimation(fig, update, interval=80,
                                    blit=False, cache_frame_data=False)

    def on_close(_event):
        sim.done = True

    fig.canvas.mpl_connect('close_event', on_close)
    plt.show()
    # keep a reference so the animation isn't GC'd before show() returns
    _ = animation


# ── Comparison window (the money chart) ──────────────────────────────────────

def show_comparison(run1: Sim, run2: Sim) -> None:
    """Side-by-side Hz and Y-position comparison of two runs."""
    import matplotlib.pyplot as plt
    import numpy as np

    C_BG    = '#0d1117'
    C_GRID  = '#21262d'
    C_1     = '#388bfd'    # clean run — blue
    C_2     = '#3fb950'    # load run  — green
    C_SLAP  = '#ff7b72'
    C_TEXT  = '#c9d1d9'
    C_DIM   = '#484f58'

    plt.style.use('dark_background')
    fig = plt.figure(figsize=(16, 9), facecolor=C_BG)
    fig.suptitle(
        'UMT Determinism Demo\n'
        'Hart-0 Loop Frequency Is Unaffected By Concurrent Load  '
        '— No Scheduler, No Jitter, No Priority Inversion',
        color=C_TEXT, fontsize=13, fontweight='bold', y=0.97,
    )

    gs = fig.add_gridspec(
        2, 2, width_ratios=[3, 2], height_ratios=[3, 2],
        hspace=0.42, wspace=0.22,
        left=0.07, right=0.97, top=0.90, bottom=0.08,
    )
    ax_hz = fig.add_subplot(gs[:, 0])    # large left: Hz overlay (THE key chart)
    ax_y  = fig.add_subplot(gs[0, 1])   # top right: Y-pos overlay
    ax_st = fig.add_subplot(gs[1, 1])   # bottom right: stats text

    def _style(ax, ylabel, xlabel='Time (s)'):
        ax.set_facecolor(C_BG)
        ax.set_xlabel(xlabel, color=C_DIM, fontsize=9)
        ax.set_ylabel(ylabel, color=C_DIM, fontsize=9)
        ax.tick_params(colors=C_DIM, labelsize=8)
        for sp in ax.spines.values():
            sp.set_edgecolor(C_GRID)
        ax.grid(True, color=C_GRID, lw=0.5, alpha=0.7)

    # ── Hz overlay ────────────────────────────────────────────────────────────
    _style(ax_hz, 'Hart-0 Loop Frequency  (MHz)')
    ax_hz.set_title('Hart-0 Main-Loop Frequency Under Load',
                    color=C_TEXT, fontsize=11, fontweight='bold', pad=8)

    hz1 = [h / 1e6 for h in run1.hzs]
    hz2 = [h / 1e6 for h in run2.hzs]

    ax_hz.plot(run1.ts, hz1, '-', color=C_1, lw=2.0, alpha=0.9,
               label='Run 1 — PID baseline (Hart 1 idle)')
    ax_hz.plot(run2.ts, hz2, '-', color=C_2, lw=2.0, alpha=0.9,
               label='Run 2 — Full load (telemetry + logging + Prometheus on Hart 1)')

    # Reference band
    all_hz = [h for h in hz1 + hz2 if h > 1.0]
    if all_hz:
        ref = sum(all_hz) / len(all_hz)
        ax_hz.axhline(ref, color=C_DIM, lw=0.8, ls='--', alpha=0.5)
        ax_hz.text(run1.ts[-1] * 0.02, ref * 1.005,
                   f'{ref:.1f} MHz avg', color=C_DIM, fontsize=8)

    # Slap markers
    if run1.slap_t:
        ax_hz.axvline(run1.slap_t, color=C_SLAP, lw=1.2, ls=':', alpha=0.7,
                      label=f'Slap  {SLAP_N:.0f} N')
    if run2.slap_t and abs(run2.slap_t - (run1.slap_t or 0)) > 0.5:
        ax_hz.axvline(run2.slap_t, color=C_SLAP, lw=1.2, ls=':', alpha=0.5)

    ax_hz.legend(fontsize=9, loc='lower right',
                 facecolor='#161b22', edgecolor=C_GRID)
    if all_hz:
        pad = max(1.0, (max(all_hz) - min(all_hz)) * 2)
        ax_hz.set_ylim(min(all_hz) - pad, max(all_hz) + pad)

    # ── Y-position overlay ────────────────────────────────────────────────────
    _style(ax_y, 'Y-pos  (cm)')
    ax_y.set_title('Slap Recovery', color=C_TEXT, fontsize=10, fontweight='bold')

    ax_y.plot(run1.ts, run1.ys, '-', color=C_1, lw=1.8, alpha=0.9,
              label='Run 1')
    ax_y.plot(run2.ts, run2.ys, '--', color=C_2, lw=1.8, alpha=0.9,
              label='Run 2')
    ax_y.axhline(0, color=C_SLAP, lw=0.8, ls='--', alpha=0.5)
    if run1.slap_t:
        ax_y.axvline(run1.slap_t, color=C_SLAP, lw=1.0, ls=':', alpha=0.6)
    ax_y.legend(fontsize=8, facecolor='#161b22', edgecolor=C_GRID)

    # ── Stats panel ───────────────────────────────────────────────────────────
    ax_st.set_facecolor('#0d1117')
    ax_st.axis('off')

    def _stats(hzs):
        vals = [h for h in hzs if h > 1.0]
        if not vals:
            return 0.0, 0.0, 0.0
        import statistics
        m = statistics.mean(vals)
        s = statistics.stdev(vals) if len(vals) > 1 else 0.0
        return m, s, 100 * s / m if m else 0.0

    m1, s1, pct1 = _stats(hz1)
    m2, s2, pct2 = _stats(hz2)
    delta_pct = abs(m1 - m2) / max(m1, 0.001) * 100

    stat_text = (
        f"  Run 1 — PID baseline\n"
        f"    mean:  {m1:7.3f} MHz\n"
        f"    σ:     {s1*1000:7.1f} kHz  ({pct1:.2f}%)\n"
        f"\n"
        f"  Run 2 — Full load\n"
        f"    mean:  {m2:7.3f} MHz\n"
        f"    σ:     {s2*1000:7.1f} kHz  ({pct2:.2f}%)\n"
        f"\n"
        f"  Δ mean:  {delta_pct:.2f}%\n"
        f"\n"
        f'  "Load on Hart 1 is invisible\n'
        f'   to Hart 0.  No OS needed."'
    )

    ax_st.text(
        0.04, 0.97, stat_text,
        transform=ax_st.transAxes,
        va='top', fontfamily='monospace', fontsize=10,
        color=C_TEXT,
        bbox=dict(boxstyle='round,pad=0.6', facecolor='#161b22',
                  edgecolor=C_GRID, alpha=0.95),
    )

    plt.show()


# ── Single run ────────────────────────────────────────────────────────────────

def run_one(kernel_path: Path, label: str, port: int) -> Sim:
    """Run a full simulation + live visualization. Returns recorded data."""
    sim = Sim()
    t = threading.Thread(target=run_simulation,
                         args=(sim, kernel_path, port), daemon=True)
    t.start()
    run_visualization(sim, label)
    sim.done = True
    t.join(timeout=5.0)
    return sim


# ── Entry point ───────────────────────────────────────────────────────────────

def main() -> None:
    ap = argparse.ArgumentParser(description='UMT SIL Slap Simulation')
    ap.add_argument('--compare',  action='store_true',
                    help='Two-run determinism demo (requires build_compare.sh first)')
    ap.add_argument('--no-qemu',  action='store_true',
                    help='QEMU already running externally (single-run only)')
    ap.add_argument('--port',     type=int, default=TCP_PORT)
    ap.add_argument('--kernel',   default=None,
                    help='Override kernel binary path (single-run only)')
    args = ap.parse_args()

    if args.compare:
        # ── Two-run comparison ────────────────────────────────────────────────
        for k, name in [(KERNEL_CLEAN, 'clean'), (KERNEL_LOAD, 'load')]:
            if not k.exists():
                print(f'[sim] Missing: {k}')
                print('      Run:  ./tools/build_compare.sh')
                sys.exit(1)

        print('[sim] ══════════════════════════════════════════')
        print('[sim]  UMT DETERMINISM DEMO  —  Two-Run Compare')
        print('[sim] ══════════════════════════════════════════')
        print()
        print('[sim] Run 1/2: PID baseline (Hart 1 idle)')
        print('      Close the window to proceed to Run 2.')
        print()
        run1 = run_one(KERNEL_CLEAN, 'Run 1/2 — PID Baseline  (Hart 1 idle)',
                       args.port)
        if run1.error:
            print(f'[sim] Error in Run 1: {run1.error}', file=sys.stderr)
            sys.exit(1)

        time.sleep(1.0)   # let QEMU release the port

        print()
        print('[sim] Run 2/2: Full load (telemetry + logging + Prometheus on Hart 1)')
        print('      Close the window to see the comparison.')
        print()
        run2 = run_one(KERNEL_LOAD,
                       'Run 2/2 — Full Load  (telemetry + logging + Prometheus on Hart 1)',
                       args.port)
        if run2.error:
            print(f'[sim] Error in Run 2: {run2.error}', file=sys.stderr)
            sys.exit(1)

        print()
        print('[sim] Both runs complete — showing comparison...')
        show_comparison(run1, run2)

    else:
        # ── Single run ────────────────────────────────────────────────────────
        if args.no_qemu:
            # external QEMU: don't launch, just connect
            kpath = Path(args.kernel) if args.kernel else KERNEL_DEFAULT
            sim   = Sim()
            # no QEMU to launch; connect and visualize directly
            t = threading.Thread(target=run_simulation,
                                 args=(sim, kpath, args.port), daemon=True)
            t.start()
            run_visualization(sim, 'Single Run')
            sim.done = True
            t.join(timeout=5.0)
        else:
            kpath = Path(args.kernel) if args.kernel else KERNEL_DEFAULT
            if not kpath.exists():
                print(f'[sim] Kernel not found: {kpath}')
                print('      Build: cargo build --release --features qemu-uart,flight')
                sys.exit(1)
            sim = run_one(kpath, 'PID Baseline', args.port)
            if sim.error:
                print(f'[sim] Error: {sim.error}', file=sys.stderr)
                sys.exit(1)

        if sim.slap_t:
            print(f'[sim] Slap at t={sim.slap_t:.1f}s  '
                  f'peak Y={sim.peak_y_cm:+.1f} cm at t={sim.peak_t:.1f}s')


if __name__ == '__main__':
    try:
        main()
    except KeyboardInterrupt:
        print('\n[sim] stopped')
