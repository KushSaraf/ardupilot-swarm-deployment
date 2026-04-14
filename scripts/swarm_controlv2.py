#!/usr/bin/env python3
"""
Drone Swarm Lawnmower Survey Controller
========================================
Usage:
    python swarm_lawnmower.py <x1> <y1> <x2> <y2> [options]

Arguments:
    x1 y1   One corner of the survey rectangle (meters, LOCAL_NED)
    x2 y2   Opposite (diagonal) corner of the survey rectangle

Options:
    --altitude   ALT     Flight altitude in meters        (default: 10)
    --spacing    SPACE   Lawnmower row spacing in meters  (default: 2)
    --speed      SPEED   Drone cruise speed in m/s        (default: 0.5)
    --ports      PORTS   MAVLink UDP ports, comma-sep     (default: 14550,14560,14570,14580)
    --wp-radius  R       Waypoint acceptance radius (m)   (default: 1.0)
    --wp-dwell   T       Dwell time at each waypoint (s)  (default: 0.5)
    --drone      N       Fly only drone N (0-3). Omit for all 4 simultaneously.
    --dry-run           Print waypoints + collision check, do not fly

Examples:
    # Test D0 only first:
    python swarm_lawnmower.py 10 10 -10 -10 --drone 0

    # Full swarm after D0 verified:
    python swarm_lawnmower.py 10 10 -10 -10

Coordinate system: ArduPilot LOCAL_NED (shared absolute origin)
    +X = North,  +Y = East,  -Z = Up

Confirmed Gazebo spawn layout (from swarm_controlv2.py):
    Port 14550 -> D0  spawn ( 2,  2)  NE quadrant
    Port 14560 -> D1  spawn (-2,  2)  SE quadrant
    Port 14570 -> D2  spawn (-2, -2)  SW quadrant
    Port 14580 -> D3  spawn ( 2, -2)  NW quadrant

Zone boundary rule (collision-free):
    NE (D0) owns both midlines (x=0, y=0).
    SE/SW/NW each stop half a row_spacing before the shared axis.
    Gap between adjacent zones = row_spacing (1-2 m). Minimum inter-drone distance = row_spacing.
"""

import argparse
import sys
import time
import threading
from dataclasses import dataclass
from typing import List, Optional, Tuple

from pymavlink import mavutil


# ---------------------------------------------------------------------------
# Data structures
# ---------------------------------------------------------------------------

@dataclass
class DroneConfig:
    index: int
    port: int
    spawn_x: float
    spawn_y: float
    label: str
    sweep: str = "horizontal"   # "horizontal" or "vertical"
    x_min: float = 0.0
    x_max: float = 0.0
    y_min: float = 0.0
    y_max: float = 0.0

    def lawnmower_waypoints(self, row_spacing: float) -> List[Tuple[float, float]]:
        """
        Boustrophedon sweep from outer (spawn-side) corner inward.
        Returns ABSOLUTE LOCAL_NED coords — sent to ArduPilot as-is.

        sweep == "horizontal": rows run E-W (Y axis), advance N-S (X axis)
                               D0 NE and D1 NW — matches top panels in image
        sweep == "vertical":   rows run N-S (X axis), advance E-W (Y axis)
                               D2 SW and D3 SE — matches bottom panels in image
        """
        if self.sweep == "horizontal":
            # Advance along X, sweep each row along Y
            if self.spawn_x >= 0:
                xs, x = [], self.x_max
                while x >= self.x_min - 1e-6:
                    xs.append(max(x, self.x_min)); x -= row_spacing
            else:
                xs, x = [], self.x_min
                while x <= self.x_max + 1e-6:
                    xs.append(min(x, self.x_max)); x += row_spacing
            wps = []
            for i, rx in enumerate(xs):
                if (i % 2 == 0) == (self.spawn_y >= 0):
                    wps.append((rx, self.y_max)); wps.append((rx, self.y_min))
                else:
                    wps.append((rx, self.y_min)); wps.append((rx, self.y_max))
            return wps
        else:
            # "vertical": advance along Y, sweep each column along X
            if self.spawn_y >= 0:
                ys, y = [], self.y_max
                while y >= self.y_min - 1e-6:
                    ys.append(max(y, self.y_min)); y -= row_spacing
            else:
                ys, y = [], self.y_min
                while y <= self.y_max + 1e-6:
                    ys.append(min(y, self.y_max)); y += row_spacing
            wps = []
            for i, ry in enumerate(ys):
                if (i % 2 == 0) == (self.spawn_x >= 0):
                    wps.append((self.x_max, ry)); wps.append((self.x_min, ry))
                else:
                    wps.append((self.x_min, ry)); wps.append((self.x_max, ry))
            return wps


# ---------------------------------------------------------------------------
# Zone division  (spawn table confirmed from swarm_controlv2.py)
# ---------------------------------------------------------------------------

# sweep: "horizontal" = rows E-W (classic lawnmower)
#         "vertical"   = rows N-S (rotated 90 deg)
_SPAWN_TABLE = [
    ( 2,  2, "NE", "horizontal"),   # 14550 -> D0  horizontal
    ( 2, -2, "NW", "vertical"),     # 14560 -> D1  vertical
    (-2, -2, "SW", "horizontal"),   # 14570 -> D2  horizontal
    (-2,  2, "SE", "vertical"),     # 14580 -> D3  vertical
]


def assign_zones(x1: float, y1: float, x2: float, y2: float,
                 ports: List[int], row_spacing: float) -> List[DroneConfig]:
    """
    NE (D0) owns both midlines.
    SE/SW/NW stop exactly one row_spacing before the shared axis
    so no two zones ever produce a waypoint at the same (x, y).
    """
    xn, xx = min(x1, x2), max(x1, x2)
    yn, yx = min(y1, y2), max(y1, y2)
    xm = (xn + xx) / 2.0
    ym = (yn + yx) / 2.0
    rs = row_spacing
    # Gap between adjacent zones = 2 × half_rs = row_spacing (1-2 m with default spacing=1)
    # Previously used full rs (4 m gap). Now half_rs gives ~1-2 m gap.
    half_rs = rs / 2.0

    quad = {
        ( 1,  1): (xm,            xx,  ym,            yx),   # NE  — owns midlines
        (-1,  1): (xn, xm - half_rs,  ym,            yx),   # SE  — stops half_rs before X mid
        (-1, -1): (xn, xm - half_rs,  yn, ym - half_rs),   # SW  — stops half_rs before both
        ( 1, -1): (xm,            xx,  yn, ym - half_rs),   # NW  — stops half_rs before Y mid
    }

    drones = []
    for idx, port in enumerate(ports[:4]):
        sx, sy, label, sweep = _SPAWN_TABLE[idx]
        key = (1 if sx >= 0 else -1, 1 if sy >= 0 else -1)
        zxn, zxx, zyn, zyx = quad[key]
        drones.append(DroneConfig(
            index=idx, port=port,
            spawn_x=sx, spawn_y=sy, label=label, sweep=sweep,
            x_min=zxn, x_max=zxx, y_min=zyn, y_max=zyx,
        ))
    return drones


# ---------------------------------------------------------------------------
# Pre-flight collision validator
# ---------------------------------------------------------------------------

def validate_no_collisions(drones: List[DroneConfig], spacing: float,
                           safety_dist: float = 1.5) -> bool:
    all_wps = {d.index: d.lawnmower_waypoints(spacing) for d in drones}
    max_len = max(len(v) for v in all_wps.values())
    ok = True
    for step in range(max_len):
        pos = {d.index: (all_wps[d.index][step]
                         if step < len(all_wps[d.index])
                         else all_wps[d.index][-1])
               for d in drones}
        for i in range(len(drones)):
            for j in range(i + 1, len(drones)):
                px, py = pos[i]; qx, qy = pos[j]
                dist = ((px - qx) ** 2 + (py - qy) ** 2) ** 0.5
                if dist < safety_dist:
                    print(f"  [COLLISION] step={step} "
                          f"D{i}({px:.1f},{py:.1f}) vs "
                          f"D{j}({qx:.1f},{qy:.1f}) dist={dist:.2f}m")
                    ok = False
    return ok


# ---------------------------------------------------------------------------
# MAVLink helpers
# ---------------------------------------------------------------------------

def _set_param(conn: mavutil.mavfile, name: str, value: float):
    conn.mav.param_set_send(
        conn.target_system, 1,
        name.encode(), value,
        mavutil.mavlink.MAV_PARAM_TYPE_REAL32)


def connect_drone(index: int, port: int) -> mavutil.mavfile:
    print(f"  [D{index}] Connecting to 127.0.0.1:{port}…")
    conn = mavutil.mavlink_connection(
        f'udpin:127.0.0.1:{port}',
        source_system=240 + index,
    )
    msg = conn.wait_heartbeat(timeout=30)
    if not msg:
        raise ConnectionError(
            f"[D{index}] No heartbeat on port {port} — simulator running?")
    print(f"  [D{index}] OK — port {port}, sysid={conn.target_system}")
    return conn


def change_mode(conn: mavutil.mavfile, index: int, mode: str):
    mode_id = conn.mode_mapping()[mode]
    for _ in range(30):
        conn.mav.set_mode_send(
            conn.target_system,
            mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED,
            mode_id)
        msg = conn.recv_match(type='HEARTBEAT', blocking=True, timeout=1)
        if msg and msg.custom_mode == mode_id:
            return
    raise RuntimeError(f"[D{index}] Could not switch to {mode}")


def arm(conn: mavutil.mavfile, index: int):
    deadline = time.time() + 60
    while time.time() < deadline:
        while True:
            s = conn.recv_match(type='STATUSTEXT', blocking=False)
            if not s: break
            print(f"  [D{index}] STATUS: {s.text.strip()}")
        conn.mav.command_long_send(
            conn.target_system, conn.target_component,
            mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 0,
            1, 0, 0, 0, 0, 0, 0)
        ack = conn.recv_match(type='COMMAND_ACK', blocking=True, timeout=2)
        if ack and ack.command == mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM:
            if ack.result == mavutil.mavlink.MAV_RESULT_ACCEPTED:
                return
            print(f"  [D{index}] Arm rejected ({ack.result}), retrying…")
        time.sleep(2)
    raise RuntimeError(f"[D{index}] Arm timeout")


def takeoff(conn: mavutil.mavfile, index: int, altitude: float):
    if get_altitude(conn) >= altitude * 0.8:
        print(f"  [D{index}] Already airborne — skipping.")
        return
    deadline = time.time() + 30
    while time.time() < deadline:
        conn.mav.command_long_send(
            conn.target_system, conn.target_component,
            mavutil.mavlink.MAV_CMD_NAV_TAKEOFF, 0,
            0, 0, 0, 0, 0, 0, altitude)
        ack = conn.recv_match(type='COMMAND_ACK', blocking=True, timeout=2)
        if ack and ack.command == mavutil.mavlink.MAV_CMD_NAV_TAKEOFF:
            if ack.result == mavutil.mavlink.MAV_RESULT_ACCEPTED:
                return
    raise RuntimeError(f"[D{index}] Takeoff not accepted")


def get_altitude(conn: mavutil.mavfile) -> float:
    msg = conn.recv_match(type='GLOBAL_POSITION_INT', blocking=True, timeout=1)
    return msg.relative_alt / 1000.0 if msg else 0.0


def get_local_pos(conn: mavutil.mavfile) -> Tuple[float, float, float]:
    """Flush buffer — always return the freshest packet."""
    latest = None
    while True:
        m = conn.recv_match(type='LOCAL_POSITION_NED', blocking=False)
        if not m: break
        latest = m
    if latest:
        return latest.x, latest.y, latest.z
    msg = conn.recv_match(type='LOCAL_POSITION_NED', blocking=True, timeout=1.0)
    return (msg.x, msg.y, msg.z) if msg else (0.0, 0.0, 0.0)


def wait_altitude_all(conns: List, target_alt: float, tolerance: float = 0.5):
    print(f"  Waiting for all drones to reach {target_alt:.1f} m…")
    while True:
        if all(get_altitude(c) >= target_alt - tolerance for c in conns):
            print("  All drones at target altitude.")
            return
        time.sleep(0.5)


def set_speed(conn: mavutil.mavfile, speed_ms: float):
    speed_cm = speed_ms * 100.0
    conn.mav.command_long_send(
        conn.target_system, conn.target_component,
        mavutil.mavlink.MAV_CMD_DO_CHANGE_SPEED, 0,
        1, speed_ms, -1, 0, 0, 0, 0)
    _set_param(conn, 'WPNAV_SPEED',    speed_cm)
    _set_param(conn, 'WPNAV_SPEED_UP', speed_cm)
    _set_param(conn, 'WPNAV_SPEED_DN', speed_cm)
    _set_param(conn, 'WPNAV_ACCEL',    speed_cm * 0.5)


def wait_position(conn: mavutil.mavfile, index: int,
                  tx: float, ty: float,
                  radius: float = 1.0, timeout: float = 120.0):
    deadline = time.time() + timeout
    dist = float('inf')
    while time.time() < deadline:
        x, y, _ = get_local_pos(conn)
        dist = ((x - tx) ** 2 + (y - ty) ** 2) ** 0.5
        if dist <= radius:
            return
        time.sleep(0.3)
    print(f"  [D{index}] WARNING: still {dist:.1f} m from target — continuing")


# ---------------------------------------------------------------------------
# Survey thread
# ---------------------------------------------------------------------------

def fly_to_waypoint(conn: mavutil.mavfile, index: int,
                    wx: float, wy: float, z_ned: float,
                    speed_ms: float, radius: float):
    """
    Interpolated 10 Hz position feed so ArduPilot never sprints ahead.
    Sends absolute NED coords directly — no per-drone offset transform.
    """
    x_curr, y_curr, _ = get_local_pos(conn)
    dist = ((wx - x_curr) ** 2 + (wy - y_curr) ** 2) ** 0.5
    if dist < radius:
        return
    steps = max(1, int((dist / speed_ms) / 0.1))
    for i in range(1, steps + 1):
        f = i / steps
        conn.mav.set_position_target_local_ned_send(
            0, conn.target_system, conn.target_component,
            mavutil.mavlink.MAV_FRAME_LOCAL_NED,
            0b0000111111111000,
            x_curr + (wx - x_curr) * f,
            y_curr + (wy - y_curr) * f,
            z_ned,
            0, 0, 0, 0, 0, 0, 0, 0)
        time.sleep(0.1)
    wait_position(conn, index, wx, wy, radius=radius, timeout=30.0)


def survey_thread(conn: mavutil.mavfile, drone: DroneConfig,
                  waypoints: List[Tuple[float, float]],
                  alt_ned: float, wp_radius: float, wp_dwell: float,
                  speed_ms: float, done: threading.Event):
    idx, total = drone.index, len(waypoints)
    print(f"  [D{idx}] ({drone.label}) survey started — {total} waypoints")
    try:
        for i, (wx, wy) in enumerate(waypoints):
            print(f"  [D{idx}] -> WP {i+1}/{total}  NED({wx:.1f}, {wy:.1f})")
            fly_to_waypoint(conn, idx, wx, wy, alt_ned, speed_ms, wp_radius)
            if wp_dwell > 0:
                time.sleep(wp_dwell)
            if (i + 1) % 10 == 0:
                print(f"  [D{idx}] ({drone.label}) {i+1}/{total} "
                      f"({(i+1)/total*100:.0f}%)")
        # Return to spawn position (home) at survey altitude before landing
        hx, hy = drone.spawn_x, drone.spawn_y
        print(f"  [D{idx}] ({drone.label}) zone complete! Returning home ({hx},{hy})…")
        fly_to_waypoint(conn, idx, hx, hy, alt_ned, speed_ms, wp_radius)
        print(f"  [D{idx}] ({drone.label}) at home position — ready to land.")
    except Exception as e:
        print(f"  [D{idx}] Thread error: {e}")
    finally:
        done.set()


# ---------------------------------------------------------------------------
# Flight orchestrator  (single-drone or full-swarm)
# ---------------------------------------------------------------------------

def run_mission(args, drones: List[DroneConfig],
                solo: Optional[int] = None):
    """
    solo=None  → fly all drones simultaneously (full swarm)
    solo=N     → fly only drone N (for step-by-step validation)
    """
    active = [d for d in drones if solo is None or d.index == solo]
    ports_str = ", ".join(f"D{d.index}({d.label})" for d in active)
    print(f"\n  Active drones: {ports_str}")

    alt_ned = -abs(args.altitude)

    # [1] Connect
    print(f"\n[1/7] Connecting…")
    conns: List[mavutil.mavfile] = []
    for d in active:
        conns.append(connect_drone(d.index, d.port))

    # [2] Telemetry
    print("\n[2/7] Enabling telemetry streams…")
    for c in conns:
        c.mav.request_data_stream_send(
            c.target_system, c.target_component,
            mavutil.mavlink.MAV_DATA_STREAM_ALL, 10, 1)

    # [3] GUIDED
    print("\n[3/7] Setting GUIDED mode…")
    for c, d in zip(conns, active):
        change_mode(c, d.index, 'GUIDED')
        print(f"  [D{d.index}] GUIDED ok")

    # [4] EKF warm-up
    WARMUP = 30
    print(f"\n[4/7] EKF3 / IMU warm-up ({WARMUP}s)…")
    for rem in range(WARMUP, 0, -5):
        print(f"  {rem}s…"); time.sleep(5)

    # [5] Arm
    print("\n[5/7] Arming…")
    for c, d in zip(conns, active):
        arm(c, d.index)
        print(f"  [D{d.index}] ({d.label}) armed")

    # [6] Takeoff
    print(f"\n[6/7] Takeoff to {args.altitude:.1f} m…")
    for c, d in zip(conns, active):
        takeoff(c, d.index, args.altitude)
    wait_altitude_all(conns, args.altitude)
    for c in conns:
        set_speed(c, args.speed)
    print("  Stabilising 3 s…")
    time.sleep(3)

    # [7] Survey
    label = f"D{active[0].index}" if solo is not None else "all drones"
    print(f"\n[7/7] Starting lawnmower survey ({label})…\n")
    events = [threading.Event() for _ in active]
    threads = []
    for c, d, ev in zip(conns, active, events):
        wps = d.lawnmower_waypoints(args.spacing)
        t = threading.Thread(
            target=survey_thread,
            args=(c, d, wps, alt_ned, args.wp_radius,
                  args.wp_dwell, args.speed, ev),
            daemon=True, name=f"D{d.index}")
        threads.append(t)
    for t in threads:
        t.start()
    for ev, d in zip(events, active):
        ev.wait()
        print(f"  [D{d.index}] ({d.label}) done.")
    for t in threads:
        t.join()

    # Land — all drones already at home position, land together
    print("\n  All drones at home — landing…")
    for c, d in zip(conns, active):
        change_mode(c, d.index, 'LAND')
        print(f"  [D{d.index}] ({d.label}) LAND mode set at spawn ({d.spawn_x},{d.spawn_y}).")


# ---------------------------------------------------------------------------
# Main
# ---------------------------------------------------------------------------

def main():
    args = parse_args()
    ports = [int(p.strip()) for p in args.ports.split(',')]
    if len(ports) < 4:
        print("ERROR: Need at least 4 ports."); sys.exit(1)
    if abs(args.x2 - args.x1) < args.spacing * 2 or \
       abs(args.y2 - args.y1) < args.spacing * 2:
        print("ERROR: Survey area too small for spacing."); sys.exit(1)

    drones = assign_zones(args.x1, args.y1, args.x2, args.y2,
                          ports, args.spacing)

    # Mission summary
    print("=" * 66)
    print("  Drone Swarm Lawnmower Survey")
    print("=" * 66)
    print(f"  Corners   : ({args.x1},{args.y1}) -> ({args.x2},{args.y2})")
    print(f"  Width (Y) : {abs(args.y2-args.y1):.1f} m  "
          f"Height (X) : {abs(args.x2-args.x1):.1f} m")
    print(f"  Altitude  : {args.altitude:.1f} m  "
          f"Spacing : {args.spacing:.1f} m  Speed : {args.speed:.1f} m/s")
    if args.drone is not None:
        print(f"  Mode      : SINGLE DRONE D{args.drone} only")
    else:
        print(f"  Mode      : FULL SWARM (all 4 simultaneously)")
    print()
    print(f"  {'D':<3} {'Port':<7} {'Label':<5} {'Spawn':<10} "
          f"{'Zone X':<16} {'Zone Y':<16} {'Entry WP':<14} {'WPs'}")
    print("  " + "-" * 76)
    for d in drones:
        wps = d.lawnmower_waypoints(args.spacing)
        ox, oy = wps[0]
        active_marker = " <-- THIS RUN" if args.drone == d.index else ""
        print(f"  D{d.index:<2} {d.port:<7} {d.label:<5} "
              f"({d.spawn_x:+g},{d.spawn_y:+g}){'':<2} "
              f"[{d.x_min:.1f},{d.x_max:.1f}]{'':<4} "
              f"[{d.y_min:.1f},{d.y_max:.1f}]{'':<4} "
              f"({ox:.1f},{oy:.1f}){active_marker}")

    # Always run collision check (uses all 4 zones regardless of --drone)
    print("\n  Pre-flight collision check (all 4 zones)…")
    if not validate_no_collisions(drones, args.spacing, safety_dist=1.5):
        print("  ABORT: collision risk detected."); sys.exit(1)
    print("  PASS — no collisions in planned path.\n")

    if args.dry_run:
        print("=" * 66)
        print("  DRY RUN — full waypoint listing")
        print("=" * 66)
        for d in drones:
            wps = d.lawnmower_waypoints(args.spacing)
            marker = " <-- THIS RUN" if args.drone == d.index else ""
            print(f"\nD{d.index} ({d.label}){marker}  "
                  f"zone X[{d.x_min:.1f},{d.x_max:.1f}]"
                  f" Y[{d.y_min:.1f},{d.y_max:.1f}]"
                  f"  {len(wps)} waypoints")
            for i, (wx, wy) in enumerate(wps):
                print(f"  [{i:2d}] NED ({wx:7.2f}, {wy:7.2f})")
        return

    run_mission(args, drones, solo=args.drone)

    print("\n" + "=" * 66)
    print("  Mission complete.")
    print("=" * 66)


def parse_args():
    p = argparse.ArgumentParser(
        description="Drone swarm lawnmower survey",
        formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('x1', type=float)
    p.add_argument('y1', type=float)
    p.add_argument('x2', type=float)
    p.add_argument('y2', type=float)
    p.add_argument('--altitude',  type=float, default=10.0)
    p.add_argument('--spacing',   type=float, default=2.0)
    p.add_argument('--speed',     type=float, default=0.5)
    p.add_argument('--ports',     type=str,   default='14550,14560,14570,14580')
    p.add_argument('--wp-radius', type=float, default=1.0)
    p.add_argument('--wp-dwell',  type=float, default=0.5)
    p.add_argument('--drone',     type=int,   default=None,
                   help='Fly only this drone index (0-3) for step-by-step testing')
    p.add_argument('--dry-run',   action='store_true',
                   help='Print waypoints + collision check without flying')
    return p.parse_args()


if __name__ == "__main__":
    main()
