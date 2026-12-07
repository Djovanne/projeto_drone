#!/usr/bin/env python3
"""Project 1 square mission, flown here on a software-only simulated drone."""

import argparse
import csv
import json
import math
import random
from collections import deque
from dataclasses import asdict, dataclass, field
from pathlib import Path

# P01 and P02 fix the square: 1.50 m sides at 1.80 m, with A above the takeoff point.
SIDE_M = 1.5
ALTITUDE_M = 1.8


@dataclass
class Config:
    side_m: float = SIDE_M
    altitude_m: float = ALTITUDE_M
    hold_s: float = 60.0
    loop_hz: float = 10.0
    # T01 acceptance criteria, as submitted on 27/11.
    position_tolerance_m: float = 0.30
    altitude_tolerance_m: float = 0.10
    hover_horizontal_speed_m_s: float = 0.2
    hover_vertical_speed_m_s: float = 0.1
    touchdown_speed_limit_m_s: float = 0.5
    max_horizontal_speed_m_s: float = 0.45
    max_vertical_speed_m_s: float = 0.30
    horizontal_accel_m_s2: float = 0.8
    vertical_accel_m_s2: float = 0.6
    latency_s: float = 0.12
    position_noise_m: float = 0.0
    velocity_noise_m_s: float = 0.0
    seed: int = 1
    disturbances: list = field(default_factory=list)
    max_simulation_s: float = 1200.0


def load_config(path):
    if path is None:
        config = Config()
    else:
        values = json.loads(Path(path).read_text(encoding="utf-8"))
        config = Config(**values)

    if (config.side_m, config.altitude_m) != (SIDE_M, ALTITUDE_M):
        raise ValueError("P02 fixes the square: side_m must be 1.5 and altitude_m 1.8.")
    if config.loop_hz <= 0 or config.hold_s <= 0 or config.latency_s < 0:
        raise ValueError("Loop rate and hold time must be positive, latency non-negative.")
    return config


def clamp(value, limit):
    return max(-limit, min(limit, value))


def move_toward(current, desired, max_change):
    difference = desired - current
    return current + clamp(difference, max_change)


def distance_to_segment(p, a, b):
    dx, dy = b[0] - a[0], b[1] - a[1]
    t = max(0.0, min(1.0, ((p[0] - a[0]) * dx + (p[1] - a[1]) * dy) / (dx * dx + dy * dy)))
    return math.hypot(p[0] - a[0] - t * dx, p[1] - a[1] - t * dy)


def within_tolerance(cfg, target, position, velocity):
    """T01: inside the position and altitude tolerances and slow enough to count as hovering."""
    (x, y, z), (vx, vy, vz), (tx, ty, tz) = position, velocity, target
    horizontal_ok = math.hypot(x - tx, y - ty) <= cfg.position_tolerance_m
    altitude_ok = abs(z - tz) <= cfg.altitude_tolerance_m
    speed_ok = (math.hypot(vx, vy) <= cfg.hover_horizontal_speed_m_s
                and abs(vz) <= cfg.hover_vertical_speed_m_s)
    return horizontal_ok and altitude_ok and speed_ok


class MissionAborted(Exception):
    """The mission can no longer command the drone (link lost, pilot took over) and stops without asking to land."""


class SimulatedDrone:
    """Point mass: velocity commands arrive late and change the velocity with limited acceleration.

    The mission only reads position and velocity and sends velocity commands, which is the same
    conversation it will have with the DJI adapter on the real drone.
    """

    def __init__(self, cfg):
        self.cfg = cfg
        self.dt = 1.0 / cfg.loop_hz
        self.pos = [0.0, 0.0, 0.0]
        self.vel = [0.0, 0.0, 0.0]
        self.pending = deque([(0.0, 0.0, 0.0)] * round(cfg.latency_s * cfg.loop_hz))
        self.disturbances = sorted(cfg.disturbances, key=lambda d: d["t_s"])
        self.rng = random.Random(cfg.seed)

    def command(self, velocity):
        self.pending.append(velocity)

    def step(self, sim_time):
        desired = self.pending.popleft()
        accel = (self.cfg.horizontal_accel_m_s2, self.cfg.horizontal_accel_m_s2, self.cfg.vertical_accel_m_s2)
        for i in range(3):
            self.vel[i] = move_toward(self.vel[i], desired[i], accel[i] * self.dt)
            self.pos[i] += self.vel[i] * self.dt
        while self.disturbances and self.disturbances[0]["t_s"] <= sim_time:
            push = self.disturbances.pop(0)
            for i, key in enumerate(("dx_m", "dy_m", "dz_m")):
                self.pos[i] += push.get(key, 0.0)
        if self.pos[2] <= 0.0:
            self.pos[2] = 0.0
            self.vel[2] = max(0.0, self.vel[2])

    def read(self):
        """Position and velocity as the mission receives them, with telemetry noise."""
        pos = [p + self.rng.gauss(0.0, self.cfg.position_noise_m) for p in self.pos]
        vel = [v + self.rng.gauss(0.0, self.cfg.velocity_noise_m_s) for v in self.vel]
        return pos, vel

    # The mission calls these hooks too. DjiDrone in ponte.py implements them on the real drone.

    def start_takeoff(self):
        """The simulated drone climbs with the mission's own velocity controller, so there is nothing to start."""

    def start_landing(self):
        """Same for the landing."""

    def landed(self, z, vz):
        return z <= 0.02 and abs(vz) <= 0.1

    def touchdown_speed(self):
        return abs(self.vel[2])

    def problem(self):
        """Reason to land in place, or None. The simulated drone has no battery or link to lose."""
        return None

    def reference_position(self):
        """Position the summary errors are measured from: here the simulator's true position, not the noisy reading."""
        return self.pos


# Time kept for the landing when the mission reaches its time limit.
LANDING_RESERVE_S = 60.0


def run_mission(cfg, drone, out_path, environment, time_scale):
    """Fly the square with any drone that has SimulatedDrone's methods, then write the CSV log and the summary.

    The simulator and the real drone (DjiDrone, in ponte.py) run this same code: the mission reads position and
    velocity, sends velocity commands and calls the hooks for takeoff, landing and problems.
    """
    dt = 1.0 / cfg.loop_hz

    # Local coordinates: start at (0, 0); z is height above the floor.
    corners = [
        (0.0, 0.0, cfg.altitude_m),
        (cfg.side_m, 0.0, cfg.altitude_m),
        (cfg.side_m, cfg.side_m, cfg.altitude_m),
        (0.0, cfg.side_m, cfg.altitude_m),
    ]

    print(f"Square side: {cfg.side_m:.2f} m | altitude: {cfg.altitude_m:.2f} m")
    print(f"Writing CSV log to: {out_path}")
    Path(out_path).parent.mkdir(parents=True, exist_ok=True)

    drone.start_takeoff()
    (x, y, z), (vx, vy, vz) = drone.read()
    state = "TAKEOFF"
    corner_index = 0
    hold_elapsed = 0.0
    sim_time = 0.0
    landing_xy = None
    failsafe = False
    landing_started = False
    aborted = None
    vertices = []
    max_altitude_error = max_track_error = 0.0
    touchdown_speed = closing_error = None

    with open(out_path, "w", newline="", encoding="utf-8") as log_file:
        writer = csv.DictWriter(
            log_file,
            fieldnames=[
                "sim_time_s", "state", "x_m", "y_m", "z_m",
                "vx_m_s", "vy_m_s", "vz_m_s",
                "x_ref_m", "y_ref_m", "z_ref_m",
                "target_x_m", "target_y_m", "target_z_m",
                "hold_elapsed_s", "event",
            ],
        )
        writer.writeheader()

        try:
            while sim_time <= cfg.max_simulation_s:
                event = ""

                if state == "TAKEOFF":
                    target = (0.0, 0.0, cfg.altitude_m)
                elif state in ("MOVE", "HOLD"):
                    target = corners[corner_index]
                elif state == "RETURN":
                    target = (0.0, 0.0, cfg.altitude_m)
                elif state in ("LAND", "FAILSAFE"):
                    lx, ly = landing_xy if landing_xy is not None else (0.0, 0.0)
                    target = (lx, ly, 0.0)
                else:
                    break

                tx, ty, tz = target

                # Proportional position-to-velocity controller, with speed limits.
                drone.command((
                    clamp(tx - x, cfg.max_horizontal_speed_m_s),
                    clamp(ty - y, cfg.max_horizontal_speed_m_s),
                    clamp(tz - z, cfg.max_vertical_speed_m_s),
                ))
                sim_time += dt
                drone.step(sim_time)
                (x, y, z), (vx, vy, vz) = drone.read()
                ref = drone.reference_position()

                # Errors for the summary come from the reference position: in the simulator the true one, not the
                # noisy reading.
                if state in ("MOVE", "HOLD", "RETURN"):
                    max_altitude_error = max(max_altitude_error, abs(ref[2] - cfg.altitude_m))
                if state in ("MOVE", "RETURN"):
                    start = corners[corner_index - 1] if state == "MOVE" else corners[-1]
                    max_track_error = max(max_track_error, distance_to_segment(ref, start, target))

                # Reasons to give up the square and land where the drone is.
                failsafe_reason = None
                if state not in ("LAND", "FAILSAFE"):
                    failsafe_reason = drone.problem()
                    if failsafe_reason is None and (
                        z > cfg.altitude_m + 0.4
                        or not -0.5 <= x <= cfg.side_m + 0.5
                        or not -0.5 <= y <= cfg.side_m + 0.5
                    ):
                        failsafe_reason = "Safety boundary exceeded"
                    elif failsafe_reason is None and sim_time >= cfg.max_simulation_s - LANDING_RESERVE_S:
                        failsafe_reason = "Mission time limit reached"

                if failsafe_reason:
                    state = "FAILSAFE"
                    failsafe = True
                    landing_xy = (x, y)
                    hold_elapsed = 0.0
                    event = f"{failsafe_reason}; landing in place"

                elif state == "TAKEOFF" and within_tolerance(cfg, target, (x, y, z), (vx, vy, vz)):
                    state = "HOLD"
                    hold_elapsed = 0.0
                    vertices.append({"vertex": "A", "reached_s": round(sim_time, 2), "resets": 0})
                    event = "Takeoff complete; holding at corner 1"

                elif state == "MOVE" and within_tolerance(cfg, target, (x, y, z), (vx, vy, vz)):
                    state = "HOLD"
                    hold_elapsed = 0.0
                    vertices.append({"vertex": "ABCD"[corner_index], "reached_s": round(sim_time, 2), "resets": 0})
                    event = f"Reached corner {corner_index + 1}; hold started"

                elif state == "HOLD":
                    if within_tolerance(cfg, target, (x, y, z), (vx, vy, vz)):
                        hold_elapsed += dt
                    elif hold_elapsed > 0.0:
                        hold_elapsed = 0.0
                        vertices[-1]["resets"] += 1
                        event = "Hold timer reset: outside tolerance"

                    if hold_elapsed >= cfg.hold_s:
                        vertices[-1]["completed_s"] = round(sim_time, 2)
                        if corner_index < len(corners) - 1:
                            corner_index += 1
                            state = "MOVE"
                            event = f"Hold complete; moving to corner {corner_index + 1}"
                        else:
                            state = "RETURN"
                            event = "All corners complete; returning to start"

                elif state == "RETURN" and within_tolerance(cfg, target, (x, y, z), (vx, vy, vz)):
                    state = "LAND"
                    landing_xy = (0.0, 0.0)
                    event = "Returned to start; landing"

                elif state in ("LAND", "FAILSAFE") and drone.landed(z, vz):
                    touchdown_speed = drone.touchdown_speed()
                    closing_error = math.hypot(ref[0], ref[1])
                    z = 0.0
                    event = "Failsafe landing complete" if failsafe else "Landing complete"
                    state = "DONE"

                if state in ("LAND", "FAILSAFE") and not landing_started:
                    drone.start_landing()
                    landing_started = True

                writer.writerow({
                    "sim_time_s": round(sim_time, 2),
                    "state": state,
                    "x_m": round(x, 3),
                    "y_m": round(y, 3),
                    "z_m": round(z, 3),
                    "vx_m_s": round(vx, 3),
                    "vy_m_s": round(vy, 3),
                    "vz_m_s": round(vz, 3),
                    "x_ref_m": round(ref[0], 3),
                    "y_ref_m": round(ref[1], 3),
                    "z_ref_m": round(ref[2], 3),
                    "target_x_m": round(tx, 3),
                    "target_y_m": round(ty, 3),
                    "target_z_m": round(tz, 3),
                    "hold_elapsed_s": round(hold_elapsed, 2),
                    "event": event,
                })

                if event:
                    print(f"{sim_time:7.1f}s  {event}")

                if state == "DONE":
                    break

            else:
                print("Simulation time limit reached; inspect the CSV log.")

        except MissionAborted as error:
            aborted = str(error)
            state = "ABORTED"
            print(f"{sim_time:7.1f}s  Mission aborted: {aborted}")

    criteria = {
        "altitude_within_tolerance": max_altitude_error <= cfg.altitude_tolerance_m,
        "hold_60s_at_all_vertices": sum("completed_s" in v for v in vertices) == len(corners),
        "soft_touchdown": touchdown_speed is not None and touchdown_speed <= cfg.touchdown_speed_limit_m_s,
        "no_failsafe": not failsafe,
    }
    summary = {"environment": environment, "time_scale": time_scale, "final_state": state}
    if aborted:
        summary["abort_reason"] = aborted
    summary.update({
        "mission_time_s": round(sim_time, 2),
        "max_altitude_error_m": round(max_altitude_error, 3),
        "max_track_error_m": round(max_track_error, 3),
        "closing_error_m": None if closing_error is None else round(closing_error, 3),
        "touchdown_speed_m_s": None if touchdown_speed is None else round(touchdown_speed, 3),
        "vertices": vertices,
        "criteria_met": criteria,
        "config": asdict(cfg),
    })
    summary_path = Path(out_path).with_name(Path(out_path).stem + "_summary.json")
    summary_path.write_text(json.dumps(summary, indent=2), encoding="utf-8")

    holds = ", ".join(
        f"{v['vertex']} {v['completed_s'] - v['reached_s']:.1f} s ({v['resets']} resets)"
        for v in vertices if "completed_s" in v
    )
    print(f"Final state: {state}. Log saved to {out_path}")
    print(f"Holds: {holds or 'none completed'}")
    print(f"Max altitude error {max_altitude_error:.3f} m, max track error {max_track_error:.3f} m, "
          f"touchdown {summary['touchdown_speed_m_s']} m/s")
    print("Criteria met: " + ", ".join(f"{k}={'yes' if ok else 'NO'}" for k, ok in criteria.items()))
    print(f"Summary saved to {summary_path}")
    return summary


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", help="Optional JSON configuration file")
    parser.add_argument("--out", default="flight_log.csv", help="CSV log path")
    args = parser.parse_args()

    cfg = load_config(args.config)
    dt = 1.0 / cfg.loop_hz
    print("Software simulation only; no drone hardware is controlled.")
    print(f"Time scale: simulated clock, dt = {dt:.2f} s, faster than real time")
    run_mission(cfg, SimulatedDrone(cfg), args.out, "simulation", f"simulated clock, dt = {dt:.2f} s")


if __name__ == "__main__":
    main()
