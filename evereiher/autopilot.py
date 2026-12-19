#!/usr/bin/env python3
"""Evereiher autopilot: an Eve orbiter that drops an entry probe (kRPC 0.6).

The flight to Eve is the Dunamilan autopilot (github.com/toczler/ksp-dunamilan),
which is the Dunabussard autopilot flown to Duna. New here: Eve values, a
capture with the probe still attached, and the probe's release and descent.

Default invocation is read-only: it prints the vessel state, the detected phase
and the next transfer window. With --execute it flies:

  launch    wait on the pad for the transfer window, then launch to an 80 km orbit
  eject     drop the core stage, search and fly the ejection burn towards Eve
  depart    coast out of Kerbin's sphere of influence
  cruise    course corrections until the Eve periapsis is 110-250 km, coast to Eve
  capture   brake at the Eve periapsis into a ~130 x 1,000 km orbit
  probe_release  at the apoapsis lower the periapsis to 40 km, release the probe
  orbiter_raise  the orbiter raises its periapsis back to 120 km
  probe_descent  switch to the probe: heat shield first into the air, parachute
  probe_science  landed: thermometer and barometer, send home via the orbiter

Every phase is detected from the real game state, so the autopilot can be
stopped and started again at any point. Checkpoints (KSP saves) are written
before and after each risky step. --goal stops earlier: orbit, eject, arrive.
Never time-warp the landed probe (19.12.2026: a warped landed rover broke apart).
"""
from __future__ import annotations

import argparse
from contextlib import contextmanager
from dataclasses import dataclass
from datetime import datetime, timezone
import importlib.metadata
import json
import math
import os
from pathlib import Path
import signal
import socket
import time

if __package__ in (None, ""):
    import sys
    sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
    import orbits as o
    import plan_transfer as planner
else:
    from . import orbits as o
    from . import plan_transfer as planner

ROOT = Path(__file__).resolve().parent
VESSEL = "Evereiher"
PROBE_NAME = "Evereiher Probe"
PART_COUNT = 39            # on the pad, with the two launch clamps
ENGINE_COUNT = 8            # Skipper, 2 Thumpers, 4 Sepratrons, Terrier
PROBE_PARTS = 7             # TD-06 stays on the orbiter: shield, HECS, Z-200, Mk16, 2 sensors, C16-S
G0 = 9.80665

PARKING_PERIAPSIS = 80_000.0
LAUNCH_LEAD = 1800.0        # launch this long before the planner's best departure
EVE_PERIAPSIS = 130_000.0   # aim point of the course corrections (air ends at 90 km)
EVE_BAND = (110_000.0, 250_000.0)
CAPTURE_APOAPSIS = 1_000_000.0   # far below Gilly's orbit (31,500 km)
ORBIT_PERIAPSIS = 120_000.0      # the orbiter's periapsis after the probe release
SAFE_PERIAPSIS = 100_000.0       # below this the orbiter is not finished
PROBE_ENTRY_PERIAPSIS = 40_000.0 # the stack's periapsis when the probe is released
LATE_FIX_FACTOR = 3.0       # a miss fixed later costs more than the same fix now
EVE_MU, EVE_RADIUS, EVE_ATMOSPHERE = 8.1717302e12, 700_000.0, 90_000.0   # stock values, for the cost estimate
TRANSFER_STAGE_DV = 3450.0  # usable orbiter delta-v (3,757 ideal with the probe, minus margin)
UPLINK_ELEVATION = 20.0     # deg: orbiter above the probe's horizon for sending (send_probe_data)
SPHERE_LEAD = 60.0          # s at 1x before a change of sphere of influence (cross_sphere)
BURN_LEAD = 180.0           # real alignment time before ignition (small reaction wheel)
MOON_PENALTY = 100.0       # m/s added to a course through a moon's sphere of influence

# Order of the phases. A goal stops the autopilot when this phase is reached.
PHASES = ("launch", "eject", "depart", "cruise", "capture", "probe_release",
          "orbiter_raise", "probe_descent", "probe_science", "done")
GOAL_STOP = {"orbit": "eject", "eject": "depart", "arrive": "probe_release", "probe": "done"}
FLYING = ("flying", "sub_orbital", "orbiting", "escaping")


class FlightError(RuntimeError):
    pass


# --- pure functions (tested offline) -----------------------------------------

def warp_factor_for(remaining, cycle_seconds, maximum=7):
    """Leave at least five real seconds for RPC latency and rate transitions."""
    budget = max(5.0, 8.0 * cycle_seconds)
    for factor, rate in ((7, 100000), (6, 10000), (5, 1000), (4, 100),
                         (3, 50), (2, 10), (1, 5)):
        if factor <= maximum and remaining > rate * budget:
            return factor
    return 0


def coast_step(body, now, transition, target_ut):
    """Next step of Mission.coast: "done" (in Eve's sphere or at target_ut),
    "through_sphere" (warp past the next sphere change), "to_target" (plain
    warp around the Sun), or an error text. 19.12.2026, Evereiher flight 2:
    the way to Eve grazed Kerbin's sphere again right after leaving it."""
    if body == "Eve" or now >= target_ut - 1:
        return "done"
    has_exit = math.isfinite(transition) and transition > 0
    if body != "Sun":
        return "through_sphere" if has_exit else "no exit from the sphere"
    if has_exit and now + transition < target_ut:
        return "through_sphere"
    return "to_target" if math.isfinite(target_ut) else "no sphere ahead"


@dataclass(frozen=True)
class State:
    body: str
    situation: str
    stage: int
    periapsis: float
    eccentricity: float
    leaving: bool = False      # the trajectory leaves the current body's SOI into the Sun's
    apoapsis: float = 0.0
    role: str = "stack"        # stack: orbiter + probe; orbiter: probe released; probe
    probe: str | None = None   # situation of the released probe, None if there is none


def mission_phase(s: State) -> str:
    """Infer the phase from the actual vessel, never from a progress file.

    Stage numbers keep the legs apart: 4 = on the pad, 1-2 = ascent/parking
    orbit with the core attached, 0 = the orbiter on its transfer stage.
    06.12.2026 (found on Kerbolsegler's pad, same launcher): the craft file
    uses stages 5-2, but KSP closes the gap, so in the game they are 3-0 and
    the pad reports 4. All numbers here are the game's; tests/test_craft.py
    ties them to the craft file.
    """
    flying = s.situation not in ("landed", "splashed", "pre_launch")
    if s.body == "Kerbin":
        if s.situation == "pre_launch" and s.stage == 4:
            return "launch"
        if flying and s.stage in (0, 1, 2):
            # 06.12.2026 (flight 3): right after the PostBurn save kRPC briefly
            # had no next patch; a hyperbolic orbit around Kerbin leaves anyway.
            if s.leaving or s.eccentricity >= 1:
                return "depart"
            if s.periapsis > 70_000 and s.eccentricity < 1:
                return "eject"
    if s.body in ("Mun", "Minmus") and s.stage == 0 and s.situation == "escaping":
        return "depart"      # an unplanned flyby on the way out (flight 3)
    if s.body == "Sun" and s.stage == 0:
        return "cruise"
    if s.body == "Eve" and s.role == "probe":
        if s.situation in FLYING:
            return "probe_descent"
        if s.situation in ("landed", "splashed"):
            return "probe_science"
    if s.body == "Eve" and s.stage == 0 and flying:
        if s.eccentricity >= 1:
            return "capture"
        # 25 km: the stack and the orbiter come down to 40 km on purpose; much
        # lower means something went wrong, no automatic continuation.
        if s.role == "stack" and s.periapsis > 25_000:
            return "probe_release"
        if s.role == "orbiter" and 25_000 < s.periapsis < SAFE_PERIAPSIS:
            return "orbiter_raise"
        if s.role == "orbiter" and s.periapsis >= SAFE_PERIAPSIS:
            # The probe is flown from the orbiter's safe orbit; once it is down
            # (or lost), the mission is over for the orbiter.
            return "probe_descent" if s.probe in FLYING else "done"
    raise FlightError(f"No automatic continuation from {s}. "
                      "Check the vessel or load a checkpoint.")


def periapsis_after(mu, radius, speed, cos_gamma):
    """Periapsis radius of the orbit through this point (speed, flight path angle)."""
    h = radius * speed * cos_gamma
    energy = speed ** 2 / 2 - mu / radius
    e = math.sqrt(max(0.0, 1 + 2 * energy * h ** 2 / mu ** 2))
    return h ** 2 / mu / (1 + e)


def periapsis_change_dv(mu, radius, sma, target_periapsis_radius, eccentricity=None):
    """Prograde dv (negative = brake) at this radius of the orbit (sma,
    eccentricity) for a new periapsis. Without the eccentricity the point is
    taken as the apoapsis.

    19.12.2026, Eve test: the first version always assumed the apoapsis. The
    raise burn came 6 minutes after the apoapsis (r 1,623 km instead of
    1,700 km) and was planned at 2.3 m/s instead of ~60 m/s: there the
    apoapsis formula describes almost the same orbit again. Now: the real
    flight path angle, bisection on the prograde speed."""
    if eccentricity is None:
        eccentricity = abs(radius / sma - 1)
    speed = math.sqrt(mu * (2 / radius - 1 / sma))
    h = math.sqrt(mu * sma * (1 - eccentricity ** 2))
    cos_gamma = min(1.0, h / (radius * speed))
    low, high = -speed, math.sqrt(2 * mu / radius) - speed   # stays a closed orbit
    rising = periapsis_after(mu, radius, speed + high * .999, cos_gamma) > target_periapsis_radius
    for _ in range(100):
        mid = (low + high) / 2
        if (periapsis_after(mu, radius, speed + mid, cos_gamma) > target_periapsis_radius) == rising:
            high = mid
        else:
            low = mid
    return (low + high) / 2


def role_of(part_names):
    """stack / orbiter / probe from the parts of the active vessel."""
    names = set(part_names)
    if not any(n.startswith("HeatShield") for n in names):
        return "orbiter"
    return "stack" if "liquidEngine3.v2" in names else "probe"


def chute_state_from_events(active_events):
    """ModuleParachute has no state field (seen on the pad 19.12.2026); its
    active events tell: Deploy = packed, Disarm = armed, CutParachute = open."""
    events = set(active_events)
    if "CutParachute" in events:
        return "open"
    if "Disarm" in events:
        return "armed"
    if "Deploy" in events:
        return "packed"
    return "gone"


def chute_open(speed, chute_state):
    """The probe hangs on its parachute, or is down to parachute speed anyway."""
    return chute_state == "open" or speed < 40


def elevation_deg(site, sat):
    """Elevation of sat above the local horizon of site, both positions from the
    body's centre (any frame, same one), in degrees."""
    d = [b - a for a, b in zip(site, sat)]
    dn = math.sqrt(sum(x * x for x in d))
    sn = math.sqrt(sum(x * x for x in site))
    return math.degrees(math.asin(max(-1.0, min(1.0, sum(a * b for a, b in zip(site, d)) / (sn * dn)))))


def rotate_about_y(p, angle):
    """p rotated by angle (radians) about the y axis (kRPC: a body's spin axis)."""
    c, s = math.cos(angle), math.sin(angle)
    return (c * p[0] + s * p[2], p[1], -s * p[0] + c * p[2])


def first_pass(samples, min_elevation):
    """samples: (ut, elevation_deg) in time order. The first ut where the
    elevation reaches min_elevation, or None. 19.12.2026 (Evereiher flight 2e):
    the orbiter was below the probe's horizon at touchdown, the data stayed on
    the probe; the probe is woken up again for the next good pass."""
    for ut, elevation in samples:
        if elevation >= min_elevation:
            return ut
    return None


def should_stop(goal, phase):
    return PHASES.index(phase) >= PHASES.index(GOAL_STOP[goal])


def booster_separation_ready(solid_fuel, altitude, dynamic_pressure):
    # Munfalke 1: avoid the dense-air, high-load separation that destroyed the carrier.
    return solid_fuel < .1 and altitude >= 15000 and dynamic_pressure <= 8000


def fairing_jettison_ready(altitude, dynamic_pressure):
    return altitude >= 60_000 and dynamic_pressure < 50


def liquid_propellant_mass(liquid_fuel, oxidizer):
    return max(0.0, min(liquid_fuel / .9, oxidizer / 1.1) * 10.0)


def rocket_delta_v(mass, propellant, isp=345):
    if not (0 < propellant < mass) or isp <= 0:
        return 0.0
    return isp * G0 * math.log(mass / (mass - propellant))


def burn_duration(mass, thrust, isp, delta_v):
    if min(mass, thrust, isp) <= 0 or delta_v < 0:
        raise FlightError("Invalid engine data for the burn duration.")
    ve = isp * G0
    return mass * ve / thrust * (1 - math.exp(-delta_v / ve))


def burn_tolerance(delta_v):
    """Remaining delta-v at which a burn counts as done: 2 %, 0.05-0.5 m/s."""
    return min(.5, max(.05, .02 * delta_v))


def residual_is_noise(remaining, delta_v):
    """The rest of a burn whose direction no longer means much: < 10 %, >= 1 m/s."""
    return remaining < max(1.0, .1 * delta_v)


def solar_power_problem(body, panels):
    """None if the solar panels can charge, else the reason.

    panels: (deployed, energy_flow, sun_exposure) per panel.
    06.12.2026, Kerbolsegler flight 1 (same probe): the panels were never
    extended; the batteries (1,015 EC) lasted 128 days, then died. Near a
    planet (Kerbin, Eve) it may shade the panels, so only extension counts
    there; around the Sun they must also deliver power.
    """
    if not panels:
        return "no solar panels on the vessel"
    if not all(deployed for deployed, _, _ in panels):
        return "solar panels not extended"
    if body == "Sun" and sum(flow for _, flow, _ in panels) <= 0:
        return "solar panels deliver no power in sunlight"
    return None


def roll_to_face_sun(roll, sun_in_vessel):
    """Roll (degrees) that turns the panel faces (+z of the vessel frame) to the Sun.

    sun_in_vessel: direction to the Sun in the vessel's reference frame while
    the autopilot holds `roll` with the nose perpendicular to the Sun.
    07.12.2026, Dunamilan flight 1: the OX-4L panels do not track; with the Sun
    along the rocket they gave 0 EC/s. Measured with the nose on the orbit
    normal: roll 0 -> Sun (0.315, -0.008, 0.949), 2 x 1.73 EC/s; roll -18.4 ->
    (0.016, -0.008, 1.0), 2 x 1.82 EC/s; with the Sun on -z one panel is shaded.
    """
    x, _, z = sun_in_vessel
    new = roll - math.degrees(math.atan2(x, z))
    return (new + 180) % 360 - 180


def check_burn_time(now, planned_start):
    if now > planned_start + 2:
        raise FlightError(f"Maneuver missed by {now - planned_start:.1f} game seconds; "
                          "no thrust on a stale maneuver plan. Check the orbit.")


def capture_delta_v(mu, periapsis_radius, sma, target_apoapsis_radius):
    """Prograde dv (negative = brake) at periapsis to reach the target apoapsis."""
    if target_apoapsis_radius <= periapsis_radius:
        raise FlightError("Target apoapsis must be above the periapsis.")
    incoming = math.sqrt(mu * (2 / periapsis_radius - 1 / sma))
    target = math.sqrt(mu * (2 / periapsis_radius - 2 / (periapsis_radius + target_apoapsis_radius)))
    return target - incoming


@dataclass(frozen=True)
class Course:
    """Predicted arrival at Eve. periapsis is set when the trajectory enters
    Eve's sphere of influence; otherwise miss is the closest approach distance.
    v_inf: speed relative to Eve on arrival; time_to_go: seconds until then.
    flyby: name of a moon (Mun, Minmus, Gilly) whose sphere of influence the
    trajectory crosses on the way, or None."""
    periapsis: float | None = None
    miss: float | None = None
    v_inf: float | None = None
    time_to_go: float | None = None
    flyby: str | None = None
    inclination: float | None = None   # degrees, of the Eve patch


def correction_rejected(final, delta_v, cost_after, cost_before):
    """An early correction is rejected only if a real burn (>= 0.3 m/s; smaller
    ones are skipped) makes the course worse. 19.12.2026 (Evereiher flight 2,
    Correction4): periapsis 261 km, 11 km above the band, 24 days out; no burn
    was worth it (0 m/s found), which is fine: capture() fine-tunes anyway."""
    return not final and delta_v >= .3 and cost_after >= cost_before


def course_cost(course, delta_v, mu=EVE_MU, radius=EVE_RADIUS):
    """Delta-v in m/s that this course costs from now on: the burn itself plus
    the capture at Eve, plus a small penalty for a periapsis outside the band.

    06.12.2026 (Dunabussard, to Duna): the first version accepted ANY encounter. The ejection found
    a fast orbit arriving 104 days early at 2,130 m/s instead of 891 m/s, and the
    capture would have cost 1,489 m/s instead of ~650: more than the stage had.
    A miss of the target band costs about distance / time_to_go to fix later.
    It is weighted x3 (LATE_FIX_FACTOR): at exactly x1 a correction now and one
    later looked equally good, and the search never moved off 0 m/s (06.12.2026).
    Near misses and encounters use the same measure, so entering Eve's sphere
    of influence with a high periapsis is not punished more than missing it."""
    if course is None or course.v_inf is None or not math.isfinite(course.v_inf):
        return math.inf
    low, high = EVE_BAND
    periapsis, tie_break = EVE_PERIAPSIS, 0.0    # outside the band: it gets corrected to this
    if course.periapsis is not None:
        offset = max(0.0, low - course.periapsis, course.periapsis - high)
        if offset == 0:
            periapsis = course.periapsis
            tie_break = abs(periapsis - EVE_PERIAPSIS) / 10_000.0
    else:
        offset = course.miss
    fix = LATE_FIX_FACTOR * offset / max(course.time_to_go or 0.0, o.KERBIN_DAY) + tie_break
    if course.periapsis is not None and course.periapsis < low:
        # Too low is not just "a bit off": it means air (Eve's ends at 90 km) or
        # the ground. 1 m/s per km, however far away Duna still was (06.12.2026:
        # a 0.8 m/s correction aimed at 48 km because the time-scaled term was tiny).
        fix += (low - course.periapsis) / 1000.0
    # No plane penalty: Dunamilan needed a polar orbit, Evereiher takes any plane.
    if course.flyby:
        # 06.12.2026 (Dunabussard flight 2): an Ike flyby bent the arrival after the capture
        # was planned; the warp stopped at Gilly's border and the burn no longer fit.
        # Flight 3: the ejection passed the Mun and left Kerbin far too fast.
        # Steering past a moon costs a few m/s at most.
        fix += MOON_PENALTY
    sma = -mu / max(course.v_inf, 1.0) ** 2
    capture = -capture_delta_v(mu, radius + periapsis, sma, radius + max(CAPTURE_APOAPSIS, periapsis + 50_000))
    return abs(delta_v) + capture + fix


def compass_search(evaluate, start, steps, max_evals=500):
    """Derivative-free minimisation: try +-step on every axis, shrink when stuck.

    `steps` is a list of step sizes, each a number (all axes) or a tuple per axis.
    Returns (best point, best score, evaluations)."""
    best_x = tuple(float(x) for x in start)
    best = evaluate(best_x)
    evals = 1
    for step in steps:
        sizes = step if isinstance(step, (tuple, list)) else (step,) * len(best_x)
        improved = True
        while improved and evals < max_evals:
            improved = False
            for axis, size in enumerate(sizes):
                for sign in (1, -1):
                    if evals >= max_evals:
                        break
                    x = list(best_x)
                    x[axis] += sign * size
                    x = tuple(x)
                    score = evaluate(x)
                    evals += 1
                    if score < best:
                        best, best_x, improved = score, x, True
                        break
    return best_x, best, evals


@contextmanager
def flight_lock(path: Path):
    """Protect against two instances of THIS script; other autopilots must be off."""
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("a+") as file:
        if os.name == "nt":
            import msvcrt
            file.seek(0)
            try:
                msvcrt.locking(file.fileno(), msvcrt.LK_NBLCK, 1)
            except OSError as exc:
                raise FlightError("Another Evereiher autopilot is already running.") from exc
            try:
                yield
            finally:
                file.seek(0)
                msvcrt.locking(file.fileno(), msvcrt.LK_UNLCK, 1)
            return
        import fcntl
        try:
            fcntl.flock(file, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError as exc:
            raise FlightError("Another Evereiher autopilot is already running.") from exc
        try:
            yield
        finally:
            fcntl.flock(file, fcntl.LOCK_UN)


# --- the mission -----------------------------------------------------------------

class Mission:
    def __init__(self, conn, log_path: Path | None = None):
        self.conn = conn
        self.sc = conn.space_center
        self.v = self.sc.active_vessel
        self.log_path = log_path
        self.last_report = 0.0
        self.last_stage = -math.inf
        self.session = datetime.now().strftime("%Y%m%d-%H%M%S")
        self.checkpoint_number = 0
        self.wait_for_window = True
        self.launch_at = None       # --launch-at: UT chosen by the user
        if self.v.name not in (VESSEL, PROBE_NAME):
            raise FlightError(f"Expected {VESSEL!r} or {PROBE_NAME!r}, active vessel is {self.v.name!r}.")

    # -- logging ---------------------------------------------------------------
    def emit(self, event, **fields):
        row = {"time": datetime.now(timezone.utc).isoformat(), "event": event, **fields}
        print(json.dumps(row, ensure_ascii=False), flush=True)
        if self.log_path:
            with self.log_path.open("a", encoding="utf-8") as file:
                file.write(json.dumps(row, ensure_ascii=False) + "\n")

    def snapshot(self):
        v = self.v
        f = v.flight(v.orbit.body.reference_frame)
        return dict(body=v.orbit.body.name, situation=v.situation.name,
                    stage=v.control.current_stage, ut=self.sc.ut, date=o.calendar(self.sc.ut),
                    altitude=f.mean_altitude, altitude_agl=f.surface_altitude,
                    speed=f.speed, vertical_speed=f.vertical_speed,
                    apoapsis=v.orbit.apoapsis_altitude, periapsis=v.orbit.periapsis_altitude,
                    mass=v.mass, electricity=v.resources.amount("ElectricCharge"),
                    reserve_dv=self.reserve(), throttle=v.control.throttle)

    def report(self, force=False):
        if force or time.monotonic() - self.last_report >= 5:
            self.emit("telemetry", **self.snapshot())
            self.last_report = time.monotonic()

    def save(self, label):
        self.checkpoint_number += 1
        name = f"Evereiher-auto-{self.session}-{self.checkpoint_number:02d}-{label}"
        self.sc.save(name)
        self.emit("checkpoint", name=name, **self.snapshot())

    # -- state -----------------------------------------------------------------
    @staticmethod
    def patch(orbit, body_name, limit=6):
        """First orbit patch around this body on the predicted trajectory."""
        for _ in range(limit):
            if orbit is None:
                return None
            if orbit.body.name == body_name:
                return orbit
            orbit = orbit.next_orbit
        return None

    def state(self):
        orbit = self.v.orbit
        leaving = False
        if orbit.body.name == "Kerbin":
            following = orbit.next_orbit
            leaving = following is not None and following.body.name == "Sun"
        role = role_of(p.name for p in self.v.parts.all)
        probe = None
        if role == "orbiter" and orbit.body.name == "Eve":
            found = self.probe_vessel()
            probe = found.situation.name if found is not None else None
        return State(orbit.body.name, self.v.situation.name, self.v.control.current_stage,
                     orbit.periapsis_altitude, orbit.eccentricity, leaving,
                     orbit.apoapsis_altitude, role, probe)

    def next_window(self, start_ut=None):
        system = planner.system_from_space_center(self.sc)
        windows, _ = planner.find_windows(system, "Kerbin", "Eve", 1, start_ut=start_ut)
        if not windows:
            raise FlightError("The planner found no transfer window.")
        return windows[0]

    def plan_launch(self, launch_at=None):
        """(launch UT, window). Default: the planner's cheapest date. With a date
        from the user: the best departure from that date on, if it is still in a
        window and the transfer stage can afford it."""
        best = self.next_window()
        if launch_at is None:
            return best.depart_ut - LAUNCH_LEAD, best
        if launch_at < self.sc.ut - 60:
            raise FlightError(f"{o.calendar(launch_at)} is in the past "
                              f"(now {o.calendar(self.sc.ut)}).")
        window = self.next_window(start_ut=launch_at + LAUNCH_LEAD)
        late = window.depart_ut - (launch_at + LAUNCH_LEAD)
        if late > o.KERBIN_DAY:
            raise FlightError(
                f"No transfer from {o.calendar(launch_at)}: the next window departs "
                f"{o.calendar(window.depart_ut)} ({late / o.KERBIN_DAY:.0f} days later). "
                f"Cheapest launch: {o.calendar(best.depart_ut - LAUNCH_LEAD)}.")
        need = window.eject_dv + window.capture_circular_dv + 100
        if need > TRANSFER_STAGE_DV:
            raise FlightError(
                f"Launching {o.calendar(launch_at)} needs about {need:,.0f} m/s from the "
                f"transfer stage, it has about {TRANSFER_STAGE_DV:,.0f}. "
                f"Cheapest launch: {o.calendar(best.depart_ut - LAUNCH_LEAD)}.")
        self.emit("launch_date_check", launch=o.calendar(launch_at),
                  extra_dv=window.total_dv - best.total_dv,
                  flight_days=window.flight_days, arrive=o.calendar(window.arrive_ut))
        return launch_at, window

    def guard(self, deadline=None, require_power=True):
        if self.sc.active_vessel != self.v:
            raise FlightError("Active vessel changed; autopilot stopped.")
        if deadline is not None and time.monotonic() > deadline:
            raise FlightError("Flight phase time limit exceeded.")
        if require_power and self.v.resources.amount("ElectricCharge") < 3:
            raise FlightError("Electric charge below 3 units.")

    def module_fields(self, module_name, field_name):
        """(part, PartField) for every module of that name with that field.
        06.12.2026: was called but missing (found by a static check)."""
        for part in self.v.parts.all:
            for module in part.modules:
                if module.name == module_name:
                    for field in module.field_list:
                        if field.name == field_name:
                            yield part, field

    # -- staging and propellant ------------------------------------------------
    def _activate_stage(self, expected):
        """One command, then acknowledge the new stage. No policy on which stage."""
        self.guard()
        if self.v.control.current_stage != expected:
            raise FlightError(f"Staging refused: expected {expected}, "
                              f"current {self.v.control.current_stage}.")
        if time.monotonic() - self.last_stage < 2:
            raise FlightError("Staging events too close together.")
        self.v.control.activate_next_stage()
        self.last_stage = time.monotonic()
        deadline = time.monotonic() + 6
        while self.v.control.current_stage == expected:
            self.guard(deadline)
            time.sleep(.1)
        time.sleep(1)
        if self.v.control.current_stage != expected - 1:
            raise FlightError("Unexpected extra staging; check autostage.")
        self.emit("stage", old=expected, new=expected - 1)

    def stage(self, expected):
        """Launcher staging only; the orbiter never drops its transfer stage."""
        if expected <= 0:
            raise FlightError(f"Staging {expected} refused here.")
        self._activate_stage(expected)

    def can_stage(self):
        return time.monotonic() - self.last_stage > 2.5

    def stage_resource(self, decouple_stage, resource):
        return sum(p.resources.amount(resource) for p in self.v.parts.all
                   if p.decouple_stage == decouple_stage)

    def reserve(self):
        """Delta-v left in the stage that is burning now."""
        stage = self.v.control.current_stage
        group = {2: 0, 1: 0, 0: -1}.get(stage)     # the orbiter keeps its transfer stage
        if group is None:
            return 0.0
        prop = liquid_propellant_mass(self.stage_resource(group, "LiquidFuel"),
                                      self.stage_resource(group, "Oxidizer"))
        return rocket_delta_v(self.v.mass, prop, 320 if group == 2 else 345)

    # -- attitude and time warp --------------------------------------------------
    def align(self, reference_frame, direction, timeout=150, roll=math.nan):
        a = self.v.auto_pilot
        self.v.control.sas = False
        a.reference_frame = reference_frame
        a.target_direction = direction
        a.target_roll = roll          # nan = roll free (always set: kRPC keeps it)
        a.engaged = True  # kRPC 0.6: not the old engage() method
        deadline = time.monotonic() + timeout
        while a.error > 3:
            self.guard(deadline)
            time.sleep(.1)

    def stop_warp(self, timeout=15):
        """A requested factor of zero is not an acknowledgement of actual 1x."""
        self.v.control.throttle = 0
        self.sc.rails_warp_factor = 0
        if self.sc.physics_warp_factor != 0:
            self.sc.physics_warp_factor = 0
        deadline = time.monotonic() + timeout
        stable_since = None
        while True:
            now = time.monotonic()
            rate = self.sc.warp_rate
            if math.isfinite(rate) and abs(rate - 1) < .01:
                if stable_since is None:
                    stable_since = now
                if now - stable_since >= .3:
                    return
            else:
                stable_since = None
            if now > deadline:
                raise FlightError("Time warp did not confirm 1x; maneuver not started.")
            time.sleep(.05)

    def warp(self, target_ut, expected_body, timeout=900, stop_altitude=None):
        """Rails warp until target_ut, a change of sphere of influence, or (when
        stop_altitude is given) a descent below that altitude."""
        v = self.v
        v.control.throttle = 0
        v.auto_pilot.engaged = False
        self.stop_warp()
        deadline = time.monotonic() + timeout
        cycle = .2
        next_report = time.monotonic()
        self.emit("warp_start", target_ut=target_ut, ut=self.sc.ut,
                  expected_body=expected_body, until=o.calendar(target_ut))
        try:
            while True:
                tick = time.monotonic()
                self.guard(deadline)
                body = v.orbit.body
                if body.name != expected_body:
                    break
                ut = self.sc.ut
                remaining = target_ut - ut
                on_ground = v.situation.name in ("landed", "splashed", "pre_launch")
                if not on_ground:
                    f = v.flight(body.reference_frame)
                    altitude = f.mean_altitude
                    if body.has_atmosphere and altitude < body.atmosphere_depth + 1000:
                        raise FlightError("No rails warp inside the atmosphere.")
                    if stop_altitude is not None:
                        if altitude < stop_altitude:
                            break
                        sinking = -f.vertical_speed
                        if sinking > 1:
                            remaining = min(remaining, (altitude - stop_altitude) / sinking)
                if remaining <= .5:
                    break
                factor = warp_factor_for(remaining, cycle, self.sc.maximum_rails_warp_factor)
                if self.sc.rails_warp_factor != factor:
                    self.sc.rails_warp_factor = factor
                if tick >= next_report:
                    self.emit("warp_progress", ut=ut, remaining=remaining, factor=factor,
                              actual_rate=self.sc.warp_rate, cycle_seconds=cycle)
                    next_report = tick + 5
                time.sleep(.05)
                cycle = max(cycle, time.monotonic() - tick)
        finally:
            self.stop_warp()
            ut = self.sc.ut
            self.emit("warp_end", target_ut=target_ut, ut=ut, date=o.calendar(ut),
                      overshoot=max(0.0, ut - target_ut), body=v.orbit.body.name)

    # -- maneuvers -----------------------------------------------------------------
    def burn(self, node, target_reached=None, guard_periapsis=True):
        """Run _burn; on any error remove the node, so a restart does not find it.
        06.12.2026 (flight 2): an alignment timeout before ignition left the
        capture node behind; it had to be removed by hand."""
        try:
            return self._burn(node, target_reached, guard_periapsis)
        except BaseException:
            self.v.control.throttle = 0
            try:
                node.remove()
            except Exception:
                pass
            raise

    def _burn(self, node, target_reached, guard_periapsis):
        """Execute a maneuver node with the active engine. Returns False when the
        burn had to be cut short because the periapsis dropped towards the air."""
        v = self.v
        v.control.throttle = 0
        dv = node.delta_v
        available = self.reserve()
        if dv + 5 > available:
            raise FlightError(f"Maneuver {dv:.1f} m/s exceeds the stage reserve "
                              f"({available:.0f} m/s).")
        duration = burn_duration(v.mass, v.available_thrust, v.specific_impulse, dv)
        start = node.ut - duration / 2
        if start < self.sc.ut + 20:
            raise FlightError("Maneuver time too close or past; replan.")
        self.emit("burn_start", delta_v=dv, duration=duration, at=o.calendar(start))
        if start - BURN_LEAD > self.sc.ut + 1:
            self.warp(start - BURN_LEAD, v.orbit.body.name)
        self.align(node.reference_frame, (0, 1, 0))
        # Aligned early (the reaction wheel is small); the rest of the wait in
        # warp, which freezes the attitude, then a quick check. Saves ~2.5 real
        # minutes per burn.
        if start - self.sc.ut > 45:
            self.warp(start - 30, v.orbit.body.name)
            self.align(node.reference_frame, (0, 1, 0), timeout=25)
        now = self.sc.ut
        check_burn_time(now, start)
        deadline = time.monotonic() + duration * 3 + BURN_LEAD + 60
        while self.sc.ut < start:
            self.guard(deadline)
            time.sleep(.1)
        self.stop_warp()
        check_burn_time(self.sc.ut, start)
        self.emit("ignition", ut=self.sc.ut, alignment_error=v.auto_pilot.error)
        body = v.orbit.body
        safe_periapsis = None
        if guard_periapsis and body.has_atmosphere:
            safe_periapsis = body.atmosphere_depth + 5000
            if v.orbit.periapsis_altitude < safe_periapsis:
                safe_periapsis = None
        minimum = node.remaining_delta_v
        # 06.12.2026: a fixed 0.5 m/s stop left most of a 0.8 m/s correction
        # unburned (planned Eve pass 48 km, flown 480 km). Scale with the burn.
        tolerance = burn_tolerance(dv)
        cut_short = False
        try:
            while node.remaining_delta_v > tolerance:
                self.guard(deadline)
                remaining = node.remaining_delta_v
                if target_reached is not None and target_reached():
                    self.emit("burn_target_reached", remaining_delta_v=remaining,
                              periapsis=v.orbit.periapsis_altitude)
                    break
                if remaining > minimum + 3 and minimum < 10:
                    raise FlightError("Remaining delta-v rising again; thrust stopped, check the orbit.")
                minimum = min(minimum, remaining)
                if v.available_thrust < 1 or not any(e.active and e.has_fuel for e in v.parts.engines):
                    raise FlightError("Engine out of fuel; no automatic staging.")
                error = v.auto_pilot.error
                if not math.isfinite(error) or error > 10:
                    v.control.throttle = 0
                    if residual_is_noise(remaining, dv):
                        # 06.12.2026: the last tenths of a 4.3 m/s correction swing
                        # in all directions; that is the end of the burn, not a fault.
                        self.emit("burn_residual_left", remaining_delta_v=remaining,
                                  alignment_error=error)
                        break
                    raise FlightError(f"Alignment lost during the burn ({error:.1f}°).")
                if safe_periapsis is not None and v.orbit.periapsis_altitude < safe_periapsis:
                    self.emit("burn_cut_short", periapsis=v.orbit.periapsis_altitude,
                              remaining_delta_v=remaining)
                    cut_short = True
                    break
                acceleration = v.available_thrust / v.mass
                v.control.throttle = min(1, max(.015, remaining / (acceleration * 2)))
                self.report()
                time.sleep(.08)
        finally:
            v.control.throttle = 0
        node.remove()
        if cut_short:
            return False
        self.save("PostBurn")
        return True

    @staticmethod
    def moon_on_the_way(orbit):
        """First moon whose sphere of influence the patches enter before the Eve
        periapsis (Mun or Minmus on the way out, Gilly on the way in), or None."""
        start = orbit.body.name
        patch = orbit
        for _ in range(8):
            patch = patch.next_orbit
            if patch is None:
                return None
            name = patch.body.name
            if name not in (start, "Kerbin", "Sun", "Eve"):
                return name
            if name == "Eve":
                after = patch.next_orbit
                if after is not None and after.body.name not in ("Sun", "Eve"):
                    return after.body.name
                return None
        return None

    def trajectory(self, orbit):
        """Predicted arrival at Eve (Course), or None if Kerbin is never left."""
        eve_body = self.sc.bodies["Eve"]
        flyby = self.moon_on_the_way(orbit)
        eve = self.patch(orbit, "Eve")
        if eve is not None:
            v_inf = math.sqrt(eve_body.gravitational_parameter / -eve.semi_major_axis) \
                if eve.semi_major_axis < 0 else 0.0
            if orbit.body.name == "Eve":
                time_to_go = orbit.time_to_periapsis
            else:            # time until the patch before Eve ends at Eve's SOI
                before = orbit
                while before.next_orbit is not None and before.next_orbit.body.name != "Eve":
                    before = before.next_orbit
                time_to_go = before.time_to_soi_change
            return Course(periapsis=eve.periapsis_altitude, v_inf=v_inf, time_to_go=time_to_go,
                          flyby=flyby, inclination=math.degrees(eve.inclination))
        sun = self.patch(orbit, "Sun")
        if sun is None:
            return None
        frame = self.sc.bodies["Sun"].non_rotating_reference_frame
        t = sun.time_of_closest_approach(eve_body.orbit)
        miss = sun.distance_at_closest_approach(eve_body.orbit)

        def velocity(o_):
            a, b = o_.position_at(t - 60, frame), o_.position_at(t + 60, frame)
            return [(y - x) / 120 for x, y in zip(a, b)]
        relative = [x - y for x, y in zip(velocity(sun), velocity(eve_body.orbit))]
        return Course(miss=miss, v_inf=math.sqrt(sum(c * c for c in relative)),
                      time_to_go=t - self.sc.ut, flyby=flyby)

    @staticmethod
    def describe(course):
        if course is None:
            return {"course": "stays at Kerbin"}
        return {"eve_periapsis": course.periapsis, "miss_distance": course.miss,
                "v_inf": course.v_inf, "flyby": course.flyby,
                "capture_dv": course_cost(course, 0)}

    # -- phases ---------------------------------------------------------------------
    def launch(self):
        v = self.v
        if v.situation.name != "pre_launch" or v.control.current_stage != 4:
            raise FlightError("Launch only from the unchanged launch pad, stage 4.")
        if len(v.parts.all) != PART_COUNT or len(v.parts.engines) != ENGINE_COUNT:
            raise FlightError(f"Evereiher build: {len(v.parts.all)} parts / "
                              f"{len(v.parts.engines)} engines, expected {PART_COUNT} / {ENGINE_COUNT}.")
        names = [p.name for p in v.parts.all]
        if names.count("RelayAntenna5") != 1 or names.count("SurfAntenna") != 1:
            raise FlightError("Expected the RA-2 relay dish and the probe's C16-S.")
        sepratrons = [p for p in v.parts.all if p.name == "sepMotor1"]
        if (len(sepratrons) != 4
                or any(p.stage != 2 or p.decouple_stage != 2
                       or p.resources.amount("SolidFuel") < 7.9 for p in sepratrons)):
            raise FlightError("Expected four full Sepratrons on the boosters in stage 2.")
        if (v.resources.amount("LiquidFuel") < 3230 or v.resources.amount("Oxidizer") < 3950
                or v.resources.amount("SolidFuel") < 1670):
            raise FlightError("Launch tanks are not full.")
        launch_ut, window = self.plan_launch(self.launch_at)
        self.emit("transfer_window", depart=o.calendar(window.depart_ut),
                  arrive=o.calendar(window.arrive_ut), flight_days=window.flight_days,
                  eject_dv=window.eject_dv, capture_dv=window.capture_circular_dv,
                  launch=o.calendar(launch_ut), wait_days=(launch_ut - self.sc.ut) / o.KERBIN_DAY)
        if launch_ut > self.sc.ut + 60:
            if not self.wait_for_window:
                self.emit("launch_now", note="--launch-now: the ejection must wait in orbit")
            else:
                self.save("PadWait")
                self.warp(launch_ut, "Kerbin", timeout=900)
        self.save("PreLaunch")
        self.ascend()

    def verify_parts(self, expected):
        if set(self.v.parts.all) != expected:
            self.v.control.throttle = 0
            raise FlightError("Unexpected part loss during the ascent; flight stopped.")

    def ascend(self):
        """Munfalke 1 ascent profile, plus the payload fairing above 60 km."""
        v = self.v
        self.align(v.surface_reference_frame, (1, 0, 0), timeout=35)
        v.control.rcs = False
        v.control.throttle = 1
        self.stage(4)
        carrier_parts = set(p for p in v.parts.all if p.decouple_stage != 2)
        f = v.flight(v.orbit.body.reference_frame)
        deadline = time.monotonic() + 1100
        expected = 3
        while v.orbit.periapsis_altitude < PARKING_PERIAPSIS:
            self.guard(deadline)
            stage = v.control.current_stage
            if stage != expected:
                raise FlightError("External staging detected; flight stopped.")
            alt, q = f.mean_altitude, f.dynamic_pressure
            core_dry = self.stage_resource(0, "LiquidFuel") < .2
            if stage == 3 and self.can_stage() and booster_separation_ready(
                    sum(p.resources.amount("SolidFuel") for p in v.parts.all
                        if p.name == "solidBooster1-1"), alt, q):
                expected = 2   # set BEFORE the RPC; no duplicate commands
                self.stage(3)
                self.verify_parts(carrier_parts)
            elif stage == 2 and self.can_stage() and (fairing_jettison_ready(alt, q) or core_dry):
                expected = 1
                self.stage(2)
            elif stage == 1 and self.can_stage() and core_dry:
                expected = 0
                v.control.throttle = 0
                self.stage(1)       # core off, transfer Terrier takes over
                v.control.throttle = 1
            if expected in (2, 1):
                self.verify_parts(carrier_parts)
            vs = f.vertical_speed
            apo, tta = v.orbit.apoapsis_altitude, v.orbit.time_to_apoapsis
            if alt < 1000:
                pitch = 90
            elif alt < 10000:
                pitch = 90 - 45 * (alt - 1000) / 9000
            elif alt < 40000:
                pitch = 45 - 35 * (alt - 10000) / 30000
            else:
                pitch = max(-5, min(20, (45 - tta) * .7))
            # Munfalke 26.09.2026: time_to_apoapsis jumps to the next lap after
            # passing the apoapsis; only coast while really still climbing.
            coasting = apo > 100000 and vs > 0 and tta > 45
            throttle = 0 if coasting else 1
            if apo > 100000 and not coasting:
                pitch = max(-10, min(15, (20 - min(tta, 45)) * .6))
            v.auto_pilot.target_pitch_and_heading(pitch, 90)
            v.control.throttle = throttle
            if alt > 5000 and vs < -150:
                raise FlightError("Ascent failed: descending too fast.")
            self.report()
            time.sleep(.15)
        v.control.throttle = 0
        if v.control.current_stage == 2:
            time.sleep(2.5)
            self.stage(2)
        # No deploy_antennas here: the RA-2 is fixed, and the probe's C16-S must
        # stay folded until the probe has landed (it breaks in the air).
        self.extend_solar_panels()
        self.save("KerbinOrbit")

    def deploy_antennas(self, deployed):
        for antenna in self.v.parts.antennas:
            if antenna.deployable and antenna.deployed != deployed:
                antenna.deployed = deployed
                self.emit("antenna", part=antenna.part.title, deployed=deployed)

    def face_sun(self, until_ut=None):
        """Around the Sun: nose on the orbit normal (always perpendicular to the
        Sun), rolled so the fixed panels face the Sun at the middle of the coming
        warp (the attitude stays frozen on rails). See roll_to_face_sun."""
        v = self.v
        if v.orbit.body.name != "Sun":
            return
        sun = v.orbit.body
        rf = sun.non_rotating_reference_frame
        now = self.sc.ut
        mid = now if until_ut is None else now + max(0.0, until_ut - now) / 2
        pos, vel = v.position(rf), v.velocity(rf)
        normal = (pos[1] * vel[2] - pos[2] * vel[1], pos[2] * vel[0] - pos[0] * vel[2],
                  pos[0] * vel[1] - pos[1] * vel[0])
        size = math.sqrt(sum(c * c for c in normal))
        normal = tuple(c / size for c in normal)
        to_sun = tuple(-c for c in v.orbit.position_at(mid, rf))
        roll = 0.0
        for _ in range(4):
            self.align(rf, normal, timeout=120, roll=roll)
            deadline = time.monotonic() + 60
            while v.auto_pilot.roll_error > 1:
                self.guard(deadline)
                time.sleep(.1)
            new = roll_to_face_sun(roll, self.sc.transform_direction(to_sun, rf, v.reference_frame))
            if abs((new - roll + 180) % 360 - 180) < 1:
                break
            roll = new
        self.emit("sun_facing", roll=roll, until=o.calendar(mid if until_ut is None else until_ut),
                  sun_in_vessel=self.sc.transform_direction(to_sun, rf, v.reference_frame))

    def extend_solar_panels(self):
        """Extend every panel and confirm it charges (see solar_power_problem)."""
        panels = self.v.parts.solar_panels
        for panel in panels:
            if panel.deployable and not panel.deployed:
                panel.deployed = True
                self.emit("solar_panel", part=panel.part.title, deployed=True)
        self.face_sun()
        deadline = time.monotonic() + 15
        while True:
            readings = [(p.deployed, p.energy_flow, p.sun_exposure) for p in panels]
            problem = solar_power_problem(self.v.orbit.body.name, readings)
            if problem is None or time.monotonic() > deadline:
                break
            time.sleep(.5)
        self.emit("solar_power", flow=sum(r[1] for r in readings),
                  exposure=[r[2] for r in readings],
                  electricity=self.v.resources.amount("ElectricCharge"))
        if problem:
            raise FlightError(f"Power: {problem}.")

    def eject(self):
        v = self.v
        if v.orbit.periapsis_altitude <= 70_000:
            raise FlightError("The ejection needs a safe Kerbin orbit.")
        window = self.next_window()
        wait = window.depart_ut - self.sc.ut
        if wait > o.KERBIN_DAY:
            raise FlightError(f"The transfer window opens in {wait / o.KERBIN_DAY:.0f} days. "
                              "Time warp in low orbit is too slow for that; "
                              "launch from the pad with the default window wait.")
        if v.control.current_stage == 2:
            self.stage(2)
            time.sleep(2.5)
        if v.control.current_stage == 1:
            v.control.throttle = 0
            self.save("PreCoreSeparation")
            self.stage(1)          # core off in orbit, transfer Terrier ready
        if v.control.current_stage != 0:
            raise FlightError("Expected the transfer stage (stage 0) for the ejection.")
        need = window.eject_dv + window.capture_circular_dv + 100
        if self.reserve() < need:
            raise FlightError(f"Transfer stage reserve {self.reserve():.0f} m/s, "
                              f"needed about {need:.0f} m/s.")
        self.save("PreEjection")
        self.sc.target_body = self.sc.bodies["Eve"]
        for attempt in range(3):
            node = self.plan_ejection(window)
            if self.burn(node):
                break
            self.emit("ejection_retry", attempt=attempt + 1)
        else:
            raise FlightError("Ejection not completed after several partial burns.")
        course = self.trajectory(v.orbit)
        self.emit("ejection_done", **self.describe(course))
        if course is None:
            raise FlightError("The trajectory does not leave Kerbin; check the orbit.")
        self.save("KerbinEjection")

    def plan_ejection(self, window):
        v = self.v
        orbit = v.orbit
        mu = orbit.body.gravitational_parameter
        seed = o.burn_from_circular(window.v_inf_depart, mu, orbit.semi_major_axis)
        period = orbit.period
        earliest = self.sc.ut + BURN_LEAD + 240
        node = v.control.add_node(earliest, prograde=seed)
        deadline = time.monotonic() + 300

        def evaluate(x):
            ut, prograde = x
            if ut < earliest or prograde <= 0:
                return math.inf
            self.guard(deadline)
            node.ut, node.prograde = ut, prograde
            time.sleep(.02)
            return course_cost(self.trajectory(node.orbit), prograde)

        try:
            best = None
            for i in range(73):
                for factor in (.94, .98, 1.0, 1.02, 1.06, 1.1):
                    x = (earliest + 1.2 * period * i / 72, seed * factor)
                    score = evaluate(x)
                    if best is None or score < best[1]:
                        best = (x, score)
            if not math.isfinite(best[1]):
                raise FlightError("No ejection towards the Sun found; no thrust applied.")
            x, score, evals = compass_search(
                evaluate, best[0],
                [(period / 72, 20), (period / 300, 5), (period / 1200, 1), (period / 4800, .2)],
                max_evals=400)
            node.ut, node.prograde = x
            time.sleep(.05)
            self.emit("ejection_plan", delta_v=node.delta_v, at=o.calendar(node.ut),
                      evaluations=evals, **self.describe(self.trajectory(node.orbit)))
        except BaseException:
            node.remove()
            raise
        return node

    def cross_sphere(self):
        """Warp to SPHERE_LEAD seconds before the next change of sphere of
        influence, then cross it at 1x.

        19.12.2026 (Evereiher flight 2): crossed during time warp ("On-Rails SOI
        Transition" in KSP's log), the exit from Kerbin's sphere left a broken
        state: right after the exit the vessel jumped 1.1 Mm back towards
        Kerbin along Kerbin's velocity and re-entered its sphere, again and
        again (6 times), until the save was reloaded. The same exit crossed at
        1x was clean (distance to Kerbin kept growing at 926 m/s)."""
        v = self.v
        body = v.orbit.body.name
        transition = v.orbit.time_to_soi_change
        if not math.isfinite(transition) or transition <= 0:
            raise FlightError(f"No valid exit from {body}'s sphere of influence.")
        if transition > SPHERE_LEAD:
            self.warp(self.sc.ut + transition - SPHERE_LEAD, body)
        self.stop_warp()
        deadline = time.monotonic() + 2 * SPHERE_LEAD + 60
        while v.orbit.body.name == body:
            self.guard(deadline)
            time.sleep(.5)
        time.sleep(2)
        self.emit("sphere_change", from_body=body, to_body=v.orbit.body.name, ut=self.sc.ut)

    def depart(self):
        """Warp out to the Sun, through a moon's sphere of influence if need be."""
        for _ in range(3):
            body = self.v.orbit.body.name
            if body == "Sun":
                break
            self.cross_sphere()
        if self.v.orbit.body.name != "Sun":
            raise FlightError("Kerbin's sphere of influence was not left.")
        self.save("SunCruise")

    def correct_course(self, label, final=False):
        """Lower the total delta-v (correction + capture). Logs the course before
        and after. Early corrections only have to improve the course (fine-tuning
        is cheaper later); the final one, inside Eve's sphere of influence, must
        put the periapsis into EVE_BAND."""
        v = self.v
        before = self.trajectory(v.orbit)
        if before is not None and before.periapsis is not None and not before.flyby \
                and EVE_BAND[0] < before.periapsis < EVE_BAND[1]:
            self.emit("course_ok", label=label, **self.describe(before))
            return
        node = v.control.add_node(self.sc.ut + BURN_LEAD + 240)
        deadline = time.monotonic() + 300

        def evaluate(x):
            self.guard(deadline)
            node.prograde, node.radial, node.normal = x
            time.sleep(.02)
            return course_cost(self.trajectory(node.orbit), math.sqrt(sum(c * c for c in x)))

        try:
            x, score, evals = compass_search(evaluate, (0, 0, 0), (50, 20, 5, 1, .2), max_evals=600)
            node.prograde, node.radial, node.normal = x
            time.sleep(.05)
            after = self.trajectory(node.orbit)
            self.emit("course_correction", label=label, delta_v=node.delta_v, evaluations=evals,
                      before=self.describe(before), **self.describe(after))
            if final and after is not None and after.flyby:
                raise FlightError(f"No course correction avoids {after.flyby} before the capture.")
            if final and (after is None or after.periapsis is None
                          or not EVE_ATMOSPHERE + 5_000 < after.periapsis < EVE_BAND[1] + 100_000):
                raise FlightError("No course correction to a safe Eve pass found.")
            if correction_rejected(final, node.delta_v, course_cost(after, node.delta_v),
                                   course_cost(before, 0)):
                raise FlightError("No course correction improves the course.")
        except BaseException:
            node.remove()
            raise
        if node.delta_v < .3:
            node.remove()               # not worth a burn; the band check above was close
        else:
            self.burn(node, guard_periapsis=False)
        after = self.trajectory(v.orbit)
        if final and (after is None or after.periapsis is None or after.periapsis < 40_000):
            raise FlightError("Course after the correction is not safe; no further warp.")
        if after is None:
            raise FlightError("No course after the correction; no further warp.")
        self.save(label)

    def coast(self, target_ut):
        """Rails warp in the Sun's sphere until target_ut (math.inf: until Eve's
        sphere is reached), passing through any sphere on the way.

        19.12.2026 (Evereiher flight 2): 4 minutes after leaving Kerbin's
        sphere the trajectory towards Eve grazed it again for about 40 minutes
        (radius 83.5 -> 83.1 Mm, SOI 84.16 Mm). A warp that expects the Sun
        stops at once there, so all four corrections ran back to back inside
        Kerbin's sphere."""
        for _ in range(8):
            body = self.v.orbit.body.name
            transition = self.v.orbit.time_to_soi_change
            step = coast_step(body, self.sc.ut, transition, target_ut)
            if step == "done":
                return
            if step == "through_sphere":
                self.face_sun(self.sc.ut + transition)
                self.cross_sphere()
            elif step == "to_target":
                self.warp(target_ut, "Sun")
            else:
                raise FlightError(f"Cannot coast on from {body}: {step}.")
        if self.sc.ut < target_ut - 1 and self.v.orbit.body.name != "Eve":
            raise FlightError("Coasting did not end after eight sphere changes.")

    def cruise(self):
        """Correct, coast halfway to Eve, correct again (each correction is
        cheaper and more precise than one big early one), then coast into Eve's
        sphere of influence. The final fine-tuning happens in capture()."""
        v = self.v
        if v.control.current_stage != 0:
            raise FlightError("The cruise needs the transfer stage.")
        self.coast(self.sc.ut)      # first leave a grazing pass of Kerbin's sphere
        for number in range(1, 5):
            self.correct_course(f"Correction{number}")
            course = self.trajectory(v.orbit)
            if course is None or course.time_to_go is None:
                raise FlightError("No course towards Eve after the correction.")
            if course.time_to_go < 20 * o.KERBIN_DAY:
                break
            self.face_sun(self.sc.ut + course.time_to_go / 2)
            self.coast(self.sc.ut + course.time_to_go / 2)
        if course.periapsis is None:
            raise FlightError("No Eve encounter after the corrections.")
        self.coast(math.inf)
        if v.orbit.body.name != "Eve":
            raise FlightError("Eve's sphere of influence was not reached.")
        self.save("EveArrival")

    def capture(self):
        v = self.v
        self.correct_course("EveApproach", final=True)
        orbit = v.orbit
        if orbit.body.name != "Eve" or not EVE_ATMOSPHERE + 5_000 < orbit.periapsis_altitude:
            raise FlightError("Eve arrival is not on a safe capture trajectory.")
        body = orbit.body
        dv = capture_delta_v(body.gravitational_parameter, orbit.periapsis, orbit.semi_major_axis,
                             body.equatorial_radius + max(CAPTURE_APOAPSIS, orbit.periapsis_altitude + 50_000))
        if dv >= 0:
            raise FlightError("No valid retrograde capture burn.")
        node = v.control.add_node(self.sc.ut + orbit.time_to_periapsis, prograde=dv)
        self.emit("capture_plan", delta_v=-dv, periapsis=orbit.periapsis_altitude,
                  transfer_stage_dv=self.reserve())
        self.burn(node)
        if v.orbit.eccentricity >= 1 or v.orbit.periapsis_altitude < EVE_ATMOSPHERE + 5_000:
            raise FlightError("No safe Eve orbit reached.")
        self.save("EveOrbit")

    def burn_at_apoapsis_or_soon(self, target_periapsis, reached, label, margin=1.0, wait=0.0):
        """Change the periapsis: at the apoapsis if it comes first (cheapest),
        else soon (the orbiter must not reach a 40 km periapsis). The burn
        stops on the real periapsis; dv is only the plan."""
        v = self.v
        orbit = v.orbit
        body = orbit.body
        now = self.sc.ut
        soonest = now + BURN_LEAD + 60 + wait
        if orbit.time_to_apoapsis < orbit.time_to_periapsis and now + orbit.time_to_apoapsis > soonest:
            at = now + orbit.time_to_apoapsis
        else:
            at = soonest
        radius = math.dist(orbit.position_at(at, body.non_rotating_reference_frame), (0, 0, 0))
        dv = margin * periapsis_change_dv(body.gravitational_parameter, radius, orbit.semi_major_axis,
                                          body.equatorial_radius + target_periapsis,
                                          orbit.eccentricity)
        node = v.control.add_node(at, prograde=dv)
        self.emit(f"{label}_plan", delta_v=dv, at=o.calendar(at), radius=radius,
                  periapsis=orbit.periapsis_altitude, target_periapsis=target_periapsis,
                  reserve_dv=self.reserve())
        self.burn(node, guard_periapsis=False, target_reached=reached)

    def probe_release(self):
        """Lower the stack's periapsis to 40 km, turn the probe end retrograde
        and fire the TD-06. The probe has no engine: the orbiter puts it on its
        entry path. Retrograde: the probe is pushed back and the orbiter
        forward, so the orbiter's raise burn later points away from the probe."""
        v = self.v
        orbit = v.orbit
        if orbit.body.name != "Eve" or orbit.eccentricity >= 1:
            raise FlightError("The probe is only released from a closed Eve orbit.")
        if orbit.periapsis_altitude > PROBE_ENTRY_PERIAPSIS + 10_000:
            self.save("PreProbeEntryBurn")
            self.burn_at_apoapsis_or_soon(
                PROBE_ENTRY_PERIAPSIS,
                lambda: v.orbit.periapsis_altitude < PROBE_ENTRY_PERIAPSIS + 1_000,
                "probe_entry")
        if not 25_000 < v.orbit.periapsis_altitude < PROBE_ENTRY_PERIAPSIS + 10_000:
            raise FlightError(f"Stack periapsis {v.orbit.periapsis_altitude:,.0f} m: "
                              "not on the probe's entry path; probe not released.")
        releases = [p for p in v.parts.all if p.name == "Decoupler.0" and p.decoupler]
        if len(releases) != 1:
            raise FlightError("Probe release decoupler (TD-06) not found.")
        self.save("PreRelease")
        self.align(v.orbital_reference_frame, (0, -1, 0))
        v.auto_pilot.engaged = False
        stack = v
        other = releases[0].decoupler.decouple()
        time.sleep(1)
        vessels = (stack, other)
        roles = [role_of(p.name for p in x.parts.all) for x in vessels]
        if sorted(roles) != ["orbiter", "probe"]:
            raise FlightError(f"Unexpected vessels after the release: {roles}.")
        probe = vessels[roles.index("probe")]
        orbiter = vessels[roles.index("orbiter")]
        probe.name, orbiter.name = PROBE_NAME, VESSEL
        if self.sc.active_vessel != orbiter:
            self.sc.active_vessel = orbiter
            time.sleep(2)
        self.v = orbiter
        self.emit("probe_released", probe_parts=len(probe.parts.all),
                  orbiter_parts=len(orbiter.parts.all),
                  probe_periapsis=probe.orbit.periapsis_altitude)
        if len(probe.parts.all) != PROBE_PARTS:
            raise FlightError(f"Probe has {len(probe.parts.all)} parts, expected {PROBE_PARTS}.")
        self.save("ProbeReleased")

    def orbiter_raise(self):
        """Back above the air, before the orbiter reaches the 40 km periapsis.
        Planned 120 s later than the soonest burn, so the probe has drifted
        away before the engine points at it (TD-06 push: ~1 m/s)."""
        v = self.v
        if v.orbit.body.name != "Eve" or v.orbit.eccentricity >= 1:
            raise FlightError("Raising the periapsis needs a closed Eve orbit.")
        self.burn_at_apoapsis_or_soon(
            ORBIT_PERIAPSIS, lambda: v.orbit.periapsis_altitude > ORBIT_PERIAPSIS,
            "orbiter_raise", margin=1.3, wait=120)
        o_ = v.orbit
        self.emit("orbiter_orbit", periapsis=o_.periapsis_altitude, apoapsis=o_.apoapsis_altitude,
                  inclination=math.degrees(o_.inclination), remaining_delta_v=self.reserve())
        self.save("OrbiterSafe")

    def probe_vessel(self):
        found = [x for x in self.sc.vessels if x.name == PROBE_NAME]
        return found[0] if len(found) == 1 else None

    def switch_to(self, vessel, timeout=60):
        """Make vessel the active one and wait until the game confirms it."""
        self.stop_warp()
        self.sc.active_vessel = vessel
        deadline = time.monotonic() + timeout
        while self.sc.active_vessel != vessel:
            if time.monotonic() > deadline:
                raise FlightError(f"Could not switch to {vessel.name}.")
            time.sleep(.5)
        time.sleep(3)          # scene settles, parts get physics
        self.v = vessel
        self.emit("switched", vessel=vessel.name, parts=len(vessel.parts.all))

    def chute_modules(self):
        return [m for p in self.v.parts.all for m in p.modules if m.name == "ModuleParachute"]

    def chute_state(self):
        """(packed/armed/open/gone, the game's 'Safe to deploy?')."""
        for module in self.chute_modules():
            active = [e.name for e in module.event_list if e.active]
            safe = next((f.value for f in module.field_list if f.name == "deploySafe"), "?")
            return chute_state_from_events(active), safe
        return "gone", "?"

    def arm_chute(self):
        """Through the part module (kRPC 0.6 takes stock chutes for RealChute
        ones here). Stock 'deploy when safe': armed early, it opens by itself
        once speed and heat allow it."""
        for module in self.chute_modules():
            if any(e.name == "Deploy" and e.active for e in module.event_list):
                module.trigger_event("Deploy Chute")
                time.sleep(.5)
                self.emit("parachute_armed", state=self.chute_state())
                return
        raise FlightError("No packed parachute on the probe.")

    def hottest_part(self):
        worst = max(self.v.parts.all, key=lambda p: p.skin_temperature / max(p.max_skin_temperature, 1))
        return worst.title, worst.skin_temperature / max(worst.max_skin_temperature, 1)

    def probe_descent(self):
        """From the safe orbiter: switch to the probe, coast to the air, heat
        shield first (SAS retrograde points the top, the parachute, backwards),
        parachute armed, down to the ground."""
        if self.v.name != PROBE_NAME:
            probe = self.probe_vessel()
            if probe is None:
                raise FlightError("No released probe found.")
            self.switch_to(probe)
        v = self.v
        body = v.orbit.body
        self.hibernate_in_warp()
        if v.flight(body.reference_frame).mean_altitude > EVE_ATMOSPHERE + 10_000:
            self.save("ProbeCoast")
            self.warp(self.sc.ut + v.orbit.time_to_periapsis, "Eve", timeout=1800,
                      stop_altitude=EVE_ATMOSPHERE + 5_000)
        v.control.speed_mode = self.sc.SpeedMode.surface
        self.stop_sas(self.sc.SASMode.retrograde)
        self.arm_chute()
        self.save("ProbeEntry")
        deadline = time.monotonic() + 3 * 3600
        sas_off = False
        last = 0.0
        peak = 0.0
        while v.situation.name not in ("landed", "splashed"):
            self.guard(deadline, require_power=False)
            f = v.flight(body.reference_frame)
            speed, altitude = f.speed, f.surface_altitude
            state, safe = self.chute_state()
            hot_part, heat = self.hottest_part()
            peak = max(peak, heat)
            if not sas_off and chute_open(speed, state):
                v.control.sas = False       # the parachute holds the attitude now
                sas_off = True
                self.emit("parachute_open", altitude=altitude, speed=speed, state=state)
            # Physics warp only under the parachute and high above the ground.
            factor = 2 if sas_off and speed < 30 and altitude > 600 else 0
            if self.sc.physics_warp_factor != factor:
                self.sc.physics_warp_factor = factor
            if time.monotonic() - last > 5:
                self.emit("probe_descent", altitude=altitude, speed=speed, chute=state,
                          chute_safe=safe, hottest=hot_part, heat=heat, peak_heat=peak,
                          parts=len(v.parts.all), electricity=v.resources.amount("ElectricCharge"))
                last = time.monotonic()
            time.sleep(.2)
        self.sc.physics_warp_factor = 0
        time.sleep(3)
        self.emit("probe_landed", situation=v.situation.name, parts=len(v.parts.all),
                  peak_heat=peak, latitude=v.flight().latitude, longitude=v.flight().longitude)
        self.save("ProbeLanded")

    def probe_science(self):
        """On the ground: antenna out, both experiments, send them home through
        the orbiter's relay if there is a link, else keep them. Then back to the
        orbiter. No time warp here (a warped landed vessel can break)."""
        v = self.v
        self.deploy_antennas(True)      # the C16-S is fixed; harmless if nothing folds out
        f = v.flight(v.orbit.body.reference_frame)
        self.emit("probe_surface", static_pressure=f.static_pressure,
                  temperature=f.static_air_temperature, situation=v.situation.name)
        for part in v.parts.all:
            exp = part.experiment
            if exp is None or exp.has_data:
                continue
            if exp.inoperable or not exp.available:
                self.emit("experiment_skipped", part=part.title)
                continue
            exp.run()
            deadline = time.monotonic() + 10
            while not exp.has_data and time.monotonic() < deadline:
                time.sleep(.2)
            self.emit("experiment", part=part.title, has_data=exp.has_data,
                      science=sum(d.science_value for d in exp.data))
        # 19.12.2026, Eve test: can_communicate was True with signal 0.0 (this
        # sandbox does not require a signal for control) and transmit() failed:
        # "No transmitters available". Only send with a real signal; otherwise
        # the data stays on the probe, which is no reason to stop the mission.
        signal = v.comms.signal_strength
        self.emit("probe_link", can_communicate=v.comms.can_communicate, signal=signal)
        for part in v.parts.all:
            if signal > 0 and part.experiment is not None and part.experiment.has_data:
                try:
                    part.experiment.transmit()
                    self.emit("transmit", part=part.title)
                except Exception as exc:
                    self.emit("transmit_failed", part=part.title, reason=str(exc).splitlines()[0])
        if signal <= 0:
            self.emit("data_kept_on_probe", note="no link home now (orbiter below the horizon?)")
        time.sleep(15)
        self.save("ProbeScience")
        orbiter = [x for x in self.sc.vessels if x.name == VESSEL]
        if len(orbiter) == 1:
            self.switch_to(orbiter[0])
            if signal <= 0:
                self.send_probe_data()

    def send_probe_data(self, min_elevation=UPLINK_ELEVATION, horizon=2 * o.KERBIN_DAY):
        """From the orbiter: predict the next pass with the orbiter at least
        min_elevation above the probe, warp there with the ORBITER active (the
        landed probe stays unloaded on rails; never warp it while it is
        loaded), switch to the probe, send everything, switch back."""
        probe = self.probe_vessel()
        orbiter = [x for x in self.sc.vessels if x.name == VESSEL]
        if self.v.name == PROBE_NAME and len(orbiter) == 1:
            self.switch_to(orbiter[0])      # start from the orbiter, the probe gets unloaded
        if probe is None or self.v.name != VESSEL:
            raise FlightError("send_probe_data needs the orbiter active and the landed probe.")
        body = self.v.orbit.body
        rf = body.non_rotating_reference_frame
        site0 = probe.position(rf)
        # Sense of the spin from the landed probe's own velocity (omega x r).
        vel = probe.velocity(rf)
        sense = 1.0 if (site0[2] * vel[0] - site0[0] * vel[2]) >= 0 else -1.0
        omega = sense * body.rotational_speed
        now = self.sc.ut
        orbit = self.v.orbit
        samples = []
        for k in range(int(horizon / 30)):
            ut = now + 120 + 30 * k
            site = rotate_about_y(site0, omega * (ut - now))
            samples.append((ut, elevation_deg(site, orbit.position_at(ut, rf))))
        best = first_pass(samples, min_elevation)
        if best is None:
            raise FlightError("No pass of the orbiter over the probe within two days.")
        self.emit("uplink_plan", at=o.calendar(best), wait_s=best - now, min_elevation=min_elevation)
        self.warp(best, body.name)
        self.switch_to(probe)
        signal = self.v.comms.signal_strength
        self.emit("probe_link", can_communicate=self.v.comms.can_communicate, signal=signal)
        sent = 0
        if signal > 0:
            for part in self.v.parts.all:
                if part.experiment is not None and part.experiment.has_data:
                    try:
                        part.experiment.transmit()
                        sent += 1
                        self.emit("transmit", part=part.title)
                    except Exception as exc:
                        self.emit("transmit_failed", part=part.title, reason=str(exc).splitlines()[0])
            time.sleep(30)          # transmission takes a few seconds per experiment
        else:
            self.emit("data_kept_on_probe", note="still no signal at the planned pass")
        left = [p.title for p in self.v.parts.all if p.experiment is not None and p.experiment.has_data]
        self.emit("uplink_done", sent=sent, data_left=left)
        self.save("ProbeUplink")
        orbiter = [x for x in self.sc.vessels if x.name == VESSEL]
        if len(orbiter) == 1:
            self.switch_to(orbiter[0])

    # -- control loop -------------------------------------------------------------
    def hibernate_in_warp(self):
        """The probe core uses 0.05 EC/s, about what one OX-STAT panel delivers at
        Duna's distance. Over a 270-day cruise the battery ran flat (06.12.2026).
        'Hibernate in Warp' cuts the core to 0.0002 EC/s while time warp runs."""
        for part, field in self.module_fields("ModuleCommand", "hibernateOnWarp"):
            if not field.bool_value:
                field.bool_value = True
                self.emit("hibernate_in_warp", part=part.title)

    def run(self, goal):
        self.hibernate_in_warp()
        if self.v.control.nodes:
            raise FlightError("Check/remove existing maneuver nodes first. "
                              "They are never silently overwritten.")
        self.sc.rails_warp_factor = self.sc.physics_warp_factor = 0
        self.v.control.throttle = 0
        for _ in range(16):
            phase = mission_phase(self.state())
            self.emit("phase", phase=phase, goal=goal)
            if should_stop(goal, phase):
                self.report(force=True)
                return
            if phase not in ("launch", "probe_descent", "probe_science"):
                self.extend_solar_panels()      # every space phase, also after a restart
            {"launch": self.launch, "eject": self.eject, "depart": self.depart,
             "cruise": self.cruise, "capture": self.capture,
             "probe_release": self.probe_release, "orbiter_raise": self.orbiter_raise,
             "probe_descent": self.probe_descent, "probe_science": self.probe_science}[phase]()
        raise FlightError("Too many phase changes; mission stopped.")

    def stop_sas(self, mode):
        self.v.control.sas = True
        if not self.v.control.sas:
            self.emit("sas_unavailable", reason="SAS unavailable; throttle and time warp are off.")
            return
        try:
            self.v.control.sas_mode = mode
        except Exception as exc:
            self.emit("sas_mode_unavailable", reason=str(exc).splitlines()[0])
            self.v.control.sas_mode = self.sc.SASMode.stability_assist

    def surface_speed_mode(self):
        b = self.v.orbit.body
        if b.has_atmosphere and self.v.flight(b.reference_frame).mean_altitude < b.atmosphere_depth:
            self.v.control.speed_mode = self.sc.SpeedMode.surface

    def stop(self):
        """Best effort: throttle and warp off, attitude hold."""
        try:
            ground = self.v.situation.name in ("landed", "splashed", "pre_launch")
        except Exception:
            ground = False
        mode = self.sc.SASMode.stability_assist if ground else self.sc.SASMode.retrograde
        for action in (lambda: setattr(self.v.control, "throttle", 0),
                       lambda: setattr(self.sc, "rails_warp_factor", 0),
                       lambda: setattr(self.sc, "physics_warp_factor", 0),
                       lambda: setattr(self.v.auto_pilot, "engaged", False),
                       self.surface_speed_mode,
                       lambda: self.stop_sas(mode)):
            try:
                action()
            except Exception as exc:
                print(f"Shutdown not confirmed: {exc}", flush=True)


def parse_launch_date(text):
    try:
        return o.parse_date(text)
    except ValueError as exc:
        raise argparse.ArgumentTypeError(str(exc)) from exc


def parse_args(argv=None):
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--execute", action="store_true", help="actually fly the vessel")
    parser.add_argument("--goal", choices=tuple(GOAL_STOP), default="probe",
                        help="orbit: Kerbin parking orbit; eject: after the ejection burn; "
                             "arrive: Eve orbit with the probe; probe: release, descent and science (default)")
    parser.add_argument("--launch-now", action="store_true",
                        help="do not wait on the pad for the transfer window (tests only)")
    parser.add_argument("--launch-at", metavar="DATE", type=parse_launch_date,
                        help="launch at this game date instead of the cheapest one, e.g. "
                             "'Year 1, Day 235 03:00' (or UT seconds); refused when no "
                             "transfer is possible from then")
    parser.add_argument("--load-checkpoint", help="explicitly load this KSP save first")
    parser.add_argument("--send-probe-data", action="store_true",
                        help="mission done, data still on the probe: wait for the orbiter's next pass and send it")
    parser.add_argument("--address", default="127.0.0.1")
    parser.add_argument("--rpc-port", type=int, default=50000)
    parser.add_argument("--stream-port", type=int, default=50001)
    args = parser.parse_args(argv)
    if args.launch_at is not None and args.launch_now:
        parser.error("--launch-at and --launch-now exclude each other.")
    if args.load_checkpoint and not args.execute:
        parser.error("--load-checkpoint needs --execute; the default mode is read-only.")
    return args


def main(argv=None):
    args = parse_args(argv)
    try:
        client_version = importlib.metadata.version("krpc")
    except importlib.metadata.PackageNotFoundError as exc:
        raise FlightError("kRPC is missing: python -m pip install -r requirements.txt") from exc
    if client_version != "0.6.0":
        raise FlightError("Python client 0.6.0 required: python -m pip install -r requirements.txt")
    with socket.create_connection((args.address, args.rpc_port), timeout=3):
        pass
    import krpc
    conn = krpc.connect(name="Evereiher autopilot" if args.execute else "Evereiher status",
                        address=args.address, rpc_port=args.rpc_port, stream_port=args.stream_port)
    try:
        if conn.krpc.get_status().version != "0.6.0":
            raise FlightError("This script needs kRPC server 0.6.0.")
        if not args.execute:
            mission = Mission(conn)
            mission.report(force=True)
            try:
                mission.emit("detected_phase", phase=mission_phase(mission.state()))
            except FlightError as exc:
                mission.emit("unsupported_state", reason=str(exc))
            w = mission.next_window()
            mission.emit("next_window", depart=o.calendar(w.depart_ut),
                         cheapest_launch=o.calendar(w.depart_ut - LAUNCH_LEAD),
                         in_days=(w.depart_ut - mission.sc.ut) / o.KERBIN_DAY,
                         arrive=o.calendar(w.arrive_ut), eject_dv=w.eject_dv)
            if args.launch_at is not None:
                try:
                    mission.plan_launch(args.launch_at)
                except FlightError as exc:
                    mission.emit("launch_date_refused", reason=str(exc))
            return 0
        with flight_lock(ROOT / "logs/evereiher-autopilot.lock"):
            if args.load_checkpoint:
                conn.space_center.load(args.load_checkpoint)
                # 19.12.2026: a checkpoint saved right after a burn can have the
                # throttle open; the engine then burns while the scene settles.
                for _ in range(40):
                    try:
                        conn.space_center.active_vessel.control.throttle = 0
                        break
                    except Exception:
                        time.sleep(.25)
                time.sleep(3)
            stamp = datetime.now().strftime("%Y%m%d-%H%M%S")
            (ROOT / "logs").mkdir(exist_ok=True)
            mission = Mission(conn, ROOT / f"logs/evereiher-autopilot-{stamp}.jsonl")
            mission.wait_for_window = not args.launch_now
            mission.launch_at = args.launch_at
            try:
                if args.send_probe_data:
                    mission.send_probe_data()
                else:
                    mission.run(args.goal)
            finally:
                mission.stop()
    finally:
        conn.close()
    return 0


if __name__ == "__main__":
    def interrupt(signum, frame):
        raise KeyboardInterrupt
    signal.signal(signal.SIGTERM, interrupt)
    try:
        raise SystemExit(main())
    except KeyboardInterrupt:
        print("Autopilot interrupted; shutdown was attempted.")
        raise SystemExit(130)
    except (FlightError, OSError) as exc:
        print(f"Not started / stopped: {exc}")
        raise SystemExit(1)
