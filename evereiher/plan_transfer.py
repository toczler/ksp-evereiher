#!/usr/bin/env python3
"""Plan transfer windows between two planets (default Kerbin -> Eve).

Read-only: with a running game it reads the current time and the planet data
through kRPC (nothing is controlled). With --offline it uses stock KSP values.
For each window it prints departure/arrival date, flight time, phase angle,
and the delta-v to leave a low parking orbit and to be captured at the target.
--budget adds a delta-v budget for the Dunabussard mission profiles.
"""
from __future__ import annotations

import argparse
from dataclasses import asdict, dataclass
import json
import math
import sys

if __package__ in (None, ""):
    sys.path.insert(0, __import__("os").path.dirname(__file__))
    import orbits as o
else:
    from . import orbits as o


@dataclass(frozen=True)
class Transfer:
    origin: str
    target: str
    depart_ut: float
    arrive_ut: float
    flight_days: float
    phase_angle_deg: float
    v_inf_depart: float
    v_inf_arrive: float
    eject_dv: float
    capture_circular_dv: float
    capture_ellipse_dv: float

    @property
    def total_dv(self):
        return self.eject_dv + self.capture_circular_dv


@dataclass(frozen=True)
class System:
    sun_mu: float
    bodies: dict
    ut: float
    source: str


def evaluate(system, origin, target, depart, flight, origin_alt, target_alt):
    r1, v_origin = o.state_at(origin.orbit, system.sun_mu, depart)
    r2, v_target = o.state_at(target.orbit, system.sun_mu, depart + flight)
    solution = o.lambert(r1, r2, flight, system.sun_mu)
    if solution is None:
        return None
    v1, v2 = solution
    v_out = o.norm(o.sub(v1, v_origin))
    v_in = o.norm(o.sub(v2, v_target))
    periapsis = target.radius + target_alt
    return Transfer(
        origin.name, target.name, depart, depart + flight, flight / o.KERBIN_DAY,
        math.degrees(o.phase_angle(r1, o.state_at(target.orbit, system.sun_mu, depart)[0])),
        v_out, v_in,
        o.burn_from_circular(v_out, origin.mu, origin.radius + origin_alt),
        o.burn_from_circular(v_in, target.mu, periapsis),
        o.capture_to_ellipse(v_in, target.mu, periapsis, 0.5 * target.soi))


def find_windows(system, origin_name, target_name, count=3, origin_alt=80_000.0,
                 target_alt=60_000.0, start_ut=None):
    """The next `count` windows: Hohmann estimate, then a porkchop search."""
    origin, target = system.bodies[origin_name], system.bodies[target_name]
    now = system.ut if start_ut is None else start_ut
    mu = system.sun_mu
    n_origin = math.sqrt(mu / origin.orbit.sma ** 3)
    n_target = math.sqrt(mu / target.orbit.sma ** 3)
    synodic = o.TAU / abs(n_origin - n_target)
    hohmann_time, wanted = o.hohmann(origin.orbit.sma, target.orbit.sma, mu)
    current = o.phase_angle(o.state_at(origin.orbit, mu, now)[0],
                            o.state_at(target.orbit, mu, now)[0])
    first = now + ((wanted - current) / (n_target - n_origin)) % synodic
    day = o.KERBIN_DAY
    half_width = min(0.2 * synodic, 120 * day)
    windows = []
    # Start one window early: a window that opened just before `now` can still
    # be the cheapest departure (its search range reaches past `now`).
    for k in range(count + 1):
        centre = first + (k - 1) * synodic
        lo = max(now, centre - half_width)
        hi = centre + half_width
        if hi <= now:
            continue
        best = None
        depart = lo
        while depart <= hi:
            for i in range(41):
                flight = hohmann_time * (0.55 + 1.05 * i / 40)
                t = evaluate(system, origin, target, depart, flight, origin_alt, target_alt)
                if t and (best is None or t.total_dv < best.total_dv):
                    best = t
            depart += 3 * day
        if best is None:
            continue
        best = _refine(system, origin, target, best, lo, origin_alt, target_alt)
        if all(abs(best.depart_ut - w.depart_ut) > 0.5 * synodic for w in windows):
            windows.append(best)
    windows.sort(key=lambda t: t.depart_ut)
    return windows[:count], synodic


def _refine(system, origin, target, best, earliest, origin_alt, target_alt):
    step_depart, step_flight = 3 * o.KERBIN_DAY, best.arrive_ut - best.depart_ut
    step_flight /= 40
    while step_depart > 60:
        improved = False
        for dd in (-1, 0, 1):
            for df in (-1, 0, 1):
                depart = best.depart_ut + dd * step_depart
                flight = best.arrive_ut - best.depart_ut + df * step_flight
                if depart < earliest or flight <= 0:
                    continue
                t = evaluate(system, origin, target, depart, flight, origin_alt, target_alt)
                if t and t.total_dv < best.total_dv - 1e-6:
                    best, improved = t, True
        if not improved:
            step_depart /= 2
            step_flight /= 2
    return best


# --- data sources ----------------------------------------------------------

def stock_system(ut=0.0):
    return System(o.SUN_MU, dict(o.STOCK), ut, "stock KSP values (--offline)")


def live_system(address="127.0.0.1", rpc_port=50000, stream_port=50001, names=("Kerbin", "Eve")):
    import krpc
    conn = krpc.connect(name="Evereiher planner (read-only)", address=address,
                        rpc_port=rpc_port, stream_port=stream_port)
    try:
        return system_from_space_center(conn.space_center, names)
    finally:
        conn.close()


def system_from_space_center(sc, names=("Kerbin", "Eve")):
    """Planet data from an open kRPC connection (only reads)."""
    bodies = {}
    for name in names:
        b = sc.bodies[name]
        orb = b.orbit
        bodies[name] = o.Body(
            name, b.gravitational_parameter, b.equatorial_radius,
            b.sphere_of_influence, b.atmosphere_depth if b.has_atmosphere else 0.0,
            o.Elements(orb.semi_major_axis, orb.eccentricity, orb.inclination,
                       orb.longitude_of_ascending_node, orb.argument_of_periapsis,
                       orb.mean_anomaly_at_epoch, orb.epoch))
    return System(sc.bodies["Sun"].gravitational_parameter, bodies, sc.ut, "live game (kRPC)")


# --- delta-v budget ---------------------------------------------------------

# Typical stock values for the parts the planner cannot compute (community
# delta-v maps, rounded up). They are assumptions, printed as such.
ASSUMED = {
    "launch_to_kerbin_orbit": 3400,
    "course_corrections": 100,
    "duna_landing_with_parachutes": 300,   # deorbit + powered touchdown after chutes
    "duna_ascent_to_orbit": 1450,
}


def budget(outbound: Transfer, back: Transfer | None):
    a = ASSUMED
    orbiter = [("Launch to 80 km Kerbin orbit (assumed)", a["launch_to_kerbin_orbit"]),
               ("Ejection burn to Duna", outbound.eject_dv),
               ("Course corrections (assumed)", a["course_corrections"]),
               ("Capture into 60 km Duna orbit", outbound.capture_circular_dv)]
    lander = orbiter + [("Landing with parachutes (assumed)", a["duna_landing_with_parachutes"])]
    profiles = {
        "Orbiter (Duna orbit)": orbiter,
        "Orbiter with aerobraking (capture almost free, risky)": orbiter[:3] + [
            ("Capture by aerobraking (small trim burn)", 50)],
        "Lander (one way)": lander,
    }
    if back is not None:
        profiles["Lander + return (sample return)"] = lander + [
            ("Ascent to 60 km Duna orbit (assumed)", a["duna_ascent_to_orbit"]),
            ("Ejection burn back to Kerbin", back.eject_dv),
            ("Course corrections (assumed)", a["course_corrections"]),
            ("Kerbin arrival by aerobraking + parachutes", 0)]
    return {name: (steps, sum(v for _, v in steps)) for name, steps in profiles.items()}


# --- output ------------------------------------------------------------------

def describe(t: Transfer, now):
    wait = (t.depart_ut - now) / o.KERBIN_DAY
    return "\n".join([
        f"  Depart   {o.calendar(t.depart_ut)}   (in {wait:.0f} days)",
        f"  Arrive   {o.calendar(t.arrive_ut)}   (flight {t.flight_days:.0f} days)",
        f"  Phase angle at departure: {t.phase_angle_deg:.1f}° ({t.target} ahead of {t.origin} if positive)",
        f"  Ejection from low {t.origin} orbit: {t.eject_dv:,.0f} m/s   (v∞ {t.v_inf_depart:,.0f} m/s)",
        f"  Capture at {t.target}: {t.capture_circular_dv:,.0f} m/s to low circular orbit, "
        f"{t.capture_ellipse_dv:,.0f} m/s to a wide ellipse   (v∞ {t.v_inf_arrive:,.0f} m/s)",
        f"  Total (ejection + low orbit): {t.total_dv:,.0f} m/s",
    ])


def parse_args(argv=None):
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--from", dest="origin", default="Kerbin")
    p.add_argument("--to", dest="target", default="Eve")
    p.add_argument("--windows", type=int, default=3, help="number of windows (default 3)")
    p.add_argument("--origin-alt", type=float, help="parking orbit altitude in m (default 80 km at Kerbin, 60 km elsewhere)")
    p.add_argument("--target-alt", type=float, help="capture orbit altitude in m (default 60 km, 80 km at Kerbin)")
    p.add_argument("--budget", action="store_true", help="add the delta-v budget for the mission profiles")
    p.add_argument("--offline", action="store_true", help="use stock values instead of the running game")
    p.add_argument("--ut", type=float, default=0.0, help="game time for --offline (seconds)")
    p.add_argument("--json", action="store_true", help="machine-readable output")
    p.add_argument("--address", default="127.0.0.1")
    p.add_argument("--rpc-port", type=int, default=50000)
    p.add_argument("--stream-port", type=int, default=50001)
    return p.parse_args(argv)


def default_alt(name):
    return 80_000.0 if name == "Kerbin" else 60_000.0


def main(argv=None):
    args = parse_args(argv)
    names = (args.origin, args.target)
    if args.offline:
        missing = [n for n in names if n not in o.STOCK]
        if missing:
            raise SystemExit(f"No stock data for {', '.join(missing)}; run with the game instead.")
        system = stock_system(args.ut)
    else:
        try:
            system = live_system(args.address, args.rpc_port, args.stream_port, names)
        except (OSError, ConnectionError) as exc:
            raise SystemExit(f"No connection to KSP ({exc}). Start the kRPC server or use --offline.")
    origin_alt = args.origin_alt if args.origin_alt is not None else default_alt(args.origin)
    target_alt = args.target_alt if args.target_alt is not None else default_alt(args.target)
    windows, synodic = find_windows(system, args.origin, args.target, args.windows, origin_alt, target_alt)
    back = None
    if args.budget and windows:
        back_windows, _ = find_windows(system, args.target, args.origin, 1, target_alt, origin_alt,
                                       start_ut=windows[0].arrive_ut)
        back = back_windows[0] if back_windows else None
    if args.json:
        out = {"source": system.source, "ut": system.ut, "synodic_days": synodic / o.KERBIN_DAY,
               "windows": [asdict(w) | {"total_dv": w.total_dv} for w in windows]}
        if back is not None:
            out["return_window"] = asdict(back) | {"total_dv": back.total_dv}
        print(json.dumps(out, indent=2))
        return 0
    print(f"{args.origin} -> {args.target}   data: {system.source}")
    print(f"Now: {o.calendar(system.ut)}   windows repeat every {synodic / o.KERBIN_DAY:.0f} days")
    for i, w in enumerate(windows, 1):
        print(f"\nWindow {i}")
        print(describe(w, system.ut))
    if args.budget and windows:
        if back is not None:
            print("\nReturn window after arriving (first chance to fly back)")
            print(describe(back, system.ut))
        print("\nDelta-v budget for the first window (rocket design):")
        for name, (steps, total) in budget(windows[0], back).items():
            print(f"\n  {name}: {total:,.0f} m/s in total, {total - ASSUMED['launch_to_kerbin_orbit']:,.0f} m/s after reaching orbit")
            for label, value in steps:
                print(f"    {value:7,.0f}  {label}")
        print("\n  Plan about 10-15 % reserve on top. Values marked 'assumed' are typical stock figures.")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
