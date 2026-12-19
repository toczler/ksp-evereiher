"""Offline tests: they never connect to the game."""
import math
from pathlib import Path
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "evereiher"))
import orbits as o
import plan_transfer as p

MU = o.SUN_MU


def close(a, b, rel=1e-6):
    return o.norm(o.sub(a, b)) <= rel * max(o.norm(a), o.norm(b))


class Kepler(unittest.TestCase):
    def test_circular_orbit_speed_and_radius(self):
        el = o.Elements(1e10, 0.0, 0.0, 0.0, 0.0, 0.0)
        r, v = o.state_at(el, MU, 12345.0)
        self.assertAlmostEqual(o.norm(r), 1e10, delta=1e-3)
        self.assertAlmostEqual(o.norm(v), math.sqrt(MU / 1e10), delta=1e-6)

    def test_one_period_returns_to_start(self):
        el = o.STOCK["Duna"].orbit
        r0, v0 = o.state_at(el, MU, 0.0)
        r1, v1 = o.state_at(el, MU, o.period(el, MU))
        self.assertTrue(close(r0, r1, 1e-9) and close(v0, v1, 1e-9))

    def test_energy_is_conserved(self):
        el = o.Elements(2e10, 0.3, 0.2, 1.0, 0.5, 0.1)
        def energy(t):
            r, v = o.state_at(el, MU, t)
            return o.dot(v, v) / 2 - MU / o.norm(r)
        for t in (0, 1e6, 7e6, 3e7):
            self.assertAlmostEqual(energy(t) / energy(0), 1.0, places=10)

    def test_kerbin_orbital_period_is_one_kerbin_year(self):
        # Sidereal year 9,203,545 s vs. 426 calendar days of 6 h.
        self.assertAlmostEqual(o.period(o.STOCK["Kerbin"].orbit, MU), 9_203_545, delta=5)


class Lambert(unittest.TestCase):
    def check(self, el, t1, t2):
        r1, v1 = o.state_at(el, MU, t1)
        r2, v2 = o.state_at(el, MU, t2)
        sol = o.lambert(r1, r2, t2 - t1, MU)
        self.assertIsNotNone(sol)
        self.assertTrue(close(sol[0], v1, 1e-6), (sol[0], v1))
        self.assertTrue(close(sol[1], v2, 1e-6), (sol[1], v2))

    def test_recovers_a_known_ellipse_short_way(self):
        el = o.Elements(1.7e10, 0.2, 0.0, 0.0, 0.3, 0.0)
        self.check(el, 0.0, 0.3 * o.period(el, MU))

    def test_recovers_a_known_ellipse_long_way(self):
        el = o.Elements(1.7e10, 0.2, 0.0, 0.0, 0.3, 0.0)
        self.check(el, 0.0, 0.7 * o.period(el, MU))

    def test_recovers_a_slightly_inclined_orbit(self):
        el = o.Elements(1.6e10, 0.1, math.radians(0.5), 2.0, 1.0, 0.4)
        self.check(el, 1e6, 1e6 + 0.42 * o.period(el, MU))

    def test_degenerate_and_impossible_cases(self):
        r = (1e10, 0.0, 0.0)
        self.assertIsNone(o.lambert(r, (2e10, 0.0, 0.0), 1e7, MU))   # 0°
        self.assertIsNone(o.lambert(r, (0.0, 1e10, 0.0), -5, MU))    # negative time

    def test_near_hohmann_matches_hohmann_dv(self):
        r1, r2 = 1.36e10, 2.07e10
        t_h, _ = o.hohmann(r1, r2, MU)
        ang = math.radians(179.0)
        sol = o.lambert((r1, 0, 0), (r2 * math.cos(ang), r2 * math.sin(ang), 0), t_h * 0.995, MU)
        hohmann_v1 = math.sqrt(MU / r1) * math.sqrt(2 * r2 / (r1 + r2))
        self.assertAlmostEqual(o.norm(sol[0]) / hohmann_v1, 1.0, delta=0.01)


class Burns(unittest.TestCase):
    def test_zero_excess_speed_is_escape_minus_orbit(self):
        mu, r = 3.5316e12, 680_000.0
        self.assertAlmostEqual(o.burn_from_circular(0, mu, r),
                               math.sqrt(2 * mu / r) - math.sqrt(mu / r))

    def test_ellipse_capture_is_cheaper_than_circular(self):
        duna = o.STOCK["Duna"]
        rp = duna.radius + 60_000
        self.assertLess(o.capture_to_ellipse(800, duna.mu, rp, duna.soi / 2),
                        o.burn_from_circular(800, duna.mu, rp))

    def test_calendar(self):
        self.assertEqual(o.calendar(0), "Year 1, Day 1 00:00")
        self.assertEqual(o.calendar(o.KERBIN_YEAR + 2 * o.KERBIN_DAY + 3600 * 5 + 60 * 7),
                         "Year 2, Day 3 05:07")

    def test_parse_date_is_the_inverse_of_calendar(self):
        for ut in (0, 4_985_220, o.KERBIN_YEAR + 5 * o.KERBIN_DAY + 3 * 3600 + 7 * 60):
            self.assertEqual(o.parse_date(o.calendar(ut)), ut)
        self.assertEqual(o.parse_date("y1 d231 04:47"), o.parse_date("Year 1, Day 231 04:47"))
        self.assertEqual(o.parse_date("1/231"), 230 * o.KERBIN_DAY)
        self.assertEqual(o.parse_date("12345.5"), 12345.5)
        for bad in ("Day 231", "Year 1, Day 500", "y1 d10 07:00", "tomorrow"):
            with self.assertRaises(ValueError, msg=bad):
                o.parse_date(bad)


class Planner(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.system = p.stock_system(0.0)
        cls.windows, cls.synodic = p.find_windows(cls.system, "Kerbin", "Duna", 2)

    def test_synodic_period_kerbin_duna(self):
        self.assertAlmostEqual(self.synodic / o.KERBIN_DAY, 909, delta=5)

    def test_windows_are_one_synodic_period_apart(self):
        a, b = self.windows
        self.assertAlmostEqual((b.depart_ut - a.depart_ut) / self.synodic, 1.0, delta=0.15)

    def test_stock_duna_window_has_known_figures(self):
        # Published stock figures: phase angle ~44°, ejection from LKO ~1,000-1,100 m/s,
        # flight time roughly 150-300 days depending on Duna's eccentric orbit.
        for w in self.windows:
            self.assertTrue(30 < w.phase_angle_deg < 60, w.phase_angle_deg)
            self.assertTrue(950 < w.eject_dv < 1250, w.eject_dv)
            self.assertTrue(120 < w.flight_days < 350, w.flight_days)
            self.assertLess(w.capture_ellipse_dv, w.capture_circular_dv)

    def test_window_beats_a_random_departure(self):
        w = self.windows[0]
        odd = p.evaluate(self.system, self.system.bodies["Kerbin"], self.system.bodies["Duna"],
                         w.depart_ut + 0.5 * self.synodic, w.arrive_ut - w.depart_ut, 80_000, 60_000)
        self.assertTrue(odd is None or odd.total_dv > w.total_dv + 500)

    def test_return_window_and_budget(self):
        back, _ = p.find_windows(self.system, "Duna", "Kerbin", 1, 60_000, 80_000,
                                 start_ut=self.windows[0].arrive_ut)
        self.assertGreaterEqual(back[0].depart_ut, self.windows[0].arrive_ut)
        b = p.budget(self.windows[0], back[0])
        self.assertGreater(b["Lander + return (sample return)"][1], b["Lander (one way)"][1])
        self.assertGreater(b["Orbiter (Duna orbit)"][1], b["Orbiter with aerobraking (capture almost free, risky)"][1])


if __name__ == "__main__":
    unittest.main()
