"""Offline tests of the autopilot's decisions: no game connection."""
import math
from pathlib import Path
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "evereiher"))
import autopilot as ap
from autopilot import State

EVE_MU, EVE_R = 8.1717302e12, 700_000.0
EVE_SOI = 85_109_365.0


class Phases(unittest.TestCase):
    def phase(self, *args, **kw):
        return ap.mission_phase(State(*args, **kw))

    def test_whole_mission_in_order(self):
        self.assertEqual(self.phase("Kerbin", "pre_launch", 4, -600_000, 1.0), "launch")
        self.assertEqual(self.phase("Kerbin", "orbiting", 1, 81_000, .01), "eject")
        self.assertEqual(self.phase("Kerbin", "orbiting", 0, 81_000, .01), "eject")
        self.assertEqual(self.phase("Kerbin", "escaping", 0, 80_000, 1.3, leaving=True), "depart")
        self.assertEqual(self.phase("Sun", "escaping", 0, 1.3e10, .2), "cruise")
        self.assertEqual(self.phase("Eve", "escaping", 0, 80_000, 1.5), "capture")
        self.assertEqual(self.phase("Eve", "orbiting", 0, 130_000, .35, apoapsis=1e6), "probe_release")
        self.assertEqual(self.phase("Eve", "sub_orbital", 0, 40_000, .4, apoapsis=1e6), "probe_release")
        self.assertEqual(self.phase("Eve", "sub_orbital", 0, 40_000, .4, apoapsis=1e6,
                                    role="orbiter", probe="sub_orbital"), "orbiter_raise")
        self.assertEqual(self.phase("Eve", "orbiting", 0, 121_000, .35, apoapsis=1e6,
                                    role="orbiter", probe="sub_orbital"), "probe_descent")
        self.assertEqual(self.phase("Eve", "flying", 0, -650_000, .9, role="probe"), "probe_descent")
        self.assertEqual(self.phase("Eve", "landed", 0, -690_000, 1.0, role="probe"), "probe_science")
        self.assertEqual(self.phase("Eve", "orbiting", 0, 121_000, .35, apoapsis=1e6,
                                    role="orbiter", probe="landed"), "done")

    def test_pad_as_read_in_the_game(self):
        """06.12.2026: craft stages 5-2 are 3-0 in the game, the pad reads 4
        (measured on Kerbolsegler, same launcher and probe)."""
        self.assertEqual(self.phase("Kerbin", "pre_launch", 4, -598_435, 1.0), "launch")
        with self.assertRaises(ap.FlightError):
            self.phase("Kerbin", "pre_launch", 6, -598_435, 1.0)

    def test_hyperbola_without_next_patch_is_departure(self):
        # Flight 3: kRPC had no next patch for a moment after the save.
        self.assertEqual(self.phase("Kerbin", "escaping", 0, 92_000, 1.06, leaving=False), "depart")

    def test_mun_flyby_on_the_way_out_is_departure(self):
        self.assertEqual(self.phase("Mun", "escaping", 0, 157_000, 6.6), "depart")

    def test_elliptic_orbit_that_leaves_kerbin_is_departure(self):
        self.assertEqual(self.phase("Kerbin", "orbiting", 0, 80_000, .98, leaving=True), "depart")

    def test_states_without_automatic_continuation(self):
        for args in (("Kerbin", "flying", 3, -500_000, .9),         # ascent interrupted
                     ("Kerbin", "sub_orbital", 0, 30_000, .2),      # parking orbit too low
                     ("Kerbin", "landed", 4, -600_000, 1.0),        # rolled out but not pre_launch
                     ("Eve", "sub_orbital", 0, 20_000, .1),        # stack far too low
                     ("Eve", "sub_orbital", 0, 20_000, .1, False, 0.0, "orbiter"),   # orbiter too low
                     ("Sun", "orbiting", 1, 1e10, .1)):              # core still attached around the Sun
            with self.assertRaises(ap.FlightError, msg=args):
                self.phase(*args)

    def test_goals(self):
        self.assertTrue(ap.should_stop("orbit", "eject"))
        self.assertFalse(ap.should_stop("orbit", "launch"))
        self.assertTrue(ap.should_stop("arrive", "probe_release"))
        self.assertFalse(ap.should_stop("arrive", "capture"))
        self.assertFalse(ap.should_stop("probe", "probe_science"))
        self.assertTrue(ap.should_stop("probe", "done"))


class Warp(unittest.TestCase):
    def test_long_waits_use_the_highest_rate(self):
        self.assertEqual(ap.warp_factor_for(194 * 21600, .2), 7)
        self.assertEqual(ap.warp_factor_for(194 * 21600, .2, maximum=4), 4)

    def test_close_to_the_target_slows_down(self):
        self.assertEqual(ap.warp_factor_for(3, .2), 0)
        self.assertEqual(ap.warp_factor_for(40, .2), 1)
        self.assertEqual(ap.warp_factor_for(60_000, .2), 6)


class Burns(unittest.TestCase):
    def test_capture_to_1000_km_from_hyperbola(self):
        # Planner 19.12.2026: v_inf about 1,000 m/s at Eve (low circular capture 1,433 m/s).
        rp = EVE_R + 130_000
        sma = -EVE_MU / 1000.0 ** 2
        dv = ap.capture_delta_v(EVE_MU, rp, sma, EVE_R + 1_000_000)
        self.assertLess(dv, 0)
        self.assertTrue(850 < -dv < 980, dv)

    def test_transfer_stage_covers_the_whole_mission(self):
        # craft/Evereiher-checks.json: probe 0.545 t (1.25 m shield), orbiter 0.265 t,
        # transfer 5.075 t (4 t fuel).
        dv = ap.rocket_delta_v(.545 + .265 + 5.075, 4.0, 345)
        self.assertGreater(dv, 1117 + 100 + 911 + 68 + 61 + 300)


class BurnPrecision(unittest.TestCase):
    def test_small_corrections_are_flown_almost_completely(self):
        self.assertLessEqual(ap.burn_tolerance(.8), .05)
        self.assertLess(ap.burn_tolerance(7.2), .2)
        self.assertEqual(ap.burn_tolerance(1100), .5)   # big burns: as before

    def test_direction_swing_at_the_end_is_not_a_fault(self):
        # 06.12.2026: 4.3 m/s correction, alignment 10.4° off near its end.
        self.assertTrue(ap.residual_is_noise(.4, 4.3))
        self.assertFalse(ap.residual_is_noise(3.0, 4.3))
        self.assertFalse(ap.residual_is_noise(200, 1030))   # real problem mid-burn
        self.assertTrue(ap.residual_is_noise(90, 1030))


class CourseSearch(unittest.TestCase):
    def test_moon_flyby_is_avoided(self):
        # Flight 2, 06.12.2026: in the band, but through Gilly's sphere first.
        clean = ap.Course(periapsis=130_000, v_inf=900, time_to_go=30 * 21600)
        through_ike = ap.Course(periapsis=130_000, v_inf=900, time_to_go=30 * 21600, flyby="Gilly")
        self.assertGreater(ap.course_cost(through_ike, 0), ap.course_cost(clean, 5) + 50)

    def test_capture_cost_is_the_capture_burn(self):
        # In the band the course costs exactly the capture into 130 x 1,000 km.
        planned = ap.course_cost(ap.Course(periapsis=130_000, v_inf=1000), 0)
        sma = -EVE_MU / 1000.0 ** 2
        burn = -ap.capture_delta_v(EVE_MU, EVE_R + 130_000, sma, EVE_R + 1_000_000)
        self.assertAlmostEqual(planned, burn, delta=1)
        fast = ap.course_cost(ap.Course(periapsis=130_000, v_inf=2500), 0)
        self.assertGreater(fast, planned + 500)

    def test_early_fast_encounter_loses_against_the_planned_near_miss(self):
        fast_hit = ap.Course(periapsis=130_000, v_inf=2130)
        slow_miss = ap.Course(miss=5e7, v_inf=891, time_to_go=200 * 21600)
        self.assertLess(ap.course_cost(slow_miss, 1055), ap.course_cost(fast_hit, 1110))

    def test_periapsis_outside_the_band_costs_extra(self):
        inside = ap.course_cost(ap.Course(periapsis=150_000, v_inf=900), 0)
        impact = ap.course_cost(ap.Course(periapsis=-200_000, v_inf=900), 0)
        far = ap.course_cost(ap.Course(periapsis=3_000_000, v_inf=900), 0)
        self.assertLess(inside, impact)
        self.assertLess(inside, far)
        # Inside the band the exact height hardly matters (no burn to chase 130 km).
        self.assertLess(abs(inside - ap.course_cost(ap.Course(periapsis=130_000, v_inf=900), 0)), 15)

    def test_correcting_a_near_miss_early_pays_off(self):
        # 06.12.2026: at weight x1 a 1 m/s correction looked exactly as good as
        # none, and the search never left 0 m/s with a 228,000 km miss.
        ttg = 260 * 21600
        miss = ap.Course(miss=2.28e8, v_inf=835, time_to_go=ttg)
        for dv in (1.0, 20.0):
            better = ap.Course(miss=2.28e8 - dv * ttg, v_inf=835, time_to_go=ttg)
            self.assertLess(ap.course_cost(better, dv), ap.course_cost(miss, 0))

    def test_grazing_encounter_costs_about_the_same_as_grazing_miss(self):
        ttg, soi = 100 * 21600, EVE_SOI
        graze_in = ap.course_cost(ap.Course(periapsis=soi - 400_000, v_inf=835, time_to_go=ttg), 0)
        graze_out = ap.course_cost(ap.Course(miss=soi, v_inf=835, time_to_go=ttg), 0)
        self.assertLess(abs(graze_in - graze_out), 5)

    def test_too_low_is_penalised_even_far_from_eve(self):
        ttg = 20 * 21600
        low = ap.course_cost(ap.Course(periapsis=70_000, v_inf=893, time_to_go=ttg), .8)
        inside = ap.course_cost(ap.Course(periapsis=130_000, v_inf=893, time_to_go=ttg), 1.0)
        self.assertLess(inside, low)
        self.assertGreater(low - inside, 10)

    def test_no_course_is_infinitely_bad(self):
        self.assertEqual(ap.course_cost(None, 0), math.inf)

    def test_compass_search_finds_a_shifted_minimum(self):
        target = (12.4, -37.0, 3.2)
        f = lambda x: sum((a - b) ** 2 for a, b in zip(x, target))
        x, score, evals = ap.compass_search(f, (0, 0, 0), (50, 20, 5, 1, .2), max_evals=600)
        self.assertLess(score, .1)
        self.assertLessEqual(evals, 600)

    def test_compass_search_with_per_axis_steps(self):
        f = lambda x: ((x[0] - 1234) / 100) ** 2 + (x[1] - 7.5) ** 2
        x, score, _ = ap.compass_search(f, (1000, 0), [(100, 5), (10, 1), (1, .1)])
        self.assertAlmostEqual(x[0], 1234, delta=1)
        self.assertAlmostEqual(x[1], 7.5, delta=.1)

    def test_compass_search_respects_the_budget(self):
        calls = []
        f = lambda x: calls.append(x) or -x[0]     # never converges
        ap.compass_search(f, (0,), (1,), max_evals=25)
        self.assertEqual(len(calls), 25)


class Ascent(unittest.TestCase):
    def test_staging_rules_of_the_ascent(self):
        self.assertFalse(ap.booster_separation_ready(.05, 12_000, 4000))
        self.assertTrue(ap.booster_separation_ready(.05, 16_000, 4000))
        self.assertFalse(ap.fairing_jettison_ready(45_000, 900))
        self.assertTrue(ap.fairing_jettison_ready(61_000, 10))


class MoonOnTheWay(unittest.TestCase):
    @staticmethod
    def chain(*names):
        from types import SimpleNamespace as NS
        orbit = None
        for name in reversed(names):
            orbit = NS(body=NS(name=name), next_orbit=orbit)
        return orbit

    def test_flights(self):
        moon = ap.Mission.moon_on_the_way
        self.assertIsNone(moon(self.chain("Kerbin", "Sun", "Eve")))
        self.assertEqual(moon(self.chain("Kerbin", "Mun", "Kerbin", "Sun")), "Mun")   # flight 3
        self.assertEqual(moon(self.chain("Sun", "Eve", "Gilly", "Eve")), "Gilly")       # flight 2
        self.assertIsNone(moon(self.chain("Mun", "Kerbin", "Sun")))   # already inside it
        self.assertIsNone(moon(self.chain("Eve")))


class Probe(unittest.TestCase):
    def test_roles(self):
        stack = ["probeStackSmall", "Decoupler.0", "HeatShield0", "probeCoreHex", "liquidEngine3.v2"]
        self.assertEqual(ap.role_of(stack), "stack")
        self.assertEqual(ap.role_of(["HeatShield1", "batteryBankMini", "probeCoreHex", "parachuteSingle"]), "probe")
        self.assertEqual(ap.role_of(["probeStackSmall", "Decoupler.0", "liquidEngine3.v2"]), "orbiter")

    def test_entry_and_raise_burns(self):
        # 130 x 1,000 km: down to 40 km costs ~68 m/s, back up to 120 km ~61 m/s.
        ra = EVE_R + 1_000_000
        down = ap.periapsis_change_dv(EVE_MU, ra, (ra + EVE_R + 130_000) / 2, EVE_R + 40_000)
        up = ap.periapsis_change_dv(EVE_MU, ra, (ra + EVE_R + 40_000) / 2, EVE_R + 120_000)
        self.assertTrue(-75 < down < -60, down)
        self.assertTrue(55 < up < 68, up)
        self.assertAlmostEqual(ap.periapsis_change_dv(EVE_MU, ra, (ra + EVE_R + 130_000) / 2,
                                                      EVE_R + 130_000), 0, delta=.01)

    def test_raise_burn_after_the_apoapsis(self):
        # 19.12.2026, Eve test: orbiter at r 1,623 km, orbit 41 x 1,000 km (e from
        # the apsides). Planned 2.3 m/s with the apoapsis formula; ~60 m/s needed.
        rp, ra = EVE_R + 41_000, EVE_R + 1_000_000
        sma, e = (rp + ra) / 2, (ra - rp) / (ra + rp)
        dv = ap.periapsis_change_dv(EVE_MU, 1_623_460, sma, EVE_R + 120_000, e)
        self.assertTrue(55 < dv < 80, dv)
        # Check: the new orbit really has the 120 km periapsis.
        v = math.sqrt(EVE_MU * (2 / 1_623_460 - 1 / sma))
        cos_g = math.sqrt(EVE_MU * sma * (1 - e * e)) / (1_623_460 * v)
        self.assertAlmostEqual(ap.periapsis_after(EVE_MU, 1_623_460, v + dv, cos_g), EVE_R + 120_000, delta=50)

    def test_chute_open(self):
        # Events of the Mk16 as read on the pad (19.12.2026).
        self.assertEqual(ap.chute_state_from_events(["Deploy", "ToggleStaging"]), "packed")
        self.assertEqual(ap.chute_state_from_events(["Disarm", "ToggleStaging"]), "armed")
        self.assertEqual(ap.chute_state_from_events(["CutParachute"]), "open")
        self.assertTrue(ap.chute_open(80, "open"))
        self.assertTrue(ap.chute_open(15, "armed"))
        self.assertFalse(ap.chute_open(900, "armed"))


class SolarPower(unittest.TestCase):
    """Kerbolsegler flight 1 (06.12.2026, same probe): panels stayed retracted."""
    def test_retracted_panels_are_refused(self):
        self.assertEqual(ap.solar_power_problem("Sun", [(False, 0.0, 0.0), (False, 0.0, 0.0)]),
                         "solar panels not extended")

    def test_planet_shadow_is_fine_once_extended(self):
        for body in ("Kerbin", "Eve"):
            self.assertIsNone(ap.solar_power_problem(body, [(True, 0.0, 0.0), (True, 0.0, 0.0)]))

    def test_sun_needs_power(self):
        self.assertIsNotNone(ap.solar_power_problem("Sun", [(True, 0.0, 0.0)]))
        self.assertIsNone(ap.solar_power_problem("Sun", [(True, 6.1, 1.0), (True, 6.1, 1.0)]))


class FaceSun(unittest.TestCase):
    """Dunamilan flight 1 (07.12.2026): fixed OX-4L panels, nose on the orbit normal."""
    def test_roll_from_the_game(self):
        # roll 0 -> Sun at (0.315, -0.008, 0.949); the game then confirmed -18.4.
        self.assertAlmostEqual(ap.roll_to_face_sun(0, (0.315, -0.008, 0.949)), -18.4, delta=.2)
        # wrong way (roll +18.4) leads back to the same roll
        self.assertAlmostEqual(ap.roll_to_face_sun(18.4, (0.598, -0.008, 0.801)), -18.4, delta=.4)

    def test_already_facing(self):
        self.assertAlmostEqual(ap.roll_to_face_sun(-18.4, (0.0, 0.0, 1.0)), -18.4)

    def test_sun_on_the_shaded_side_turns_half_round(self):
        self.assertAlmostEqual(abs(ap.roll_to_face_sun(0, (0.0, 0.0, -1.0))), 180)

    def test_result_stays_in_range(self):
        for roll in (-170, 0, 170):
            for sun in ((1, 0, 0), (-1, 0, 0), (.7, 0, -.7)):
                self.assertTrue(-180 <= ap.roll_to_face_sun(roll, sun) < 180)


if __name__ == "__main__":
    unittest.main()


class EncounterBeatsMiss(unittest.TestCase):
    """Dunamilan flight 1 (07.12.2026, Duna): misses just outside the sphere of
    influence won, because only an encounter paid the polar penalty."""
    def test_encounter_beats_a_near_miss(self):
        ttg = 20 * 21_600.0
        miss = ap.course_cost(ap.Course(miss=EVE_SOI + 500_000, v_inf=1000, time_to_go=ttg), 0)
        hit = ap.course_cost(ap.Course(periapsis=130_000, v_inf=1000, time_to_go=ttg, inclination=0), 40)
        self.assertLess(hit, miss)

    def test_any_plane_costs_the_same(self):
        ttg = 20 * 21_600.0
        polar = ap.course_cost(ap.Course(periapsis=130_000, v_inf=1000, time_to_go=ttg, inclination=90), 0)
        flat = ap.course_cost(ap.Course(periapsis=130_000, v_inf=1000, time_to_go=ttg, inclination=10), 0)
        self.assertAlmostEqual(polar, flat)


class CoastStepTest(unittest.TestCase):
    """19.12.2026, Evereiher flight 2: a grazing pass of Kerbin's sphere."""

    def test_grazing_kerbin_pass_is_crossed(self):
        self.assertEqual(ap.coast_step("Kerbin", 55656921, 1198, 57497036), "through_sphere")

    def test_coast_to_eve_crosses_the_next_sphere(self):
        self.assertEqual(ap.coast_step("Sun", 1e6, 5e5, math.inf), "through_sphere")

    def test_plain_warp_when_no_sphere_comes_first(self):
        self.assertEqual(ap.coast_step("Sun", 1e6, 9e6, 2e6), "to_target")
        self.assertEqual(ap.coast_step("Sun", 1e6, math.nan, 2e6), "to_target")

    def test_done_at_eve_or_target(self):
        self.assertEqual(ap.coast_step("Eve", 0, 1, math.inf), "done")
        self.assertEqual(ap.coast_step("Sun", 2e6, 1, 2e6), "done")

    def test_errors(self):
        self.assertNotIn(ap.coast_step("Kerbin", 0, math.nan, 10), ("done", "to_target", "through_sphere"))
        self.assertNotIn(ap.coast_step("Sun", 0, math.nan, math.inf), ("done", "to_target", "through_sphere"))


class CorrectionRejectedTest(unittest.TestCase):
    def test_zero_burn_is_accepted_when_nothing_pays_off(self):
        # Evereiher flight 2, Correction4: 0 m/s found, cost unchanged.
        self.assertFalse(ap.correction_rejected(False, 0.0, 880.2, 880.2))

    def test_real_burn_that_does_not_help_is_rejected(self):
        self.assertTrue(ap.correction_rejected(False, 5.0, 900.0, 880.0))
        self.assertFalse(ap.correction_rejected(False, 5.0, 870.0, 880.0))

    def test_final_correction_has_its_own_checks(self):
        self.assertFalse(ap.correction_rejected(True, 5.0, 900.0, 880.0))


class UplinkTest(unittest.TestCase):
    def test_elevation_overhead_and_horizon(self):
        site = (700_000.0, 0.0, 0.0)
        self.assertAlmostEqual(ap.elevation_deg(site, (1_700_000.0, 0.0, 0.0)), 90.0)
        self.assertAlmostEqual(ap.elevation_deg(site, (700_000.0, 0.0, 1_000_000.0)), 0.0, places=6)
        self.assertLess(ap.elevation_deg(site, (-1_700_000.0, 0.0, 0.0)), 0)

    def test_rotation_about_spin_axis(self):
        p = ap.rotate_about_y((1.0, 2.0, 0.0), math.pi / 2)
        self.assertAlmostEqual(p[0], 0.0)
        self.assertAlmostEqual(p[1], 2.0)
        self.assertAlmostEqual(p[2], -1.0)

    def test_first_pass(self):
        samples = [(0, -40), (30, -5), (60, 12), (90, 25), (120, 60)]
        self.assertEqual(ap.first_pass(samples, 20), 90)
        self.assertIsNone(ap.first_pass(samples[:3], 20))
