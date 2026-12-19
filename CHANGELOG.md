# Changelog

## v0.1.1 (2026-12-19)

- Probe data uplink: with no signal at touchdown the autopilot predicts the orbiter's next pass
  (at least 20° above the probe's horizon), warps with the orbiter active, switches to the probe and
  sends (`send_probe_data`, `--send-probe-data`). In the game: signal 0.75 at the next pass, both
  experiments sent.
- `--load-checkpoint` closes the throttle right after loading (a checkpoint saved after a burn can
  have it open).

## v0.1 (2026-12-19)

- First full flight in KSP: launch pad to Eve without manual input; capture 911 m/s into
  121 × 1,020 km, probe released and landed with all 7 parts (4.36 bar, 380 K), orbiter kept 1,795 m/s.
- Probe phases: `probe_release` (periapsis to 40 km, probe end retrograde, decouple),
  `orbiter_raise`, `probe_descent` (heat shield first, parachute armed "when safe"),
  `probe_science` (sends only with a signal above 0, otherwise keeps the data).
- Craft: 1.25 m heat shield, battery between shield and core; solar panels and the RA-2 relay dish
  on the transfer tank (a dish inside the fairing pierced it and broke a panel at the jettison).
- Spheres of influence are crossed at 1x (`cross_sphere`): crossed during time warp, the exit from
  Kerbin left the vessel jumping back into Kerbin's sphere. `coast` warps through grazing passes.
- `periapsis_change_dv` works anywhere on the orbit, not only at the apoapsis.
- An early course correction that finds nothing worth burning no longer aborts (`correction_rejected`).
- Transfer planner defaults to Kerbin -> Eve.
- Mission concept and delta-v budget.
