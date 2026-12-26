# RocketPy Notes (Post-Flight 2)

Notes on what [RocketPy](https://github.com/RocketPy-Team/RocketPy) is, how it pairs with OpenRocket, and how to start using it on `Icarus-I` **after Flight 2**.

Flight 2 preflight stays on OpenRocket (`sim/`) so we keep one proven baseline while adding the avionics bay and flying the passive Blue Raven 2. Once we have real Flight 2 telemetry in hand, RocketPy gives us a pure-Python 6-DOF simulator to compare against both OpenRocket and the real flight log.

---

## OpenRocket vs. RocketPy

We do not need to pick one over the other. They do different jobs well and work best together:

- **OpenRocket (`sim/`):** Good for kit geometry (`.rkt` / `.ork`), motor library lookup, quick stability checks, optimum delay sizing, and computing the airframe drag curve (`Cd` vs. Mach).
- **RocketPy (Python):** Good for 6-DOF flight math, real weather and upper-level wind profiles (NOAA / GFS / RAP), Monte Carlo landing clouds, built-in sensitivity analysis, simulated IMU/baro sensors, and direct flight-vs-sim comparisons.

Typical workflow: get the airframe geometry, moments of inertia, and drag curve from OpenRocket, then pass those numbers into RocketPy.

---

## How RocketPy Is Organized

Every RocketPy simulation is built from four main objects:

1. **`Environment`** — Launch site (lat, lon, elevation), launch date/time (UTC), and atmosphere/wind model (standard atmosphere, live forecast, historical reanalysis, or custom wind table).
2. **`SolidMotor`** — Thrust curve (`.eng` or `.rse` file), dry mass, dry inertia, grain layout, and burn time.
3. **`Rocket`** — Dry airframe mass, dry inertia, center of mass, drag curves (`power_off_drag` and `power_on_drag`), rail buttons, nose cone, fins, parachute, and optional virtual sensors.
4. **`Flight`** — Combines `Environment`, `Rocket`, rail length, rail tilt, and launch heading, then integrates the full 6-DOF trajectory.

Three extra modules are especially useful after Flight 2:

- **`FlightComparator`** (`rocketpy.simulation.FlightComparator`) — Compares a RocketPy `Flight` against external time-series data (such as a Blue Raven 2 log or an OpenRocket export), automatically aligns different time steps, and reports error metrics (RMSE, MAE) and side-by-side plots.
- **Virtual Sensors** (`Accelerometer`, `Gyroscope`, `Barometer`, `GnssReceiver`) — Attach to the `Rocket` to simulate noisy sensor streams during a flight.
- **Stochastic & Monte Carlo** (`StochasticEnvironment`, `StochasticSolidMotor`, `StochasticRocket`, `StochasticFlight`, `MonteCarlo`, `SensitivityModel`) — Wrap nominal objects with input uncertainties to run dispersion clouds and see which inputs drive apogee, drift, and landing speed.

---

## Gotchas to Watch Out For

A few small details trip up almost everyone coming from OpenRocket:

- **Coordinate system (`nose_to_tail` vs. `tail_to_nose`):** RocketPy defaults to `tail_to_nose`, while our bench CG readings (`29.2 in` from the nose tip) and OpenRocket measure from the nose tip back. Pass `coordinate_system_orientation="nose_to_tail"` with origin `0` at the nose tip so every position is positive and matches the tape measure.
- **SI units everywhere:** Use meters, kilograms, and seconds for dimensions, mass, and inertia.
- **Rail angle convention:** RocketPy's `inclination` is measured from the **horizontal** (`90` = straight up, `85` = 5° off vertical). That is the flip side of `rail_angle` in `sim/`, where `5` means 5° off vertical.
- **No direct `.rkt` or `.ork` import:** RocketPy does not read RockSim or OpenRocket kit files directly. You supply:
  - the thrust curve (`.eng` / `.rse`, e.g. AeroTech `H100W` from [ThrustCurve](https://www.thrustcurve.org/)),
  - the drag curves (`power_off_drag` and `power_on_drag` as `Mach, Cd` CSVs exported from OpenRocket), and
  - the dry airframe moments of inertia `(I_xx, I_yy, I_zz)` about the dry CG (also readable from OpenRocket).
- **Parachute size is `cd_s`, not diameter:** RocketPy takes `cd_s = Cd × Area` (in m²), not a 42-inch diameter. For a 42" chute, compute the circular area in m² and multiply by the chute's `Cd`.
- **Motor-eject delay trigger:** For single-deploy motor ejection, trigger the parachute at a fixed time after liftoff (`burn_time + delay_s`) via a simple trigger function rather than `"apogee"`, so the sim reflects the actual drilled delay (e.g., 8 s).

---

## Step-by-Step Plan (After Flight 2)

Do these in order once Flight 2 flies and the Blue Raven 2 `.xlsx` export is saved in `icarus-i/flights/`:

### 1. Install and run one built-in example
RocketPy needs Python 3.10+. Install it into a fresh virtual environment:

```bash
pip install rocketpy
# Optional extras when ready for Monte Carlo / sensitivity:
pip install "rocketpy[monte-carlo]"
```

Run the official "First Simulation" example from the [RocketPy docs](https://docs.rocketpy.org/en/latest/user/first_simulation.html) to get comfortable with `env.info()`, `motor.info()`, `rocket.info()`, and `flight.all_info()`.

### 2. Build a nominal `Icarus-I` Flight 2 model
Model the Flight 2 configuration (`LOC IV` + `EB-390` avionics bay + Blue Raven 2 + `H100W-14A`):

- **Site:** Snow Ranch (`37.94828`, `-120.79439`, elevation `93 m`), with Flight 2 launch date/time (UTC) and either launch-day reanalysis weather or measured surface wind.
- **Inputs from bench & OpenRocket:** Measured packed dry mass and CG (from `nose_to_tail`), OpenRocket dry inertia, OpenRocket `Cd` vs. Mach drag curve, AeroTech `H100W` `.eng` file, 42" chute `cd_s`, 6 ft (`1.829 m`) rail, and actual launch rail tilt/heading.
- **Sanity check:** Compare RocketPy's nominal apogee, rail-exit speed, stability margin, and landing speed against the OpenRocket Flight 2 preflight run in `sim/`. Resolve any big gap before looking at telemetry.

### 3. Compare against real Flight 2 Blue Raven 2 data
Parse the Blue Raven 2 log with `sim/hprsim/blueraven.py` (aligned to liftoff `t0`), then pass the measured channels into `FlightComparator`:

- Compare barometric altitude, vertical speed, axial acceleration, and apogee timing across three series: **Blue Raven 2 (real)**, **RocketPy**, and **OpenRocket**.
- Compare attitude / tilt during boost and coast against the Blue Raven 2 quaternion output to see how well wind and weathercocking were modeled.
- Check whether small tweaks to drag scale or launch-day wind profile close the residual.

### 4. Test RocketPy's virtual sensors
Attach RocketPy's `Accelerometer`, `Gyroscope`, and `Barometer` to the `Icarus-I` model using noise levels estimated from the Blue Raven 2 pad-idle data. Compare the simulated sensor readings against the real 500 Hz IMU and baro traces.

### 5. Run a RocketPy Monte Carlo & sensitivity check
Wrap the nominal Flight 2 model in `StochasticEnvironment`, `StochasticSolidMotor`, `StochasticRocket`, and `StochasticFlight`, using the same measurement tolerances as `sim/` (mass, CG, rail angle, wind speed/direction, drag multiplier). Run `MonteCarlo` and `SensitivityModel`, then compare:

- Does the real Flight 2 apogee and landing drift fall inside RocketPy's predicted cloud?
- Do RocketPy's top sensitivity drivers match the Spearman chart from OpenRocket (`sim/`)?

---

## Reference Docs

- [First Simulation](https://docs.rocketpy.org/en/latest/user/first_simulation.html) — end-to-end walkthrough of the 4 core classes.
- [Positions & Coordinate Systems](https://docs.rocketpy.org/en/latest/user/positions.html) — how `nose_to_tail` and `tail_to_nose` origins work.
- [Flight Comparator](https://docs.rocketpy.org/en/latest/user/flight_comparator.html) — comparing a RocketPy flight against real flight-computer data or OpenRocket.
- [Working with Stochastic Objects](https://docs.rocketpy.org/en/latest/user/stochastic.html) — defining input uncertainties for Monte Carlo runs.
- [Sensitivity Analysis](https://docs.rocketpy.org/en/latest/user/sensitivity.html) — quantifying which inputs drive flight outcomes.
