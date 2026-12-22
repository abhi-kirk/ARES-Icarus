"""One OpenRocket process, many flights of the same airframe."""

from __future__ import annotations

import math
import os
from pathlib import Path

import numpy as np
import orhelper

from hprsim.config import Case


def find_install(app: Path | None) -> tuple[Path, Path]:
    if app is None:
        env = os.environ.get("OPENROCKET_APP")
        app = Path(env) if env else Path("/Applications/OpenRocket.app")
    jar_dir = app / "Contents/Resources/app/jar"
    jars = sorted(jar_dir.glob("OpenRocket-*.jar"))
    jvm = app / "Contents/Resources/jre.bundle/Contents/Home/lib/server/libjvm.dylib"
    if not jars or not jvm.is_file():
        raise FileNotFoundError(
            f"OpenRocket jar or its bundled Java was not found under {app}. "
            "Set OPENROCKET_APP to the app directory."
        )
    return jars[-1], jvm


class FlightSession:
    def __init__(self, case: Case):
        self.case = case
        self._instance = None
        self._helper = None
        self.rocket = None
        self.sim = None
        self._motor_config = None
        self._chute = None

    def __enter__(self) -> "FlightSession":
        jar, jvm = find_install(self.case.openrocket_app)
        self._instance = orhelper.OpenRocketInstance(
            jar=str(jar),
            jvm=str(jvm),
            log_level="ERROR",
            jvm_args=["-Djava.awt.headless=true"],
        )
        self._instance.__enter__()
        self._helper = orhelper.Helper(self._instance)
        self._prepare()
        return self

    def __exit__(self, *exc) -> None:
        if self._instance is None:
            return
        self._instance.__exit__(*exc)

    def _walk_booster(self):
        rocket = self.rocket
        stage = rocket.getChild(0)
        mount = chute = None
        for i in range(stage.getChildCount()):
            component = stage.getChild(i)
            if component.getClass().getSimpleName() != "BodyTube":
                continue
            for j in range(component.getChildCount()):
                child = component.getChild(j)
                kind = child.getClass().getSimpleName()
                if kind == "InnerTube":
                    mount = child
                elif kind == "Parachute":
                    chute = child
        if mount is None or chute is None:
            raise RuntimeError("the rocket file has no motor tube or parachute")
        return mount, chute

    def _prepare(self) -> None:
        core = self._instance.openrocket_core
        doc = self._helper.load_doc(str(self.case.rocket_file))
        self.rocket = doc.getRocket()
        mount, chute = self._walk_booster()
        self._chute = chute
        chute_m = self.case.spreads["chute_diameter"].mean_si if "chute_diameter" in self.case.spreads else None
        if chute_m is not None:
            chute.setDiameter(chute_m)
        mount.setMotorMount(True)

        motor = core.startup.Application.getMotorSetDatabase().findMotors(
            None, None, self.case.motor_manufacturer, self.case.motor_designation, float("nan"), float("nan")
        )
        if motor.size() != 1:
            raise RuntimeError(
                f"expected one {self.case.motor_manufacturer} {self.case.motor_designation}, found {motor.size()}"
            )
        self.motor = motor.get(0)

        flight_config = self.rocket.createFlightConfiguration(None)
        config_id = flight_config.getFlightConfigurationID()
        self.rocket.setSelectedConfiguration(config_id)
        motor_config = core.motor.MotorConfiguration(mount, config_id)
        motor_config.setMotor(self.motor)
        motor_config.setEjectionDelay(self.case.primary_delay_s)
        mount.setMotorConfig(motor_config, config_id)
        flight_config.addMotor(motor_config)
        self._motor_config = motor_config

        # The override replaces the file's calculated empty mass. The motor
        # mass stays outside that override, which matches a motor-out weigh-in.
        self.rocket.setMassOverridden(True)
        self.rocket.setSubcomponentsOverriddenMass(True)
        self.rocket.setCGOverridden(True)
        self.rocket.setSubcomponentsOverriddenCG(True)

        self.sim = core.document.Simulation(doc, self.rocket)
        self.sim.setFlightConfigurationId(config_id)
        options = self.sim.getOptions()
        options.setWindModelType(core.models.wind.WindModelType.AVERAGE)
        options.setWindSpeedDeviation(0.0)
        options.setWindTurbulenceIntensity(0.0)
        options.setLaunchIntoWind(True)
        options.setISAAtmosphere(False)
        options.setLaunchAltitude(self.case.altitude_m)
        options.setLaunchLatitude(self.case.latitude_deg)
        options.setLaunchLongitude(self.case.longitude_deg)
        doc.addSimulation(self.sim)

    def fly(self, drawn: dict[str, float], delay_s: float) -> dict:
        """Fly one sample. `drawn` values are SI, except angles in degrees."""
        self.rocket.setOverrideMass(drawn["empty_mass"])
        self.rocket.setOverrideCGX(drawn["cg_from_nose"])
        if "chute_diameter" in drawn:
            self._chute.setDiameter(drawn["chute_diameter"])
        self._motor_config.setEjectionDelay(float(delay_s))

        options = self.sim.getOptions()
        options.setLaunchRodLength(drawn["rail_length"])
        options.setLaunchRodAngle(math.radians(drawn["rail_angle"]))
        options.setWindSpeedAverage(max(0.0, drawn["wind_speed"]))
        options.setWindDirection(math.radians(drawn["wind_direction"] % 360.0))
        options.setLaunchTemperature(drawn["temperature"])
        options.setLaunchPressure(drawn["pressure"])

        self._helper.run_simulation(self.sim)
        description = str(self.sim.getStatusDescription())
        data = self.sim.getSimulatedData()
        row = {
            "delay_s": delay_s,
            "apogee_m": float(data.getMaxAltitude()),
            "time_to_apogee_s": float(data.getTimeToApogee()),
            "optimum_delay_s": float(data.getOptimumDelay()),
            "rail_exit_mps": float(data.getLaunchRodVelocity()),
            "landing_mps": float(data.getGroundHitVelocity()),
            "deploy_mps": float(data.getDeploymentVelocity()),
            "max_velocity_mps": float(data.getMaxVelocity()),
            "flight_s": float(data.getFlightTime()),
            "status": "up to date" if "Up to date" in description else description,
        }
        if row["apogee_m"] <= 0:
            row["stability_min_cal"] = float("nan")
            row["stability_burnout_cal"] = float("nan")
            row["liftoff_mass_kg"] = float("nan")
            row["drift_m"] = float("nan")
            return row

        series = self._helper.get_timeseries(
            self.sim,
            [
                "TYPE_TIME",
                "TYPE_STABILITY",
                "TYPE_MASS",
                "TYPE_THRUST_FORCE",
                "TYPE_POSITION_XY",
                "TYPE_VELOCITY_Z",
                "TYPE_VELOCITY_TOTAL",
            ],
        )
        time = np.array(series["TYPE_TIME"], dtype=float)
        stability = np.array(series["TYPE_STABILITY"], dtype=float)
        mass = np.array(series["TYPE_MASS"], dtype=float)
        thrust = np.array(series["TYPE_THRUST_FORCE"], dtype=float)
        drift = np.array(series["TYPE_POSITION_XY"], dtype=float)
        vertical = np.array(series["TYPE_VELOCITY_Z"], dtype=float)
        speed = np.array(series["TYPE_VELOCITY_TOTAL"], dtype=float)
        # Off the rail the rocket is still at a large angle of attack, and the
        # margin there is not the small-angle stability. Take the minimum once
        # the rocket is past 30 m/s, about 100 ft/s, with the angle of attack
        # settled. Burnout margin is recorded separately.
        burning = (thrust > 1.0) & (speed > 30.0)
        if not np.any(burning):
            burning = thrust > 1.0
        if np.any(burning):
            row["stability_min_cal"] = float(np.nanmin(stability[burning]))
            last = int(np.where(thrust > 1.0)[0][-1])
            row["stability_burnout_cal"] = float(stability[last])
        else:
            row["stability_min_cal"] = float("nan")
            row["stability_burnout_cal"] = float("nan")
        thrusting = np.where(thrust > 20.0)[0]
        row["liftoff_mass_kg"] = float(mass[int(thrusting[0])]) if thrusting.size else float(mass[0])
        finite_drift = drift[np.isfinite(drift)]
        row["drift_m"] = float(finite_drift[-1]) if finite_drift.size else float("nan")
        finite_vertical = np.where(np.isfinite(vertical))[0]
        if finite_vertical.size:
            row["landing_mps"] = abs(float(vertical[finite_vertical[-1]]))
        deploy_t = _deployment_time(self._helper, self.sim)
        if deploy_t is not None and time.size:
            index = int(np.nanargmin(np.abs(time - deploy_t)))
            # Vertical speed is the opening the chute and the airframe feel.
            # Total speed at apogee still includes the sideways arc.
            row["deploy_mps"] = abs(float(vertical[index]))
            row["deploy_total_mps"] = abs(float(speed[index]))
        return row


def _deployment_time(helper, simulation):
    for event, times in helper.get_events(simulation).items():
        if "RECOVERY_DEVICE_DEPLOYMENT" in str(event):
            values = np.array(times, dtype=float).ravel()
            if values.size:
                return float(values[0])
    return None
