import * as Tooltip from "@radix-ui/react-tooltip";
import { Pause, Play } from "lucide-react";
import { useEffect, useRef, useState, type CSSProperties, type PointerEvent as ReactPointerEvent } from "react";
import { FlightView } from "../FlightView";
import { OrbitalStage, phaseOf, playbackRate } from "./CoastLook";
import {
  NOMINAL_CASE,
  caseFromSearch,
  faultsActive,
  sameCase,
  withController,
  withDivert,
  withKnob,
  withWorld,
  type ControllerName,
  type FlightCase,
  type KnobKey,
  type WorldName,
} from "../flight/case";
import { type FlightSignal } from "../flight/chart";
import { earthAirDensity, endTime, sampleAt, type Sample } from "../flight/samples";
import { SimulatorConsole, CONTROLLERS, type StartMode } from "../flight/SimulatorConsole";
import { SimulatorPlots } from "../flight/SimulatorPlots";
import { useFlightStream, type Join } from "../flight/useFlightStream";

const TIP_DELAY_MS = 400;
const TIP_SKIP_MS = 300;
const SIDE_MIN = 260;
const SIDE_DEFAULT = 480;
const PLOTS_MIN = 300;
const PLOTS_DEFAULT = 420;
const PICTURE_MIN = 180;

function formatTime(time: number): string {
  return `${time.toFixed(1)} s`;
}

function insertionRate(time: number): number {
  if (time < 14) return 1;
  const u = Math.min(1, Math.max(0, (time - 14) / 12));
  const opening = u * u * (3 - 2 * u);
  return 1 + 7 * opening;
}

function formatMeters(value: number): string {
  return `${value.toFixed(0)} m`;
}

function formatRate(value: number): string {
  return `${value.toFixed(1)} m/s`;
}

function formatDensity(value: number): string {
  return `${value.toFixed(3)} kg/m³`;
}

function readoutDensity(sample: Sample | null, world: WorldName): number {
  if (sample?.rho !== undefined) return sample.rho;
  if (world === "moon") return 0;
  return earthAirDensity(sample?.z ?? 0);
}

function startSample(flight: FlightCase): Sample {
  const sim = flight.simulation;
  return {
    t: 0,
    x: sim.initial_x_pos,
    y: sim.initial_y_pos,
    z: sim.initial_z_pos,
    vx: sim.initial_x_velocity,
    vy: sim.initial_y_velocity,
    vz: sim.initial_z_velocity,
    fuel: sim.initial_fuel,
    fx: 0,
    fy: 0,
    fz: 0,
    padX: sim.initial_pad_x_pos,
    padY: sim.initial_pad_y_pos,
    roll: 0,
    pitch: 0,
    yaw: 0,
    gimbalX: 0,
    gimbalY: 0,
  };
}

function touchdownOf(samples: Sample[]): { miss: string; speed: string; burned: string } | null {
  if (samples.length === 0) return null;
  const first = samples[0];
  const last = samples[samples.length - 1];
  const miss = Math.hypot(last.x - last.padX, last.y - last.padY);
  const burned = Math.max(0, first.fuel - last.fuel);
  return {
    miss: miss.toFixed(1),
    speed: Math.abs(last.vz).toFixed(2),
    burned: burned.toFixed(0),
  };
}

function landingSignals(flight: FlightCase, manual: boolean, current: FlightSignal[]): FlightSignal[] {
  if (manual) return current;
  if (flight.simulation.fault_type !== "none" && flight.simulation.nav_mode === "mekf") return ["resAz", "gimbal"];
  if (flight.simulation.fault_type !== "none") return ["thrust", "qAlpha"];
  if (flight.simulation.nav_mode === "mekf") return ["resAz", "nisAlt"];
  return ["thrust", "rate"];
}

export function SimulatorPage() {
  const stream = useFlightStream();
  const preset = caseFromSearch(typeof window === "undefined" ? "" : window.location.search);
  const [flight, setFlight] = useState<FlightCase>(preset ?? NOMINAL_CASE);
  const [sideWidth, setSideWidth] = useState(SIDE_DEFAULT);
  const [plotsWidth, setPlotsWidth] = useState(PLOTS_DEFAULT);
  const [world, setWorld] = useState<WorldName>("earth");
  const [limitsOpen, setLimitsOpen] = useState(true);
  const [faultsOpen, setFaultsOpen] = useState(Boolean(preset && faultsActive(preset)));
  const [startMode, setStartMode] = useState<StartMode>("off");
  const [join, setJoin] = useState<Join>(preset ? "landing" : "insertion");
  const [signals, setSignals] = useState<FlightSignal[]>(preset ? landingSignals(preset, false, ["thrust", "rate"]) : ["speed", "thrust"]);
  const [playController, setPlayController] = useState<ControllerName>(preset?.simulation.controller ?? "mpc");

  const draftRef = useRef<FlightCase>(preset ?? NOMINAL_CASE);
  const scrubbing = useRef(false);
  const signalsManualRef = useRef(false);

  const {
    samples,
    time,
    playing,
    done,
    note,
    pending,
    waiting,
    compare,
    samplesRef,
    playingRef,
    doneRef,
    pendingRef,
    timeRef,
    joinRef,
    flownRef,
    setTime,
    setPlaying,
    setNote,
    loadJoin,
    fly,
    compareAll,
    stopCompare,
    playRun,
    clearCompare,
  } = stream;

  function applyJoin(next: Join) {
    joinRef.current = next;
    setJoin(next);
    signalsManualRef.current = false;
    if (next === "insertion") setSignals(["speed", "thrust"]);
    if (next === "return") setSignals(["speed", "heat"]);
    if (next === "landing") setSignals(landingSignals(draftRef.current, false, ["thrust", "rate"]));
    loadJoin(next);
  }

  useEffect(() => {
    if (preset) {
      joinRef.current = "landing";
      setJoin("landing");
      setWorld("earth");
      setFaultsOpen(true);
      draftRef.current = preset;
      setFlight(preset);
      setPlayController(preset.simulation.controller);
      void fly(preset);
      return;
    }
    applyJoin("insertion");
    // The first picture is the insertion, unless a matrix cell asked for a live fault.
    // eslint-disable-next-line react-hooks/exhaustive-deps
  }, []);

  useEffect(() => {
    let frame = 0;
    let last = performance.now();
    const tick = (now: number) => {
      const elapsed = Math.min(0.05, (now - last) / 1000);
      last = now;
      if (playingRef.current && !scrubbing.current) {
        const list = samplesRef.current;
        const end = endTime(list);
        if (list.length > 0) {
          const here = sampleAt(list, timeRef.current);
          const rate =
            joinRef.current === "landing" ? 1 : joinRef.current === "insertion" ? insertionRate(timeRef.current) : playbackRate(here, timeRef.current);
          const next = Math.min(timeRef.current + elapsed * rate, end);
          timeRef.current = next;
          if (next >= end && doneRef.current) {
            playingRef.current = false;
            setPlaying(false);
          }
          setTime(next);
        }
      }
      frame = requestAnimationFrame(tick);
    };
    frame = requestAnimationFrame(tick);
    return () => cancelAnimationFrame(frame);
  }, [doneRef, joinRef, playingRef, samplesRef, setPlaying, setTime, timeRef]);

  function settle(next: FlightCase) {
    setFlight(next);
    draftRef.current = next;
    clearCompare();
    setPlayController(next.simulation.controller);
    if (!signalsManualRef.current) setSignals(landingSignals(next, false, signals));
    if (faultsActive(next)) setFaultsOpen(true);
    if (joinRef.current !== "landing") return;
    if (sameCase(next, flownRef.current ?? NOMINAL_CASE) && !pendingRef.current) return;
    void fly(next);
  }

  function onKnob(key: KnobKey, value: number) {
    const next = withKnob(draftRef.current, key, value);
    draftRef.current = next;
    setFlight(next);
    if (key === "offset" || key === "cross" || key === "along" || key === "across") setStartMode("off");
  }

  function release() {
    settle(draftRef.current);
  }

  function onCase(next: FlightCase, flyNow: boolean) {
    draftRef.current = next;
    setFlight(next);
    if (flyNow) settle(next);
  }

  function chooseJoin(next: Join) {
    if (next === joinRef.current) {
      if (next === "landing") {
        void fly(draftRef.current);
        return;
      }
      timeRef.current = 0;
      setTime(0);
      playingRef.current = true;
      setPlaying(true);
      return;
    }
    applyJoin(next);
  }

  function chooseWorld(nextWorld: WorldName) {
    clearCompare();
    if (nextWorld === "earth") {
      setWorld("earth");
      const back = withWorld(draftRef.current, "earth");
      draftRef.current = back;
      setFlight(back);
      applyJoin("insertion");
      return;
    }
    joinRef.current = "landing";
    setJoin("landing");
    setSignals(landingSignals(draftRef.current, false, ["thrust", "rate"]));
    let next = withWorld(draftRef.current, nextWorld);
    let mode = startMode;
    if (nextWorld === "moon" && mode === "off") {
      next = withDivert(next, true);
      mode = "divert";
    } else if (mode === "divert") {
      next = withDivert(next, true);
    } else if (mode === "drop") {
      next = withDivert(next, false);
    }
    draftRef.current = next;
    setWorld(nextWorld);
    setStartMode(mode);
    settle(next);
  }

  function chooseDivert(on: boolean) {
    const next = withDivert(draftRef.current, on);
    draftRef.current = next;
    setStartMode(on ? "divert" : "drop");
    settle(next);
  }

  function clearStart() {
    setStartMode("off");
    void fly(draftRef.current);
  }

  function chooseController(nextController: ControllerName) {
    if (joinRef.current !== "landing") {
      setNote("This join plays the recorded PID flight. The controller flies the landing.");
      return;
    }
    const next = withController(draftRef.current, nextController);
    draftRef.current = next;
    settle(next);
  }

  const shown = sampleAt(samples, time);
  const preview = startSample(flight);
  const live = pending ? preview : shown;
  const duration = Math.max(endTime(samples), 0.01);
  const bands = {
    floorKn: flight.simulation.thrust_min / 1000,
    ceilingKn: flight.simulation.thrust_max / 1000,
    gimbalDeg: flight.simulation.gimbal_max_deg,
  };
  const orbital = world === "earth" && join !== "landing";
  const controller = join === "landing" ? flight.simulation.controller : "pid";
  const controllerLine =
    join === "insertion"
      ? "The pitch program flies this climb. PID, MPC, and SCvx take the ship once it is near the pad."
      : join === "return"
        ? "The entry law flies this return. The recording lands with PID."
        : (CONTROLLERS.find((item) => item.id === controller)?.line ?? CONTROLLERS[1].line);
  const landed = !pending && done && samples.length > 0 && time >= endTime(samples) - 0.05;
  const onThePad = (samples[samples.length - 1]?.z ?? 1) < 5;
  const score = landed && onThePad ? touchdownOf(samples) : null;
  const playRate = join === "landing" ? 1 : join === "insertion" ? insertionRate(time) : playbackRate(shown, time);
  const shownRate = Math.round(playRate * 2) / 2;
  const rateLabel = playRate < 1.15 ? "real time" : Number.isInteger(shownRate) ? `${shownRate}×` : `${shownRate.toFixed(1)}×`;
  const liveSpeed = Math.hypot(live?.vx ?? 0, Math.hypot(live?.vy ?? 0, live?.vz ?? 0));
  const high = orbital && (live?.z ?? 0) > 6000;
  const thrustNow = Math.hypot(live?.fx ?? 0, Math.hypot(live?.fy ?? 0, live?.fz ?? 0));
  const phase = join === "insertion" ? (time < 18 ? "Separation" : thrustNow > 1000 ? "Ascent" : "Orbit") : phaseOf(live, time);
  const heatNow = Math.sqrt(Math.max(live?.rho ?? 0, 0)) * liveSpeed * liveSpeed * liveSpeed;

  function beginScrub() {
    scrubbing.current = true;
    playingRef.current = false;
    setPlaying(false);
  }

  function endScrub() {
    scrubbing.current = false;
  }

  function scrub(next: number) {
    if (pendingRef.current) return;
    if (!scrubbing.current) return;
    const end = endTime(samplesRef.current);
    const placed = Math.min(Math.max(0, next), end);
    timeRef.current = placed;
    playingRef.current = false;
    setPlaying(false);
    setTime(placed);
  }

  function onResizeDown(event: ReactPointerEvent<HTMLDivElement>) {
    if (event.button !== 0) return;
    const startX = event.clientX;
    const startWidth = sideWidth;
    const room = window.innerWidth - plotsWidth - PICTURE_MIN;
    event.currentTarget.setPointerCapture(event.pointerId);
    function move(next: PointerEvent) {
      const width = startWidth + (next.clientX - startX);
      setSideWidth(Math.min(room, Math.max(SIDE_MIN, width)));
    }
    function up() {
      window.removeEventListener("pointermove", move);
      window.removeEventListener("pointerup", up);
    }
    window.addEventListener("pointermove", move);
    window.addEventListener("pointerup", up);
  }

  function onPlotsResizeDown(event: ReactPointerEvent<HTMLDivElement>) {
    if (event.button !== 0) return;
    const startX = event.clientX;
    const startWidth = plotsWidth;
    const room = window.innerWidth - sideWidth - PICTURE_MIN;
    event.currentTarget.setPointerCapture(event.pointerId);
    function move(next: PointerEvent) {
      const width = startWidth + (startX - next.clientX);
      setPlotsWidth(Math.min(room, Math.max(PLOTS_MIN, width)));
    }
    function up() {
      window.removeEventListener("pointermove", move);
      window.removeEventListener("pointerup", up);
    }
    window.addEventListener("pointermove", move);
    window.addEventListener("pointerup", up);
  }

  function setSignal(index: number, next: FlightSignal) {
    signalsManualRef.current = true;
    setSignals((current) => current.map((item, itemIndex) => (itemIndex === index ? next : item)));
  }

  const shellStyle = {
    "--sim-side": `${sideWidth}px`,
    "--sim-plots": `${plotsWidth}px`,
  } as CSSProperties;

  return (
    <Tooltip.Provider delayDuration={TIP_DELAY_MS} skipDelayDuration={TIP_SKIP_MS}>
      <div className="frame is-sim">
        <div className="sim-shell" style={shellStyle}>
          <div className={world === "moon" ? "sim-view is-moon" : "sim-view"}>
            {orbital ? (
              <OrbitalStage key={join} samples={pending ? [] : samples} time={pending ? 0 : time} showBooster={join === "insertion"} />
            ) : (
              <FlightView
                sample={live}
                samples={pending ? [] : samples}
                time={pending ? 0 : time}
                world={world}
                windX={flight.simulation.wind_x_velocity}
                windY={flight.simulation.wind_y_velocity}
                gust={flight.simulation.gust_magnitude}
                gustHz={flight.simulation.gust_frequency}
                thrustFull={flight.simulation.thrust_max}
              />
            )}
            <div className="sim-readout">
              {pending ? (
                <span className="sim-wait" role="status">
                  {waiting ? "Waiting for a free engine." : compare.running ? `Running ${compare.step}/${compare.total} (${compare.label})...` : "Computing the burn."}
                </span>
              ) : null}
              {orbital ? <span>{phase}</span> : null}
              <span>ALT {high ? `${((live?.z ?? 0) / 1000).toFixed(1)} km` : formatMeters(live?.z ?? 0)}</span>
              {high ? <span>SPD {liveSpeed.toFixed(0)} m/s</span> : <span>VZ {formatRate(live?.vz ?? 0)}</span>}
              {join === "return" && high ? (
                <span>HEAT {heatNow.toExponential(2)}</span>
              ) : (
                <span>AIR {formatDensity(readoutDensity(live, world))}</span>
              )}
              <span>FUEL {(live?.fuel ?? 0).toFixed(0)} kg</span>
              {score ? (
                <>
                  <span>MISS {score.miss} m</span>
                  <span>TOUCH {score.speed} m/s</span>
                  <span>BURNED {score.burned} kg</span>
                </>
              ) : null}
            </div>
            <p className="sim-credit">
              Ship model:{" "}
              <a href="https://sketchfab.com/3d-models/spacex-starship-sn24-superheavy-bn7-cb1b096d64b443ef9f87dd0cf960cf47">
                SpaceX Starship SN24 Superheavy BN7
              </a>{" "}
              by <a href="https://sketchfab.com/clarence365">Clarence365</a>,{" "}
              <a href="https://creativecommons.org/licenses/by/4.0/">CC BY 4.0</a>
              {world === "moon" ? (
                <>
                  {" "}
                  Ground:{" "}
                  <a href="https://commons.wikimedia.org/wiki/File:Apollo_Basin-_Mare_in_a_Sea_of_Highlands_(LROCM114953774LE_thumb).png">
                    Apollo Basin floor
                  </a>
                  , LROC, NASA/GSFC/Arizona State University.
                </>
              ) : null}
            </p>
          </div>
          <aside className="sim-side" style={{ width: sideWidth }}>
            <div
              className="sim-resize"
              role="separator"
              aria-orientation="vertical"
              aria-label="Console width"
              onPointerDown={onResizeDown}
            />
            <SimulatorConsole
              flight={flight}
              world={world}
              join={join}
              startMode={startMode}
              limitsOpen={limitsOpen}
              faultsOpen={faultsOpen}
              controller={controller}
              controllerLine={controllerLine}
              note={note}
              compare={compare}
              onWorld={chooseWorld}
              onController={chooseController}
              onCompare={() => {
                if (joinRef.current !== "landing") return;
                clearCompare();
                void compareAll(draftRef.current);
              }}
              onStopCompare={stopCompare}
              onJoin={chooseJoin}
              onDivert={chooseDivert}
              onClearStart={clearStart}
              onKnob={onKnob}
              onRelease={release}
              onLimits={setLimitsOpen}
              onFaultsOpen={setFaultsOpen}
              onCase={onCase}
            />
          </aside>
          <div className={pending ? "sim-strip is-pending" : "sim-strip"}>
            <div className="sim-clock">
              <button
                type="button"
                className="play sim-play"
                aria-label={playing ? "Pause" : "Play"}
                aria-pressed={playing}
                disabled={pending}
                onClick={() => {
                  if (pendingRef.current) return;
                  if (!playing && time >= endTime(samples) - 1e-3 && done) {
                    timeRef.current = 0;
                    setTime(0);
                    setPlaying(true);
                    playingRef.current = true;
                    return;
                  }
                  playingRef.current = !playing;
                  setPlaying((value) => !value);
                }}
              >
                {playing ? <Pause size={18} strokeWidth={2.25} /> : <Play size={18} strokeWidth={2.25} />}
              </button>
              <label className="sim-clock-label" htmlFor="flight-time">
                T+ {formatTime(time)} · {rateLabel}
              </label>
              <input
                id="flight-time"
                className="sim-scrub"
                type="range"
                min={0}
                max={duration}
                step={0.01}
                value={Math.min(time, duration)}
                disabled={pending}
                onPointerDown={beginScrub}
                onPointerUp={endScrub}
                onPointerCancel={endScrub}
                onKeyDown={(event) => {
                  if (event.key.startsWith("Arrow")) beginScrub();
                }}
                onKeyUp={(event) => {
                  if (event.key.startsWith("Arrow")) endScrub();
                }}
                onChange={(event) => scrub(Number(event.target.value))}
              />
            </div>
          </div>
          <SimulatorPlots
            pending={pending}
            plotsWidth={plotsWidth}
            orbital={orbital}
            samples={samples}
            time={time}
            signals={signals}
            bands={bands}
            flight={flight}
            compare={compare}
            activeController={playController}
            onResizeDown={onPlotsResizeDown}
            onSignal={setSignal}
            onScrub={scrub}
            onPlayRun={(next) => {
              setPlayController(next);
              playRun(next);
            }}
          />
        </div>
      </div>
    </Tooltip.Provider>
  );
}
