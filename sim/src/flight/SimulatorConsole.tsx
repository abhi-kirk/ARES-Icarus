import * as Tooltip from "@radix-ui/react-tooltip";
import { Info } from "lucide-react";
import { useRef, type KeyboardEvent as ReactKeyboardEvent, type PointerEvent as ReactPointerEvent, type ReactElement } from "react";
import { MathText } from "../Formula";
import { follow } from "../route";
import {
  KNOBS,
  faultsActive,
  formatKnob,
  readKnob,
  withDropout,
  withFault,
  withNavMode,
  withSensorSeed,
  withWindToPlanner,
  type ControllerName,
  type FaultName,
  type FlightCase,
  type KnobKey,
  type KnobSpec,
  type NavMode,
  type WindToPlanner,
  type WorldName,
} from "./case";
import type { CompareState, Join } from "./useFlightStream";

const TAPES: { key: KnobKey; span: number; tick: number }[] = [
  { key: "height", span: 200, tick: 40 },
  { key: "descent", span: 40, tick: 5 },
];

const START: KnobKey[] = ["offset", "fuel"];
const OPEN_START: KnobKey[] = ["offset", "cross", "along", "across", "fuel"];
export type StartMode = "drop" | "divert" | "off";

const SEA: KnobKey[] = ["wind", "pad", "gust"];
const LIMITS: KnobKey[] = ["floor", "ceiling", "cone", "glide", "lag", "gimbal", "inertia"];

const WORLDS: { id: WorldName; label: string; tip: string }[] = [
  { id: "earth", label: "Earth", tip: "Air and wind, with a barge that can drift. Gravity is 9.81 m/s²." },
  { id: "moon", label: "Moon", tip: "No air and no wind. Gravity is 1.62 m/s², and the pad stays put." },
];

export const CONTROLLERS: { id: ControllerName; label: string; line: string; tip: string }[] = [
  {
    id: "pid",
    label: "PID",
    line: "PID pushes back on the error in height and position.",
    tip: "Pushes back on the error in height and position. It does not plan the whole burn ahead.",
  },
  {
    id: "mpc",
    label: "MPC",
    line: "MPC recomputes a path to the pad inside the thrust limits.",
    tip: "Recomputes a path to the pad and keeps the thrust between the floor and the ceiling.",
  },
  {
    id: "scvx",
    label: "SCvx",
    line: "SCvx chooses a path that soft-lands on less fuel.",
    tip: "Searches for a path that soft-lands on less fuel. The search is successive convexification.",
  },
];

const FAULTS: { id: FaultName; label: string; hint: string; tip: string }[] = [
  { id: "none", label: "None", hint: "The plant stays healthy for the whole burn.", tip: "No mid-burn fault. The engine and the gimbal stay as commanded." },
  { id: "thrust_drop", label: "Thrust drop", hint: "Cuts peak engine thrust mid-burn.", tip: "At the fault time the thrust ceiling falls. Severity 1 is a full cut." },
  { id: "gimbal_stuck", label: "Gimbal stuck", hint: "Freezes TVC angle at onset.", tip: "The engine bell holds the angle it had when the fault started." },
  { id: "gimbal_rate", label: "Gimbal rate", hint: "Caps gimbal slew rate.", tip: "The gimbal can still move, but only so many degrees per second." },
  { id: "cg_shift", label: "CG shift", hint: "Applies lateral CG torque offset.", tip: "The center of mass moves sideways, so thrust makes a steady torque." },
];

const GROUP_TIPS = {
  environment: "Earth has air, wind, and a barge that can drift. The Moon has no air, gravity of 1.62 m/s², and a pad that stays put.",
  controller: "How the ship steers the landing burn. All three use the same engines and the same limits.",
  start: "Where the flight starts. Insertion climbs from booster separation onto orbit. Return and Landing join that same mission later.",
  sea: "A steady wind, a short gust, and a barge that drifts. The Moon has none of these.",
  limits: "What the engine and the guidance are allowed to do during the burn.",
  faults: "A mid-burn plant fault, and whether the controller flies the true state or a noisy estimate.",
};

const KNOB_TIPS: Record<KnobKey, string> = {
  height: "Height above the ground when the burn starts.",
  descent: "Vertical speed at the start. A negative rate is a fall.",
  offset: "Distance ahead of the pad, along the approach, when the burn starts.",
  cross: "Distance to the side of the pad when the burn starts. Divert uses −40 m.",
  along: "Speed in the downrange direction at the start. Positive points the same way as a positive downrange.",
  across: "Speed in the crossrange direction at the start. Positive points the same way as a positive crossrange.",
  fuel: "Propellant on board at the start. The burn stops when this is gone or the ship is down.",
  wind: "A steady sideways wind during the burn.",
  pad: "How fast the landing barge drifts. The ship has to meet a moving deck.",
  gust: "A short extra shove of wind on top of the steady wind.",
  gain: "How hard PID pushes back when height or position is off. Used only with PID.",
  floor: "The least thrust the engine can make while it is lit. Below this it shuts off.",
  ceiling: "The most thrust the engine can make.",
  cone: "How far the thrust may lean off vertical. That lean is the pointing cone.",
  glide: "How far the ship may fly sideways for the height it has left. A tight glide cannot reach a far divert.",
  lag: "How long the engine takes to reach a commanded thrust.",
  gimbal: "How far the engine bell can tilt to steer the ship.",
  inertia: "How hard the ship is to rotate. A larger number turns more slowly.",
};

function snap(value: number, min: number, max: number, step: number): number {
  const steps = Math.round((value - min) / step);
  const next = min + steps * step;
  if (next < min) return min;
  if (next > max) return max;
  return next;
}

function specFor(key: KnobKey): KnobSpec {
  const spec = KNOBS.find((item) => item.key === key);
  if (!spec) throw new Error(`Missing knob ${key}`);
  return spec;
}

function useFigureDrag(
  spec: { min: number; max: number; step: number },
  value: number,
  range: number,
  pixels: number,
  onScrub: (next: number) => void,
  onCommit: () => void,
) {
  const drag = useRef<{ y: number; value: number } | null>(null);
  return {
    onPointerDown(event: ReactPointerEvent<HTMLDivElement>) {
      if (event.button !== 0) return;
      drag.current = { y: event.clientY, value };
      event.currentTarget.setPointerCapture(event.pointerId);
    },
    onPointerMove(event: ReactPointerEvent<HTMLDivElement>) {
      if (!drag.current) return;
      const dy = drag.current.y - event.clientY;
      onScrub(snap(drag.current.value + dy * (range / pixels), spec.min, spec.max, spec.step));
    },
    onPointerUp() {
      if (!drag.current) return;
      drag.current = null;
      onCommit();
    },
    onKeyDown(event: ReactKeyboardEvent<HTMLDivElement>) {
      if (event.key === "ArrowUp") onScrub(snap(value + spec.step, spec.min, spec.max, spec.step));
      if (event.key === "ArrowDown") onScrub(snap(value - spec.step, spec.min, spec.max, spec.step));
    },
    onKeyUp(event: ReactKeyboardEvent<HTMLDivElement>) {
      if (event.key === "ArrowUp" || event.key === "ArrowDown") onCommit();
    },
  };
}

function Tip({
  text,
  side,
  children,
}: {
  text: string;
  side: "top" | "right" | "bottom";
  children: ReactElement;
}) {
  return (
    <Tooltip.Root>
      <Tooltip.Trigger asChild>{children}</Tooltip.Trigger>
      <Tooltip.Portal>
        <Tooltip.Content className="tip sim-tip" side={side} align="center" sideOffset={8} collisionPadding={12}>
          <p className="prose">
            <MathText text={text} />
          </p>
          <Tooltip.Arrow className="tip-arrow" width={10} height={6} />
        </Tooltip.Content>
      </Tooltip.Portal>
    </Tooltip.Root>
  );
}

function InfoMark({ label, text }: { label: string; text: string }) {
  return (
    <Tip text={text} side="right">
      <button
        type="button"
        className="info"
        aria-label={`About ${label}`}
        onPointerDown={(event) => event.stopPropagation()}
        onClick={(event) => event.stopPropagation()}
      >
        <Info size={13} strokeWidth={1.75} aria-hidden />
      </button>
    </Tip>
  );
}

function GroupTitle({ title, text, action }: { title: string; text: string; action?: ReactElement }) {
  return (
    <div className="sim-group-head">
      <h2 className="sim-group-title">{title}</h2>
      <InfoMark label={title} text={text} />
      {action}
    </div>
  );
}

function Kicker({ children }: { children: string }) {
  return <p className="sim-kicker">{children}</p>;
}

function faultBadge(flight: FlightCase): string | null {
  const bits: string[] = [];
  const fault = FAULTS.find((item) => item.id === flight.simulation.fault_type);
  if (fault && fault.id !== "none") bits.push(fault.label);
  if (flight.simulation.nav_mode === "mekf") bits.push("MEKF");
  if (flight.simulation.alt_dropout_max_z > flight.simulation.alt_dropout_min_z) bits.push("Dropout");
  return bits.length > 0 ? bits.join(" · ") : null;
}

function Choice({
  checked,
  label,
  tip,
  onChoose,
  toggle = false,
}: {
  checked: boolean;
  label: string;
  tip: string;
  onChoose: () => void;
  toggle?: boolean;
}) {
  return (
    <Tip text={tip} side="bottom">
      <button
        type="button"
        role={toggle ? undefined : "radio"}
        aria-checked={toggle ? undefined : checked}
        aria-pressed={toggle ? checked : undefined}
        onClick={onChoose}
      >
        {label}
      </button>
    </Tip>
  );
}

function Tape({
  spec,
  value,
  span,
  tick,
  onScrub,
  onCommit,
}: {
  spec: KnobSpec;
  value: number;
  span: number;
  tick: number;
  onScrub: (next: number) => void;
  onCommit: () => void;
}) {
  const handlers = useFigureDrag(spec, value, span, 148, onScrub, onCommit);
  const marks: number[] = [];
  const start = Math.ceil((value - span / 2) / tick) * tick;
  for (let mark = start; mark <= value + span / 2 + 1e-6; mark += tick) {
    marks.push(Number(mark.toFixed(3)));
  }
  const shown = formatKnob(spec.key, value).replace(` ${spec.unit}`, "");

  return (
    <div
      className="sim-tape"
      role="slider"
      tabIndex={0}
      aria-label={spec.label}
      aria-valuemin={spec.min}
      aria-valuemax={spec.max}
      aria-valuenow={value}
      aria-valuetext={formatKnob(spec.key, value)}
      {...handlers}
    >
      {marks.map((mark) => {
        const y = 50 - ((mark - value) / span) * 100;
        return (
          <span key={mark} className="sim-tick" style={{ top: `${y}%` }}>
            <i />
            {mark.toFixed(0)}
          </span>
        );
      })}
      <span className="sim-tape-info">
        <InfoMark label={spec.label} text={KNOB_TIPS[spec.key]} />
      </span>
      <span className="sim-tape-read">
        <span className="sim-tape-label">{spec.label}</span>
        <span className="sim-tape-value">{shown}</span>
        <span className="sim-tape-unit">{spec.unit}</span>
      </span>
    </div>
  );
}

function Figure({
  spec,
  value,
  onScrub,
  onCommit,
}: {
  spec: KnobSpec;
  value: number;
  onScrub: (next: number) => void;
  onCommit: () => void;
}) {
  const handlers = useFigureDrag(spec, value, spec.max - spec.min, 160, onScrub, onCommit);
  const shown = formatKnob(spec.key, value).replace(` ${spec.unit}`, "");

  return (
    <div
      className="sim-figure"
      role="slider"
      tabIndex={0}
      aria-label={spec.label}
      aria-valuemin={spec.min}
      aria-valuemax={spec.max}
      aria-valuenow={value}
      aria-valuetext={formatKnob(spec.key, value)}
      {...handlers}
    >
      <span className="sim-figure-head">
        <span className="sim-figure-label">{spec.label}</span>
        <InfoMark label={spec.label} text={KNOB_TIPS[spec.key]} />
      </span>
      <span className="sim-figure-value">
        {shown}
        {spec.unit ? <span className="sim-figure-unit">{spec.unit}</span> : null}
      </span>
    </div>
  );
}

function ScalarFigure({
  label,
  tip,
  value,
  unit,
  min,
  max,
  step,
  digits,
  disabled,
  onScrub,
  onCommit,
}: {
  label: string;
  tip: string;
  value: number;
  unit: string;
  min: number;
  max: number;
  step: number;
  digits: number;
  disabled?: boolean;
  onScrub: (next: number) => void;
  onCommit: () => void;
}) {
  const handlers = useFigureDrag({ min, max, step }, value, max - min, 160, onScrub, onCommit);
  return (
    <div
      className={disabled ? "sim-figure sim-metric" : "sim-figure"}
      role="slider"
      tabIndex={disabled ? -1 : 0}
      aria-label={label}
      aria-valuemin={min}
      aria-valuemax={max}
      aria-valuenow={value}
      aria-disabled={disabled}
      {...(disabled ? {} : handlers)}
    >
      <span className="sim-figure-head">
        <span className="sim-figure-label">{label}</span>
        <InfoMark label={label} text={tip} />
      </span>
      <span className="sim-figure-value">
        {value.toFixed(digits)}
        {unit ? <span className="sim-figure-unit">{unit}</span> : null}
      </span>
    </div>
  );
}

export function SimulatorConsole({
  flight,
  world,
  join,
  startMode,
  limitsOpen,
  faultsOpen,
  controller,
  controllerLine,
  note,
  compare,
  onWorld,
  onController,
  onCompare,
  onStopCompare,
  onJoin,
  onDivert,
  onClearStart,
  onKnob,
  onRelease,
  onLimits,
  onFaultsOpen,
  onCase,
}: {
  flight: FlightCase;
  world: WorldName;
  join: Join;
  startMode: StartMode;
  limitsOpen: boolean;
  faultsOpen: boolean;
  controller: ControllerName;
  controllerLine: string;
  note: string;
  compare: CompareState;
  onWorld: (world: WorldName) => void;
  onController: (controller: ControllerName) => void;
  onCompare: () => void;
  onStopCompare: () => void;
  onJoin: (join: Join) => void;
  onDivert: (on: boolean) => void;
  onClearStart: () => void;
  onKnob: (key: KnobKey, value: number) => void;
  onRelease: () => void;
  onLimits: (open: boolean) => void;
  onFaultsOpen: (open: boolean) => void;
  onCase: (next: FlightCase, flyNow: boolean) => void;
}) {
  const startKeys = startMode === "off" ? OPEN_START : START;
  const down = flight.simulation.initial_x_pos;
  const side = flight.simulation.initial_y_pos;
  const downSpeed = flight.simulation.initial_x_velocity;
  const sideSpeed = flight.simulation.initial_y_velocity;
  const startLine =
    startMode === "divert"
      ? "70 m downrange and 40 m to the side. No sideways speed."
      : startMode === "drop"
        ? "Over the pad. No sideways speed."
        : `${down.toFixed(0)} m downrange, ${side.toFixed(0)} m crossrange. ${downSpeed.toFixed(1)} m/s down, ${sideSpeed.toFixed(1)} m/s cross.`;
  const limitKeys: KnobKey[] = controller === "pid" ? ["gain", ...LIMITS] : LIMITS;
  const fault = FAULTS.find((item) => item.id === flight.simulation.fault_type) ?? FAULTS[0];
  const dropoutOn = flight.simulation.alt_dropout_max_z > flight.simulation.alt_dropout_min_z;
  const faultLive = flight.simulation.fault_type !== "none";

  return (
    <div className="sim-console">
      <section>
        <GroupTitle title="Environment" text={GROUP_TIPS.environment} />
        <div className="sim-choice" role="radiogroup" aria-label="Environment">
          {WORLDS.map((item) => (
            <Choice
              key={item.id}
              checked={world === item.id}
              label={item.label}
              tip={item.tip}
              onChoose={() => onWorld(item.id)}
            />
          ))}
        </div>
      </section>
      <section>
        <GroupTitle
          title="Controller"
          text={GROUP_TIPS.controller}
          action={
            <span className="sim-head-links">
              <a
                className="sim-head-link"
                href="/simulator/faults"
                onClick={(event) => follow(event, "/simulator/faults")}
              >
                Fault matrix →
              </a>
              <a
                className="sim-head-link"
                href="/simulator/reuse"
                onClick={(event) => follow(event, "/simulator/reuse")}
              >
                Reuse explorer →
              </a>
            </span>
          }
        />
        <div className="sim-choice" role="radiogroup" aria-label="Controller">
          {CONTROLLERS.map((item) => (
            <Choice
              key={item.id}
              checked={controller === item.id}
              label={item.label}
              tip={item.tip}
              onChoose={() => onController(item.id)}
            />
          ))}
        </div>
        {join === "landing" ? (
          <button
            type="button"
            className={compare.running ? "sim-compare-bar is-running" : "sim-compare-bar"}
            onClick={compare.running ? onStopCompare : onCompare}
          >
            <span>{compare.running ? `Stop ${compare.step}/${compare.total}` : "Compare PID · MPC · SCvx"}</span>
            {compare.running ? (
              <i style={{ width: `${Math.max(8, (compare.step / compare.total) * 100)}%` }} />
            ) : null}
          </button>
        ) : null}
        <p className="sim-lead">{controllerLine}</p>
      </section>
      <section>
        <GroupTitle
          title="Initial conditions"
          text={
            world === "earth"
              ? GROUP_TIPS.start
              : "Where the burn starts. Drop is over the pad. Divert starts off to the side."
          }
        />
        {world === "earth" ? (
          <div className="sim-choice" role="radiogroup" aria-label="Where the flight starts">
            <Choice
              checked={join === "insertion"}
              label="Insertion"
              tip="The climb from booster separation. 100 km, 2.0 km/s, flight path 23.5°."
              onChoose={() => onJoin("insertion")}
            />
            <Choice
              checked={join === "return"}
              label="Return"
              tip="The same ship, already falling. 120 km, 7.6 km/s, 1° down."
              onChoose={() => onJoin("return")}
            />
            <Choice
              checked={join === "landing"}
              label="Landing"
              tip="The powered landing near the pad. Drop and Divert set where that burn starts."
              onChoose={() => onJoin("landing")}
            />
          </div>
        ) : null}
        {join === "landing" ? (
          <>
            <div className="sim-choice" role="group" aria-label="Start">
              <Choice
                toggle
                checked={startMode === "drop"}
                label="Drop"
                tip="Starts above the pad, with no sideways speed. Select it again to turn it off."
                onChoose={() => (startMode === "drop" ? onClearStart() : onDivert(false))}
              />
              <Choice
                toggle
                checked={startMode === "divert"}
                label="Divert"
                tip="Starts 70 m downrange and 40 m to the side, with no sideways speed. Select it again to turn it off."
                onChoose={() => (startMode === "divert" ? onClearStart() : onDivert(true))}
              />
            </div>
            <p className="sim-lead">{startLine}</p>
            <div className="sim-tapes">
              {TAPES.map((tape) => (
                <Tape
                  key={tape.key}
                  spec={specFor(tape.key)}
                  value={readKnob(flight, tape.key)}
                  span={tape.span}
                  tick={tape.tick}
                  onScrub={(next) => onKnob(tape.key, next)}
                  onCommit={onRelease}
                />
              ))}
            </div>
            <div className="sim-figures">
              {startKeys.map((key) => (
                <Figure
                  key={key}
                  spec={specFor(key)}
                  value={readKnob(flight, key)}
                  onScrub={(next) => onKnob(key, next)}
                  onCommit={onRelease}
                />
              ))}
            </div>
          </>
        ) : (
          <p className="sim-lead">
            {join === "insertion"
              ? "100 km and 2.0 km/s, flight path 23.5°, with 5,000 kg. The engine cuts off near 200 km and 7,700 m/s."
              : "120 km and 7.6 km/s, 1° down, with 600 kg. The black side stays in the wind until 2 km/s, then the engines land it."}
          </p>
        )}
      </section>
      {join === "landing" && world === "earth" ? (
        <section>
          <GroupTitle title="Sea" text={GROUP_TIPS.sea} />
          <div className="sim-figures">
            {SEA.map((key) => (
              <Figure
                key={key}
                spec={specFor(key)}
                value={readKnob(flight, key)}
                onScrub={(next) => onKnob(key, next)}
                onCommit={onRelease}
              />
            ))}
          </div>
        </section>
      ) : join === "landing" ? (
        <p className="sim-lead sim-still">No air. The pad stays put.</p>
      ) : null}
      {join === "landing" ? (
        <details className="sim-limits" open={limitsOpen} onToggle={(event) => onLimits(event.currentTarget.open)}>
          <summary>
            <span>Limits</span>
            <InfoMark label="Limits" text={GROUP_TIPS.limits} />
          </summary>
          <div className="sim-figures">
            {limitKeys.map((key) => {
              const spec = specFor(key);
              const locked = world === "moon" && (key === "floor" || key === "ceiling");
              if (locked) {
                const raw = key === "floor" ? flight.simulation.thrust_min / 1000 : flight.simulation.thrust_max / 1000;
                return (
                  <div key={key} className="sim-figure sim-metric">
                    <span className="sim-figure-head">
                      <span className="sim-figure-label">{spec.label}</span>
                      <InfoMark label={spec.label} text={KNOB_TIPS[key]} />
                    </span>
                    <span className="sim-figure-value">
                      {raw.toFixed(2)}
                      <span className="sim-figure-unit">{spec.unit}</span>
                    </span>
                  </div>
                );
              }
              return (
                <Figure
                  key={key}
                  spec={spec}
                  value={readKnob(flight, key)}
                  onScrub={(next) => onKnob(key, next)}
                  onCommit={onRelease}
                />
              );
            })}
          </div>
        </details>
      ) : (
        <p className="sim-lead">Faults and the MEKF run on live powered landings. This join plays a recording.</p>
      )}
      {join === "landing" ? (
        <details
          className="sim-limits"
          open={faultsOpen || faultsActive(flight)}
          onToggle={(event) => onFaultsOpen(event.currentTarget.open)}
        >
          <summary>
            <span>Fault & sensors</span>
            <InfoMark label="Fault and sensors" text={GROUP_TIPS.faults} />
            {faultBadge(flight) ? <span className="sim-status-pill">{faultBadge(flight)}</span> : null}
          </summary>
          <Kicker>Fault type</Kicker>
          <div className="sim-fault-grid" role="radiogroup" aria-label="Fault type">
            {FAULTS.map((item) => (
              <Choice
                key={item.id}
                checked={flight.simulation.fault_type === item.id}
                label={item.label}
                tip={item.tip}
                onChoose={() => onCase(withFault(flight, item.id), true)}
              />
            ))}
          </div>
          <p className="sim-lead">{fault.hint}</p>
          {faultLive ? (
            <div className="sim-figures">
              <ScalarFigure
                label="Fault time"
                tip="Seconds after the burn starts when the fault turns on."
                value={flight.simulation.fault_time}
                unit="s"
                min={0}
                max={20}
                step={0.5}
                digits={1}
                onScrub={(next) => onCase(withFault(flight, flight.simulation.fault_type, next, flight.simulation.fault_severity), false)}
                onCommit={onRelease}
              />
              <ScalarFigure
                label="Severity"
                tip="How hard the fault hits, from a light cut to the full loss."
                value={flight.simulation.fault_severity}
                unit=""
                min={0.05}
                max={1}
                step={0.05}
                digits={2}
                onScrub={(next) => onCase(withFault(flight, flight.simulation.fault_type, flight.simulation.fault_time, next), false)}
                onCommit={onRelease}
              />
            </div>
          ) : null}
          <Kicker>Navigation</Kicker>
          <div className="sim-choice" role="radiogroup" aria-label="Navigation">
            <Choice
              checked={flight.simulation.nav_mode === "truth"}
              label="Truth"
              tip="The controller sees the exact state. This is the historical landing."
              onChoose={() => onCase(withNavMode(flight, "truth" as NavMode), true)}
            />
            <Choice
              checked={flight.simulation.nav_mode === "mekf"}
              label="MEKF"
              tip="A 15-state multiplicative Kalman filter flies on a noisy IMU and an intermittent altimeter."
              onChoose={() => onCase(withNavMode(flight, "mekf"), true)}
            />
          </div>
          {world === "earth" ? (
            <>
              <Kicker>Planner wind</Kicker>
              <div className="sim-choice" role="radiogroup" aria-label="Planner wind">
                <Choice
                  checked={flight.simulation.wind_to_planner === "true"}
                  label="True"
                  tip="The planner is told the exact gust, the historical case."
                  onChoose={() => onCase(withWindToPlanner(flight, "true" as WindToPlanner), true)}
                />
                <Choice
                  checked={flight.simulation.wind_to_planner === "mean"}
                  label="Mean"
                  tip="The planner is told only the steady wind, not the gust."
                  onChoose={() => onCase(withWindToPlanner(flight, "mean"), true)}
                />
                <Choice
                  checked={flight.simulation.wind_to_planner === "zero"}
                  label="Zero"
                  tip="The planner is told there is no wind."
                  onChoose={() => onCase(withWindToPlanner(flight, "zero"), true)}
                />
              </div>
            </>
          ) : null}
          {flight.simulation.nav_mode === "mekf" ? (
            <>
              <Kicker>Altimeter dropout</Kicker>
              <div className="sim-choice" role="radiogroup" aria-label="Altimeter dropout">
                <Choice
                  checked={!dropoutOn}
                  label="None"
                  tip="The altimeter reports through the whole burn."
                  onChoose={() => onCase(withDropout(flight, false), true)}
                />
                <Choice
                  checked={dropoutOn}
                  label="0–50 m plume"
                  tip="The altimeter drops out from the pad up to 50 m, where the plume is thickest."
                  onChoose={() => onCase(withDropout(flight, true), true)}
                />
              </div>
              <div className="sim-seed">
                <span className="sim-seed-read">
                  <span className="sim-figure-label">Sensor seed</span>
                  <span className="sim-figure-value">{flight.simulation.sensor_seed}</span>
                </span>
                <button
                  type="button"
                  className="sim-pill"
                  onClick={() => onCase(withSensorSeed(flight, (flight.simulation.sensor_seed + 1) % 2147483647), true)}
                >
                  New seed
                </button>
              </div>
            </>
          ) : null}
        </details>
      ) : null}
      {note ? <p className="sim-note">{note}</p> : null}
    </div>
  );
}
