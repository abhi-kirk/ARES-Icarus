import { useFrame } from "@react-three/fiber";
import { Line, RoundedBox } from "@react-three/drei";
import { useEffect, useMemo, useRef, type RefObject } from "react";
import { DoubleSide, LatheGeometry, Vector2, Vector3, type Group, type Mesh, type MeshPhysicalMaterial } from "three";
import { delayCountAt, residualMag } from "../reliabilityPlant2";
import { getKnobs, getScene, getTime } from "../sceneStore";

const SKY = "#5cb8e4";
const AMBER = "#e2a43a";
const FAIL = "#ef4444";
const STEEL = "#64748b";
const STEEL_LIT = "#94a3b8";
const BAY = "#475569";
const SLATE = "#334155";
const GHOST = "#cbd5e1";
const GLASS = "#cbd5e1";

const BELL_N = 48;
const R0 = -3;
const R1 = 6;
const BASE_X0 = -1.25;
const BASE_X1 = 1.25;

type DragHandlers = {
  onPointerDown: (event: { clientY: number; stopPropagation: () => void }) => void;
  onPointerOver: (event: { stopPropagation: () => void }) => void;
  onPointerOut: () => void;
};

function clamp(value: number, lo: number, hi: number): number {
  return Math.max(lo, Math.min(hi, value));
}

function paint(mesh: Mesh | null, color: string, glow: number) {
  if (!mesh) return;
  const mat = mesh.material as MeshPhysicalMaterial;
  mat.color.set(color);
  mat.emissive.set(glow > 0 ? color : "#000000");
  mat.emissiveIntensity = glow;
}

function raoBell(): LatheGeometry {
  const profile: Vector2[] = [];
  for (let i = 0; i <= 18; i++) {
    const u = i / 18;
    profile.push(new Vector2(0.022 + 0.055 * Math.sqrt(u), -0.14 * u));
  }
  return new LatheGeometry(profile, 22);
}

function noseCone(): LatheGeometry {
  return new LatheGeometry(
    [new Vector2(0.0, 0.2), new Vector2(0.045, 0.14), new Vector2(0.1, 0.05), new Vector2(0.14, 0.0)],
    22,
  );
}

function rToX(r: number): number {
  const u = clamp((r - R0) / (R1 - R0), 0, 1);
  return BASE_X0 + u * (BASE_X1 - BASE_X0);
}

function gauss(x: number, mu: number): number {
  const z = x - mu;
  return Math.exp(-0.5 * z * z) / Math.sqrt(2 * Math.PI);
}

function RocketBody({
  handlers,
  imu,
  engine,
  alarm,
  bell,
  nose,
}: {
  handlers: DragHandlers;
  imu: RefObject<Mesh | null>;
  engine: RefObject<Mesh | null>;
  alarm: RefObject<Mesh | null>;
  bell: LatheGeometry;
  nose: LatheGeometry;
}) {
  return (
    <group>
      <mesh {...handlers}>
        <cylinderGeometry args={[0.14, 0.14, 1.12, 28]} />
        <meshPhysicalMaterial color={GLASS} metalness={0.12} roughness={0.18} transparent opacity={0.28} side={DoubleSide} depthWrite={false} />
      </mesh>
      <mesh geometry={nose} position={[0, 0.56, 0]} {...handlers}>
        <meshPhysicalMaterial color={STEEL_LIT} metalness={0.62} roughness={0.26} />
      </mesh>
      <mesh position={[0, -0.6, 0]}>
        <cylinderGeometry args={[0.15, 0.14, 0.1, 24]} />
        <meshPhysicalMaterial color={STEEL} metalness={0.58} roughness={0.3} />
      </mesh>
      <mesh geometry={bell} position={[0, -0.65, 0]}>
        <meshPhysicalMaterial color="#8d8478" metalness={0.7} roughness={0.28} side={DoubleSide} />
      </mesh>
      {[0, Math.PI / 2, Math.PI, (3 * Math.PI) / 2].map((angle) => (
        <mesh key={angle} position={[Math.cos(angle) * 0.16, -0.42, Math.sin(angle) * 0.16]} rotation={[0, -angle, 0]}>
          <boxGeometry args={[0.05, 0.16, 0.012]} />
          <meshPhysicalMaterial color={SKY} metalness={0.5} roughness={0.32} />
        </mesh>
      ))}
      <mesh ref={imu} position={[0, 0.28, 0]}>
        <torusGeometry args={[0.155, 0.016, 8, 28]} />
        <meshPhysicalMaterial color={SKY} metalness={0.4} roughness={0.28} emissive={SKY} emissiveIntensity={0.28} />
      </mesh>
      <mesh position={[0, 0.28, 0.02]}>
        <boxGeometry args={[0.12, 0.08, 0.08]} />
        <meshPhysicalMaterial color={SKY} metalness={0.5} roughness={0.28} emissive={SKY} emissiveIntensity={0.22} />
      </mesh>
      <mesh ref={engine} position={[0, -0.58, 0]} rotation={[Math.PI / 2, 0, 0]}>
        <torusGeometry args={[0.16, 0.016, 8, 28]} />
        <meshPhysicalMaterial color={SKY} metalness={0.4} roughness={0.28} emissive={SKY} emissiveIntensity={0.26} />
      </mesh>
      <mesh ref={alarm} position={[0, -0.58, 0]} rotation={[Math.PI / 2, 0, 0]} visible={false}>
        <torusGeometry args={[0.2, 0.014, 8, 28]} />
        <meshPhysicalMaterial color={FAIL} metalness={0.3} roughness={0.3} emissive={FAIL} emissiveIntensity={0.5} />
      </mesh>
    </group>
  );
}

export function DiagnosticsRig({ onPointerDown, onPointerOver, onPointerOut }: DragHandlers) {
  const root = useRef<Group>(null);
  const cutaway = useRef<Group>(null);
  const roc = useRef<Group>(null);
  const delay = useRef<Group>(null);
  const imu = useRef<Mesh>(null);
  const engine = useRef<Mesh>(null);
  const alarm = useRef<Mesh>(null);
  const meter = useRef<Mesh>(null);
  const gateTick = useRef<Mesh>(null);
  const healthyBars = useRef<(Mesh | null)[]>([]);
  const faultBars = useRef<(Mesh | null)[]>([]);
  const gateWall = useRef<Mesh>(null);
  const leds = useRef<(Mesh | null)[]>([]);
  const delayAlarm = useRef<Mesh>(null);
  const delayEngine = useRef<Mesh>(null);
  const delayImu = useRef<Mesh>(null);
  const delayMeter = useRef<Mesh>(null);
  const delayTick = useRef<Mesh>(null);
  const bell = useMemo(raoBell, []);
  const nose = useMemo(noseCone, []);
  useEffect(() => {
    return () => {
      bell.dispose();
      nose.dispose();
    };
  }, [bell, nose]);
  const healthyLine = useMemo(() => Array.from({ length: BELL_N }, () => new Vector3()), []);
  const faultLine = useMemo(() => Array.from({ length: BELL_N }, () => new Vector3()), []);
  const handlers = { onPointerDown, onPointerOver, onPointerOut };

  useFrame((state) => {
    const scene = getScene();
    const onRes = scene === "diagRes";
    const onRoc = scene === "diagRoc";
    const onDelay = scene === "diagDelay";
    const on = onRes || onRoc || onDelay;
    if (root.current) root.current.visible = on;
    if (cutaway.current) cutaway.current.visible = onRes;
    if (roc.current) roc.current.visible = onRoc;
    if (delay.current) delay.current.visible = onDelay;
    if (!on) return;

    const knobs = getKnobs();
    const t = getTime();
    const flash = 0.45 + 0.55 * Math.sin(state.clock.elapsedTime * 8);

    if (onRes) {
      const mag = residualMag(t, knobs.diagDrop);
      const tripped = mag > knobs.diagGate;
      paint(engine.current, tripped ? FAIL : SKY, tripped ? 0.4 + 0.5 * flash : 0.26);
      paint(imu.current, SKY, 0.2 + 0.08 * Math.sin(state.clock.elapsedTime * 2.1));
      if (alarm.current) {
        alarm.current.visible = tripped;
        paint(alarm.current, FAIL, 0.35 + 0.55 * flash);
      }
      if (meter.current) {
        const h = clamp(mag / 8, 0.05, 1) * 1.42;
        meter.current.scale.y = h;
        meter.current.position.y = -0.66 + h / 2;
        paint(meter.current, tripped ? FAIL : SKY, 0.32);
      }
      if (gateTick.current) {
        const gy = -0.66 + clamp(knobs.diagGate / 8, 0.05, 1) * 1.42;
        gateTick.current.position.y = gy;
      }
    }

    if (onRoc) {
      const sep = knobs.rocSep;
      const tau = knobs.rocTau;
      for (let i = 0; i < BELL_N; i++) {
        const r = R0 + (i / (BELL_N - 1)) * (R1 - R0);
        const x = rToX(r);
        const hH = gauss(r, 0) * 1.7;
        const hF = gauss(r, sep) * 1.7;
        healthyLine[i].set(x, -0.62 + hH, 0.02);
        faultLine[i].set(x, -0.62 + hF, 0.04);
        const hb = healthyBars.current[i];
        if (hb) {
          hb.position.set(x, -0.62 + hH / 2, -0.02);
          hb.scale.y = Math.max(0.02, hH);
          const past = r >= tau;
          paint(hb, past ? AMBER : SLATE, past ? 0.28 : 0.06);
        }
        const fb = faultBars.current[i];
        if (fb) {
          fb.position.set(x, -0.62 + hF / 2, 0.06);
          fb.scale.y = Math.max(0.02, hF);
          const missed = r < tau;
          paint(fb, missed ? FAIL : SKY, missed ? 0.22 : 0.3);
        }
      }
      if (gateWall.current) {
        gateWall.current.position.x = rToX(tau);
        paint(gateWall.current, tau > sep * 0.55 ? AMBER : FAIL, 0.45 + 0.2 * flash);
      }
    }

    if (onDelay) {
      const persistN = Math.max(1, Math.min(8, Math.round(knobs.persistN)));
      const now = delayCountAt(t, knobs);
      for (let i = 0; i < 8; i++) {
        const led = leds.current[i];
        if (!led) continue;
        led.visible = i < persistN;
        if (i >= persistN) continue;
        const lit = i < now.count;
        if (now.tripped) paint(led, FAIL, lit ? 0.6 : 0.1);
        else if (lit) paint(led, AMBER, 0.5);
        else paint(led, SLATE, 0);
      }
      paint(delayImu.current, SKY, 0.22);
      paint(
        delayEngine.current,
        now.tripped ? FAIL : now.mag > knobs.diagGate ? AMBER : SKY,
        now.tripped ? 0.4 + 0.45 * flash : 0.24,
      );
      if (delayAlarm.current) {
        delayAlarm.current.visible = now.tripped;
        paint(delayAlarm.current, FAIL, 0.35 + 0.55 * flash);
      }
      if (delayMeter.current) {
        const h = clamp(now.mag / 4, 0.05, 1) * 1.2;
        delayMeter.current.scale.y = h;
        delayMeter.current.position.y = -0.58 + h / 2;
        paint(delayMeter.current, now.tripped ? FAIL : now.mag > knobs.diagGate ? AMBER : SKY, 0.3);
      }
      if (delayTick.current) {
        delayTick.current.position.y = -0.58 + clamp(knobs.diagGate / 4, 0.05, 1) * 1.2;
      }
    }
  });

  return (
    <group ref={root} position={[0, 0.02, 0]} visible={false}>
      <group ref={cutaway} {...handlers}>
        <RocketBody handlers={handlers} imu={imu} engine={engine} alarm={alarm} bell={bell} nose={nose} />
        <RoundedBox args={[0.12, 1.5, 0.12]} radius={0.016} smoothness={3} position={[0.72, 0.02, 0]}>
          <meshPhysicalMaterial color={BAY} metalness={0.55} roughness={0.32} />
        </RoundedBox>
        <mesh ref={meter} position={[0.72, 0, 0.05]}>
          <boxGeometry args={[0.07, 1, 0.07]} />
          <meshPhysicalMaterial color={SKY} metalness={0.4} roughness={0.3} emissive={SKY} emissiveIntensity={0.28} />
        </mesh>
        <mesh ref={gateTick} position={[0.72, 0.1, 0.08]}>
          <boxGeometry args={[0.16, 0.014, 0.04]} />
          <meshPhysicalMaterial color={AMBER} metalness={0.3} roughness={0.3} emissive={AMBER} emissiveIntensity={0.35} />
        </mesh>
      </group>

      <group ref={roc} visible={false} {...handlers}>
        <RoundedBox args={[2.5, 0.08, 0.42]} radius={0.016} smoothness={3} position={[0, -0.68, 0]}>
          <meshPhysicalMaterial color={BAY} metalness={0.58} roughness={0.3} />
        </RoundedBox>
        {Array.from({ length: BELL_N }, (_, i) => (
          <mesh
            key={`h${i}`}
            ref={(node) => {
              healthyBars.current[i] = node;
            }}
          >
            <boxGeometry args={[0.042, 1, 0.08]} />
            <meshPhysicalMaterial color={SLATE} metalness={0.2} roughness={0.34} transparent opacity={0.55} />
          </mesh>
        ))}
        {Array.from({ length: BELL_N }, (_, i) => (
          <mesh
            key={`f${i}`}
            ref={(node) => {
              faultBars.current[i] = node;
            }}
          >
            <boxGeometry args={[0.042, 1, 0.08]} />
            <meshPhysicalMaterial color={SKY} metalness={0.2} roughness={0.34} transparent opacity={0.5} />
          </mesh>
        ))}
        <Line points={healthyLine} color={GHOST} lineWidth={2} />
        <Line points={faultLine} color={SKY} lineWidth={2.4} />
        <mesh ref={gateWall} position={[0, -0.05, 0.1]}>
          <boxGeometry args={[0.028, 1.35, 0.36]} />
          <meshPhysicalMaterial color={AMBER} metalness={0.12} roughness={0.18} transparent opacity={0.42} emissive={AMBER} emissiveIntensity={0.4} depthWrite={false} />
        </mesh>
      </group>

      <group ref={delay} visible={false} {...handlers}>
        <RocketBody handlers={handlers} imu={delayImu} engine={delayEngine} alarm={delayAlarm} bell={bell} nose={nose} />
        <RoundedBox args={[0.12, 1.28, 0.12]} radius={0.016} smoothness={3} position={[0.72, 0.0, 0]}>
          <meshPhysicalMaterial color={BAY} metalness={0.55} roughness={0.32} />
        </RoundedBox>
        <mesh ref={delayMeter} position={[0.72, 0, 0.05]}>
          <boxGeometry args={[0.07, 1, 0.07]} />
          <meshPhysicalMaterial color={SKY} metalness={0.4} roughness={0.3} emissive={SKY} emissiveIntensity={0.28} />
        </mesh>
        <mesh ref={delayTick} position={[0.72, 0.08, 0.08]}>
          <boxGeometry args={[0.16, 0.014, 0.04]} />
          <meshPhysicalMaterial color={AMBER} metalness={0.3} roughness={0.3} emissive={AMBER} emissiveIntensity={0.35} />
        </mesh>
        <RoundedBox args={[1.86, 0.16, 0.14]} radius={0.016} smoothness={3} position={[0, -0.9, 0.06]}>
          <meshPhysicalMaterial color={BAY} metalness={0.55} roughness={0.32} />
        </RoundedBox>
        {Array.from({ length: 8 }, (_, i) => (
          <mesh
            key={`l${i}`}
            position={[-0.77 + i * 0.22, -0.9, 0.16]}
            ref={(node) => {
              leds.current[i] = node;
            }}
          >
            <sphereGeometry args={[0.065, 12, 10]} />
            <meshPhysicalMaterial color={SLATE} metalness={0.4} roughness={0.3} />
          </mesh>
        ))}
      </group>
    </group>
  );
}
