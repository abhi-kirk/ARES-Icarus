import { useFrame } from "@react-three/fiber";
import { Line, RoundedBox } from "@react-three/drei";
import { useEffect, useMemo, useRef } from "react";
import { AdditiveBlending, LatheGeometry, Vector2, type Group, type Mesh } from "three";
import { rowsFor } from "../scenes";
import { getKnobs, getScene, getTime } from "../sceneStore";

const SKY = "#5cb8e4";
const AMBER = "#e2a43a";
const FAIL = "#ef4444";
const STEEL = "#64748b";
const PALE = "#cbd5e1";

const MAX_DISPLAY = 100; // N full column height (covers command up to 90-120 N)
const LIMIT = 50; // N engine ceiling
const BAR_BASE = -0.68;
const BAR_MAX_H = 1.48;

type DragHandlers = {
  onPointerDown: (event: { clientY: number; stopPropagation: () => void }) => void;
  onPointerOver: (event: { stopPropagation: () => void }) => void;
  onPointerOut: () => void;
};

function forceH(force: number): number {
  const u = Math.max(0, Math.min(1, force / MAX_DISPLAY));
  return Math.max(0.02, u * BAR_MAX_H);
}

function raoBell(): LatheGeometry {
  const profile: Vector2[] = [];
  for (let i = 0; i <= 16; i++) {
    const u = i / 16;
    profile.push(new Vector2(0.018 + 0.044 * Math.sqrt(u), -0.14 * u));
  }
  return new LatheGeometry(profile, 20);
}

/**
 * Vertical static-fire thrust stand for The engine:
 * Left column = instant COMMAND (can ask past 50 N).
 * Center column = ACTUAL thrust (lags behind, stops hard at 50 N MAX).
 * Right = upright rocket clamped to a steel stand firing by ACTUAL thrust.
 */
export function ActuatorLagRig({ onPointerDown, onPointerOver, onPointerOut }: DragHandlers) {
  const root = useRef<Group>(null);
  const cmdBar = useRef<Mesh>(null);
  const actBar = useRef<Mesh>(null);
  const flame = useRef<Mesh>(null);
  const ceiling = useRef<Mesh>(null);
  const bell = useMemo(raoBell, []);
  useEffect(() => {
    return () => {
      bell.dispose();
    };
  }, [bell]);
  const handlers = { onPointerDown, onPointerOver, onPointerOut };

  const ceilingY = BAR_BASE + forceH(LIMIT);

  useFrame(() => {
    const scene = getScene();
    const visible = scene === "engine";
    if (root.current) root.current.visible = visible;
    if (!visible) return;

    const knobs = getKnobs();
    const t = getTime();
    const rows = rowsFor("engine", knobs);
    let row = rows[0];
    for (const sample of rows) {
      if (sample.t <= t + 1e-9) row = sample;
      else break;
    }

    const ch = forceH(Math.min(row.command, MAX_DISPLAY));
    const ah = forceH(Math.min(row.actual, LIMIT));

    if (cmdBar.current) {
      cmdBar.current.scale.y = ch;
      cmdBar.current.position.y = BAR_BASE + ch / 2;
    }
    if (actBar.current) {
      actBar.current.scale.y = ah;
      actBar.current.position.y = BAR_BASE + ah / 2;
    }
    if (ceiling.current) {
      const hit = row.actual >= LIMIT - 0.5 || row.command > LIMIT;
      ceiling.current.scale.y = hit ? 1.4 : 1;
    }
    if (flame.current) {
      const power = Math.max(0, Math.min(1, row.actual / LIMIT));
      flame.current.visible = power > 0.02;
      flame.current.scale.set(0.65 + power * 0.55, 0.35 + power * 1.15, 0.65 + power * 0.55);
    }
  });

  return (
    <group ref={root} position={[0, 0.02, 0]} visible={false}>
      {/* Shared machined base plate */}
      <RoundedBox args={[2.35, 0.09, 0.56]} radius={0.02} smoothness={3} position={[0.02, BAR_BASE - 0.05, 0]}>
        <meshPhysicalMaterial color="#1e293b" metalness={0.5} roughness={0.38} />
      </RoundedBox>

      {/* Left glass housing: COMMAND */}
      <group position={[-0.78, 0, 0]} {...handlers}>
        <RoundedBox args={[0.3, BAR_MAX_H + 0.04, 0.16]} radius={0.02} smoothness={3} position={[0, BAR_BASE + BAR_MAX_H / 2, 0]}>
          <meshPhysicalMaterial color="#334155" metalness={0.2} roughness={0.25} transparent opacity={0.28} />
        </RoundedBox>
        <mesh ref={cmdBar} position={[0, BAR_BASE + 0.01, 0]}>
          <boxGeometry args={[0.2, 1, 0.11]} />
          <meshPhysicalMaterial color={PALE} metalness={0.25} roughness={0.32} transparent opacity={0.72} />
        </mesh>
      </group>

      {/* Center glass housing: ACTUAL */}
      <group position={[-0.2, 0, 0]} {...handlers}>
        <RoundedBox args={[0.3, BAR_MAX_H + 0.04, 0.16]} radius={0.02} smoothness={3} position={[0, BAR_BASE + BAR_MAX_H / 2, 0]}>
          <meshPhysicalMaterial color="#334155" metalness={0.2} roughness={0.25} transparent opacity={0.28} />
        </RoundedBox>
        <mesh ref={actBar} position={[0, BAR_BASE + 0.01, 0]}>
          <boxGeometry args={[0.2, 1, 0.11]} />
          <meshPhysicalMaterial color={SKY} metalness={0.48} roughness={0.26} emissive={SKY} emissiveIntensity={0.22} />
        </mesh>
      </group>

      {/* Hard 50 N engine ceiling cutting across both columns */}
      <Line
        points={[
          [-1.02, ceilingY, 0.11],
          [0.06, ceilingY, 0.11],
        ]}
        color={AMBER}
        dashed
        dashSize={0.055}
        gapSize={0.035}
        lineWidth={1.6}
      />
      <mesh ref={ceiling} position={[-0.2, ceilingY + 0.015, 0.02]}>
        <boxGeometry args={[0.34, 0.028, 0.18]} />
        <meshPhysicalMaterial color={FAIL} metalness={0.45} roughness={0.32} emissive={FAIL} emissiveIntensity={0.25} />
      </mesh>

      {/* Right: static-fire test stand + clamped upright rocket */}
      <group position={[0.72, 0, 0]} {...handlers}>
        {/* Stand vertical gantry leg + clamp arm */}
        <RoundedBox args={[0.07, 1.38, 0.07]} radius={0.015} smoothness={2} position={[0.32, BAR_BASE + 0.69, -0.06]}>
          <meshPhysicalMaterial color="#475569" metalness={0.62} roughness={0.3} />
        </RoundedBox>
        <RoundedBox args={[0.32, 0.06, 0.08]} radius={0.015} smoothness={2} position={[0.16, 0.22, -0.04]}>
          <meshPhysicalMaterial color="#64748b" metalness={0.65} roughness={0.28} />
        </RoundedBox>
        <RoundedBox args={[0.32, 0.06, 0.08]} radius={0.015} smoothness={2} position={[0.16, -0.18, -0.04]}>
          <meshPhysicalMaterial color="#64748b" metalness={0.65} roughness={0.28} />
        </RoundedBox>

        {/* Rocket body clamped upright */}
        <mesh position={[0, 0.1, 0]}>
          <cylinderGeometry args={[0.095, 0.095, 0.72, 24]} />
          <meshPhysicalMaterial color="#f1f5f9" metalness={0.2} roughness={0.38} />
        </mesh>
        <mesh position={[0, 0.56, 0]}>
          <coneGeometry args={[0.095, 0.22, 24]} />
          <meshPhysicalMaterial color={STEEL} metalness={0.58} roughness={0.28} />
        </mesh>
        <mesh position={[0, -0.26, 0]} geometry={bell}>
          <meshPhysicalMaterial color="#8d8478" metalness={0.72} roughness={0.26} />
        </mesh>

        {/* Live flame driven strictly by ACTUAL thrust */}
        <mesh ref={flame} position={[0, -0.52, 0]} rotation={[Math.PI, 0, 0]}>
          <coneGeometry args={[0.055, 0.28, 16]} />
          <meshBasicMaterial color={AMBER} transparent opacity={0.82} blending={AdditiveBlending} depthWrite={false} />
        </mesh>
      </group>
    </group>
  );
}
