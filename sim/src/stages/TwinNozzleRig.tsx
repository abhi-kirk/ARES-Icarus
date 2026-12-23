import { useFrame } from "@react-three/fiber";
import { RoundedBox } from "@react-three/drei";
import { useEffect, useMemo, useRef } from "react";
import { AdditiveBlending, DoubleSide, LatheGeometry, Vector2, type Group, type Mesh, type MeshPhysicalMaterial } from "three";
import { turnAt } from "../turnPlant";
import { getKnobs, getScene, getTime } from "../sceneStore";

const SKY = "#5cb8e4";
const AMBER = "#e2a43a";
const FAIL = "#ef4444";
const STEEL = "#64748b";
const MAX_DEG = 15;

type DragHandlers = {
  onPointerDown: (event: { clientY: number; stopPropagation: () => void }) => void;
  onPointerOver: (event: { stopPropagation: () => void }) => void;
  onPointerOut: () => void;
};

function raoBell(): LatheGeometry {
  const profile: Vector2[] = [];
  for (let i = 0; i <= 20; i++) {
    const u = i / 20;
    profile.push(new Vector2(0.028 + 0.07 * Math.sqrt(u), -0.22 * u));
  }
  return new LatheGeometry(profile, 24);
}

export function TwinNozzleRig({ onPointerDown, onPointerOver, onPointerOut }: DragHandlers) {
  const root = useRef<Group>(null);
  const left = useRef<Group>(null);
  const right = useRef<Group>(null);
  const leftStop = useRef<Mesh>(null);
  const rightStop = useRef<Mesh>(null);
  const leftPlume = useRef<Mesh>(null);
  const rightPlume = useRef<Mesh>(null);
  const bell = useMemo(raoBell, []);
  useEffect(() => {
    return () => {
      bell.dispose();
    };
  }, [bell]);
  const handlers = { onPointerDown, onPointerOver, onPointerOut };

  useFrame((state) => {
    const scene = getScene();
    const on = scene === "turnGimbal";
    if (root.current) root.current.visible = on;
    if (!on) return;

    const knobs = getKnobs();
    const pose = turnAt("turnGimbal", getTime(), knobs);
    const d1 = (pose.pitch * Math.PI) / 180;
    const d2 = (pose.angle * Math.PI) / 180;
    if (left.current) left.current.rotation.z = d1;
    if (right.current) right.current.rotation.z = d2;
    const sat1 = Math.abs(pose.pitch) >= MAX_DEG - 0.15;
    const sat2 = Math.abs(pose.angle) >= MAX_DEG - 0.15;
    const flash = 0.45 + 0.55 * Math.sin(state.clock.elapsedTime * 9);
    if (leftStop.current) {
      const mat = leftStop.current.material as MeshPhysicalMaterial;
      mat.color.set(sat1 ? FAIL : AMBER);
      mat.emissive.set(sat1 ? FAIL : AMBER);
      mat.emissiveIntensity = sat1 ? 0.35 + 0.55 * flash : 0.08;
    }
    if (rightStop.current) {
      const mat = rightStop.current.material as MeshPhysicalMaterial;
      mat.color.set(sat2 ? FAIL : AMBER);
      mat.emissive.set(sat2 ? FAIL : AMBER);
      mat.emissiveIntensity = sat2 ? 0.35 + 0.55 * flash : 0.08;
    }
    if (leftPlume.current) leftPlume.current.rotation.z = d1;
    if (rightPlume.current) rightPlume.current.rotation.z = d2;
  });

  return (
    <group ref={root} position={[0, 0.05, 0]} visible={false}>
      <RoundedBox args={[1.35, 0.16, 0.55]} radius={0.03} smoothness={3} position={[0, 0.42, 0]} {...handlers}>
        <meshPhysicalMaterial color="#475569" metalness={0.64} roughness={0.26} />
      </RoundedBox>
      <mesh position={[0, 0.22, 0]}>
        <cylinderGeometry args={[0.42, 0.48, 0.22, 28]} />
        <meshPhysicalMaterial color={STEEL} metalness={0.58} roughness={0.3} />
      </mesh>
      {[-0.34, 0.34].map((x) => (
        <mesh key={x} position={[x, 0.18, 0]}>
          <sphereGeometry args={[0.055, 14, 12]} />
          <meshPhysicalMaterial color="#94a3b8" metalness={0.7} roughness={0.22} />
        </mesh>
      ))}
      {[-0.55, 0.55].map((x) => (
        <mesh key={`s${x}`} position={[x, 0.32, 0]} rotation={[0, 0, x > 0 ? -0.5 : 0.5]}>
          <cylinderGeometry args={[0.018, 0.018, 0.28, 10]} />
          <meshPhysicalMaterial color="#94a3b8" metalness={0.66} roughness={0.24} />
        </mesh>
      ))}

      <group ref={left} position={[-0.34, 0.16, 0]} {...handlers}>
        <mesh geometry={bell}>
          <meshPhysicalMaterial color="#8d8478" metalness={0.72} roughness={0.24} side={DoubleSide} />
        </mesh>
      </group>
      <group ref={right} position={[0.34, 0.16, 0]} {...handlers}>
        <mesh geometry={bell}>
          <meshPhysicalMaterial color="#8d8478" metalness={0.72} roughness={0.24} side={DoubleSide} />
        </mesh>
      </group>

      <mesh ref={leftPlume} position={[-0.34, -0.18, 0]} rotation={[Math.PI, 0, 0]}>
        <coneGeometry args={[0.045, 0.28, 14]} />
        <meshBasicMaterial color={SKY} transparent opacity={0.55} blending={AdditiveBlending} depthWrite={false} />
      </mesh>
      <mesh ref={rightPlume} position={[0.34, -0.18, 0]} rotation={[Math.PI, 0, 0]}>
        <coneGeometry args={[0.045, 0.28, 14]} />
        <meshBasicMaterial color={SKY} transparent opacity={0.55} blending={AdditiveBlending} depthWrite={false} />
      </mesh>

      <mesh ref={leftStop} position={[-0.34, 0.02, 0.16]}>
        <torusGeometry args={[0.16, 0.012, 8, 28, Math.PI]} />
        <meshPhysicalMaterial color={AMBER} metalness={0.4} roughness={0.3} emissive={AMBER} emissiveIntensity={0.08} />
      </mesh>
      <mesh ref={rightStop} position={[0.34, 0.02, 0.16]}>
        <torusGeometry args={[0.16, 0.012, 8, 28, Math.PI]} />
        <meshPhysicalMaterial color={AMBER} metalness={0.4} roughness={0.3} emissive={AMBER} emissiveIntensity={0.08} />
      </mesh>
    </group>
  );
}
