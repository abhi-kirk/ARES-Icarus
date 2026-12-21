import { useFrame } from "@react-three/fiber";
import { useRef } from "react";
import type { Group, Mesh, MeshPhysicalMaterial } from "three";
import { turnAt } from "../turnPlant";
import { getKnobs, getScene, getTime } from "../sceneStore";

const SKY = "#5cb8e4";
const AMBER = "#e2a43a";
const FAIL = "#ef4444";
const PALE = "#94a3b8";
const STEEL = "#cbd5e1";

type DragHandlers = {
  onPointerDown: (event: { clientY: number; stopPropagation: () => void }) => void;
  onPointerOver: (event: { stopPropagation: () => void }) => void;
  onPointerOut: () => void;
};

export function GimbalRingRig({ onPointerDown, onPointerOver, onPointerOut }: DragHandlers) {
  const root = useRef<Group>(null);
  const lock = useRef<Group>(null);
  const quat = useRef<Group>(null);
  const yaw = useRef<Mesh>(null);
  const pitch = useRef<Group>(null);
  const roll = useRef<Mesh>(null);
  const rocket = useRef<Group>(null);
  const quatRocket = useRef<Group>(null);
  const dot = useRef<Mesh>(null);
  const arm = useRef<Mesh>(null);
  const handlers = { onPointerDown, onPointerOver, onPointerOut };

  useFrame(() => {
    const scene = getScene();
    const onLock = scene === "turnLock";
    const onQuat = scene === "turnQuat";
    if (root.current) root.current.visible = onLock || onQuat;
    if (lock.current) lock.current.visible = onLock;
    if (quat.current) quat.current.visible = onQuat;
    if (!onLock && !onQuat) return;

    const knobs = getKnobs();
    const t = getTime();

    if (onLock) {
      const pose = turnAt("turnLock", t, knobs);
      const pitchRad = (pose.pitch * Math.PI) / 180;
      if (pitch.current) pitch.current.rotation.x = pitchRad;
      if (rocket.current) rocket.current.rotation.z = pose.tilt;
      const gap = Math.abs(90 - pose.pitch);
      const locked = gap <= 5;
      const collapse = Math.max(0, 1 - gap / 18);
      if (yaw.current) {
        yaw.current.rotation.x = collapse * (Math.PI / 2);
        const mat = yaw.current.material as MeshPhysicalMaterial;
        mat.color.set(locked ? FAIL : PALE);
        mat.emissive.set(locked ? FAIL : "#000000");
        mat.emissiveIntensity = locked ? 0.55 : 0;
      }
      if (roll.current) {
        const mat = roll.current.material as MeshPhysicalMaterial;
        mat.color.set(locked ? FAIL : SKY);
        mat.emissive.set(locked ? FAIL : "#000000");
        mat.emissiveIntensity = locked ? 0.55 : 0.12;
      }
    }

    if (onQuat) {
      const pose = turnAt("turnQuat", t, knobs);
      if (quatRocket.current) quatRocket.current.rotation.z = pose.tilt;
      const x = pose.quatZ * 0.42;
      const y = pose.quatW * 0.42;
      if (dot.current) dot.current.position.set(0.55 + x, y, 0.02);
      if (arm.current) {
        const length = Math.max(0.04, Math.hypot(x, y));
        arm.current.scale.y = length;
        arm.current.position.set(0.55 + x / 2, y / 2, 0.01);
        arm.current.rotation.z = Math.atan2(x, y);
      }
    }
  });

  return (
    <group ref={root} position={[0, 0.05, 0]} visible={false}>
      <group ref={lock} visible={false}>
        <mesh ref={yaw} rotation={[Math.PI / 2, 0, 0]} {...handlers}>
          <torusGeometry args={[1.05, 0.028, 12, 64]} />
          <meshPhysicalMaterial color={PALE} metalness={0.62} roughness={0.26} />
        </mesh>
        <group ref={pitch}>
          <mesh rotation={[0, Math.PI / 2, 0]} {...handlers}>
            <torusGeometry args={[0.86, 0.026, 12, 64]} />
            <meshPhysicalMaterial color={AMBER} metalness={0.58} roughness={0.28} />
          </mesh>
          <mesh ref={roll} {...handlers}>
            <torusGeometry args={[0.68, 0.024, 12, 64]} />
            <meshPhysicalMaterial color={SKY} metalness={0.6} roughness={0.26} emissive={SKY} emissiveIntensity={0.12} />
          </mesh>
        </group>
        <group ref={rocket} {...handlers}>
          <mesh>
            <cylinderGeometry args={[0.07, 0.07, 0.42, 16]} />
            <meshPhysicalMaterial color={STEEL} metalness={0.5} roughness={0.3} />
          </mesh>
          <mesh position={[0, 0.28, 0]}>
            <coneGeometry args={[0.07, 0.14, 14]} />
            <meshPhysicalMaterial color={PALE} metalness={0.55} roughness={0.28} />
          </mesh>
          <mesh position={[0, 0.42, 0]}>
            <coneGeometry args={[0.03, 0.1, 10]} />
            <meshBasicMaterial color={AMBER} />
          </mesh>
        </group>
      </group>

      <group ref={quat} visible={false}>
        <group ref={quatRocket} position={[-0.55, 0, 0]} {...handlers}>
          <mesh>
            <cylinderGeometry args={[0.08, 0.08, 0.5, 16]} />
            <meshPhysicalMaterial color={STEEL} metalness={0.52} roughness={0.28} />
          </mesh>
          <mesh position={[0, 0.34, 0]}>
            <coneGeometry args={[0.08, 0.16, 14]} />
            <meshPhysicalMaterial color={SKY} metalness={0.55} roughness={0.26} />
          </mesh>
        </group>
        <mesh position={[0.55, 0, 0]}>
          <torusGeometry args={[0.42, 0.016, 10, 64]} />
          <meshPhysicalMaterial color={PALE} metalness={0.5} roughness={0.3} />
        </mesh>
        <mesh ref={arm} position={[0.55, 0, 0]}>
          <cylinderGeometry args={[0.01, 0.01, 1, 8]} />
          <meshPhysicalMaterial color={SKY} metalness={0.45} roughness={0.3} />
        </mesh>
        <mesh ref={dot} position={[0.55, 0.42, 0.02]}>
          <sphereGeometry args={[0.035, 14, 12]} />
          <meshPhysicalMaterial color={SKY} metalness={0.4} roughness={0.28} emissive={SKY} emissiveIntensity={0.35} />
        </mesh>
      </group>
    </group>
  );
}
