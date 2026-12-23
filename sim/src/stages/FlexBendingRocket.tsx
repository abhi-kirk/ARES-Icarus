import { useFrame } from "@react-three/fiber";
import { useEffect, useMemo, useRef } from "react";
import { Color, DoubleSide, LatheGeometry, Vector2, type Group, type Mesh, type MeshPhysicalMaterial } from "three";
import { FREQ_PAD, freqBode, freqSampleAt } from "../frequencyPlant";
import { loopRowAt, loopRowsFor } from "../loopPlant";
import { viewSpan, type Knobs, type SceneId } from "../scenes";
import { getKnobs, getScene, getTime } from "../sceneStore";

const SKY = "#5cb8e4";
const AMBER = "#e2a43a";
const FAIL = "#ef4444";
const STEEL = "#94a3b8";

const tint = new Color();
const sky = new Color(SKY);
const amber = new Color(AMBER);
const fail = new Color(FAIL);

type DragHandlers = {
  onPointerDown: (event: { clientY: number; stopPropagation: () => void }) => void;
  onPointerOver: (event: { stopPropagation: () => void }) => void;
  onPointerOut: () => void;
};

function clamp(value: number, lo: number, hi: number): number {
  return Math.max(lo, Math.min(hi, value));
}

function viewY(height: number, scene: SceneId, knobs: Knobs): number {
  const span = viewSpan(scene, knobs);
  const fraction = (height - span.min) / Math.max(span.max - span.min, 1e-6);
  return -1.0 + fraction * 1.9;
}

function raoBell(): LatheGeometry {
  const profile: Vector2[] = [];
  for (let i = 0; i <= 16; i++) {
    const u = i / 16;
    profile.push(new Vector2(0.018 + 0.04 * Math.sqrt(u), -0.11 * u));
  }
  return new LatheGeometry(profile, 18);
}

function flexTint(amount: number): Color {
  if (amount < 0.35) return tint.copy(sky).lerp(amber, amount / 0.35);
  return tint.copy(amber).lerp(fail, clamp((amount - 0.35) / 0.65, 0, 1));
}

export function FlexBendingRocket({ onPointerDown, onPointerOver, onPointerOut }: DragHandlers) {
  const root = useRef<Group>(null);
  const nodes = useRef<(Group | null)[]>([]);
  const bell = useMemo(raoBell, []);
  useEffect(() => {
    return () => {
      bell.dispose();
    };
  }, [bell]);
  const handlers = { onPointerDown, onPointerOver, onPointerOut };

  useFrame(() => {
    const scene = getScene();
    const on = scene === "loopMode" || scene === "freqNotch";
    if (root.current) root.current.visible = on;
    if (!on || !root.current) return;

    const knobs = getKnobs();
    const t = getTime();
    let y = 0.05;
    let bendAmp = 0.04;
    let heat = 0.15;
    let phase = 0;

    if (scene === "loopMode") {
      const row = loopRowAt(loopRowsFor("loopMode", knobs), t);
      y = viewY(row.measured, scene, knobs) + 0.48;
      const mag = Math.abs(row.hiddenMode);
      bendAmp = clamp(0.03 + mag * 0.55, 0.03, 0.32);
      heat = clamp(mag / 0.55, 0, 1);
      phase = Math.sin(t * 3.2);
    } else {
      const sample = freqSampleAt("freqNotch", t, knobs);
      const margins = freqBode("freqNotch", knobs).margins;
      const hover = viewY(FREQ_PAD, scene, knobs);
      y = hover + 0.42 + clamp(sample.height - FREQ_PAD, -0.35, 0.45) * 0.35;
      const peak = margins.covered ? 0.04 : clamp((margins.peakDb + 2) / 18, 0.06, 0.26);
      const live = clamp(Math.abs(sample.height - FREQ_PAD) / 0.8, 0.15, 1);
      bendAmp = peak * live;
      heat = margins.covered ? 0.08 : clamp(margins.peakDb / 12, 0.2, 1);
      phase = Math.sin(t * knobs.bend);
    }

    root.current.position.set(0, y, 0);
    const color = flexTint(heat);
    for (let i = 0; i < 7; i++) {
      const node = nodes.current[i];
      if (!node) continue;
      const shape = Math.sin(Math.PI * (i / 6));
      node.position.x = bendAmp * shape * phase;
      const mesh = node.children[0] as Mesh | undefined;
      if (mesh) (mesh.material as MeshPhysicalMaterial).color.copy(color);
    }
  });

  return (
    <group ref={root} visible={false}>
      {Array.from({ length: 6 }, (_, i) => (
        <group
          key={i}
          ref={(node) => {
            nodes.current[i] = node;
          }}
          position={[0, -0.42 + i * 0.14, 0]}
        >
          <mesh {...handlers}>
            <cylinderGeometry args={[0.09, 0.09, 0.13, 18]} />
            <meshPhysicalMaterial color={SKY} metalness={0.58} roughness={0.26} />
          </mesh>
        </group>
      ))}
      <group
        ref={(node) => {
          nodes.current[6] = node;
        }}
        position={[0, 0.48, 0]}
      >
        <mesh {...handlers}>
          <coneGeometry args={[0.09, 0.2, 16]} />
          <meshPhysicalMaterial color={STEEL} metalness={0.6} roughness={0.26} />
        </mesh>
      </group>
      <mesh geometry={bell} position={[0, -0.5, 0]}>
        <meshPhysicalMaterial color="#8d8478" metalness={0.7} roughness={0.28} side={DoubleSide} />
      </mesh>
    </group>
  );
}
