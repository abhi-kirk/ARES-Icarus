import type { SceneId } from "./scenes";

/** Story order for Rocket Dynamics. URL segment is `slug`. */
export type ChapterId = "state" | "loop" | "frequency" | "turn" | "vehicle" | "descent" | "propellant" | "loads" | "fatigue" | "weibull" | "systems" | "diagnostics";

/** Part I is flight dynamics. Part II is the reliability track. */
export type CatalogPart = "dynamics" | "reliability";

export type CatalogScene = {
  slug: string;
  name: string;
  /** Set when the picture and buffer exist in `scenes.ts`. */
  sceneId?: SceneId;
  ready: boolean;
};

export type CatalogChapter = {
  id: ChapterId;
  slug: string;
  title: string;
  part: CatalogPart;
  scenes: CatalogScene[];
};

export const CHAPTERS: CatalogChapter[] = [
  {
    id: "state",
    slug: "state",
    title: "The state",
    part: "dynamics",
    scenes: [
      { slug: "spring", name: "The spring", sceneId: "state", ready: true },
      { slug: "step", name: "The step", sceneId: "step", ready: true },
      { slug: "burn", name: "The burn", sceneId: "mass", ready: true },
      { slug: "engine", name: "The engine", sceneId: "engine", ready: true },
    ],
  },
  {
    id: "loop",
    slug: "loop",
    title: "The loop",
    part: "dynamics",
    scenes: [
      { slug: "open-loop", name: "Open loop", sceneId: "loopOpen", ready: true },
      { slug: "error-response", name: "Three reactions to an error", sceneId: "loopError", ready: true },
      { slug: "equilibrium", name: "Equilibrium and linearization", sceneId: "loopEquil", ready: true },
      { slug: "unstable-hover", name: "Hover that is unstable and still lands", sceneId: "loopHover", ready: true },
      { slug: "hidden-mode", name: "A mode the loop misses", sceneId: "loopMode", ready: true },
      { slug: "sample-time", name: "Sample time and delay", sceneId: "loopSample", ready: true },
    ],
  },
  {
    id: "frequency",
    slug: "frequency",
    title: "The frequency",
    part: "dynamics",
    scenes: [
      { slug: "margins", name: "The margins", sceneId: "freqMargin", ready: true },
      { slug: "delay", name: "Delay", sceneId: "freqDelay", ready: true },
      { slug: "notch", name: "The notch", sceneId: "freqNotch", ready: true },
    ],
  },
  {
    id: "turn",
    slug: "turn",
    title: "The turn",
    part: "dynamics",
    scenes: [
      { slug: "frames", name: "Frames", sceneId: "turnFrames", ready: true },
      { slug: "gimbal-lock", name: "Gimbal lock", sceneId: "turnLock", ready: true },
      { slug: "quaternions", name: "Quaternions", sceneId: "turnQuat", ready: true },
      { slug: "spin", name: "Spin", sceneId: "turnSpin", ready: true },
      { slug: "inertia-torque", name: "Inertia and torque", sceneId: "turnInertia", ready: true },
      { slug: "gimbal-allocation", name: "Gimbal and allocation", sceneId: "turnGimbal", ready: true },
      { slug: "air-cp", name: "Air and center of pressure", sceneId: "turnAir", ready: true },
      { slug: "slosh", name: "Tank that drains and sloshes", sceneId: "turnSlosh", ready: true },
    ],
  },
  {
    id: "vehicle",
    slug: "vehicle",
    title: "The vehicle",
    part: "dynamics",
    scenes: [
      { slug: "ascent", name: "Ascent", sceneId: "vehAscent", ready: true },
      { slug: "thrust-axis", name: "Thrust along the nose", sceneId: "vehNose", ready: true },
      { slug: "wind", name: "Wind", sceneId: "vehWind", ready: true },
      { slug: "estimate", name: "Sensors and an estimate", sceneId: "vehEstimate", ready: true },
      { slug: "guidance", name: "Guidance", sceneId: "vehGuide", ready: true },
      { slug: "autopilot", name: "Autopilot as mass and air change", sceneId: "vehAuto", ready: true },
    ],
  },
  {
    id: "descent",
    slug: "descent",
    title: "The best descent",
    part: "dynamics",
    scenes: [
      { slug: "cost", name: "A cost that makes a gain", sceneId: "desCost", ready: true },
      { slug: "constraints", name: "A path under constraints", sceneId: "desPath", ready: true },
      { slug: "lossless", name: "Lossless convexification", sceneId: "desLoss", ready: true },
      { slug: "scvx", name: "Successive convexification", sceneId: "desScvx", ready: true },
      { slug: "gusto", name: "GuSTO", sceneId: "desGusto", ready: true },
      { slug: "replanning", name: "Replanning", sceneId: "desReplan", ready: true },
      { slug: "missed", name: "Runs that do not land", sceneId: "desMiss", ready: true },
    ],
  },
  {
    id: "propellant",
    slug: "propellant",
    title: "The propellant",
    part: "dynamics",
    scenes: [
      { slug: "equation", name: "The rocket equation", sceneId: "propEq", ready: true },
      { slug: "nozzle", name: "The nozzle", sceneId: "propNozzle", ready: true },
      { slug: "stages", name: "Two stages", sceneId: "propStage", ready: true },
      { slug: "gravity", name: "Gravity loss", sceneId: "propLoss", ready: true },
    ],
  },
  {
    id: "loads",
    slug: "loads",
    title: "The loads",
    part: "reliability",
    scenes: [
      { slug: "max-q", name: "Dynamic pressure and Max\u2011Q", sceneId: "loadMaxQ", ready: true },
      { slug: "q-alpha", name: "Angle of attack and q·α", sceneId: "loadQAlpha", ready: true },
      { slug: "envelope", name: "Heat shield and load limits", sceneId: "loadEnv", ready: true },
    ],
  },
  {
    id: "fatigue",
    slug: "fatigue",
    title: "The fatigue",
    part: "reliability",
    scenes: [
      { slug: "sn-curve", name: "Stress and cycles to failure", sceneId: "fatSN", ready: true },
      { slug: "miner", name: "Miner's rule across mixed flights", sceneId: "fatMiner", ready: true },
      { slug: "safety-factor", name: "Factor of safety and scatter", sceneId: "fatMargin", ready: true },
    ],
  },
  {
    id: "weibull",
    slug: "weibull",
    title: "The Weibull",
    part: "reliability",
    scenes: [
      { slug: "hazard", name: "The hazard rate and shape β", sceneId: "weibHazard", ready: true },
      { slug: "survival", name: "Survival curve and B10 life", sceneId: "weibSurvival", ready: true },
      { slug: "censoring", name: "Right-censored fleets", sceneId: "weibCensor", ready: true },
    ],
  },
  {
    id: "systems",
    slug: "systems",
    title: "The systems",
    part: "reliability",
    scenes: [
      { slug: "series", name: "Series chains and weakest links", sceneId: "sysSeries", ready: true },
      { slug: "parallel", name: "Parallel redundancy and common cause", sceneId: "sysParallel", ready: true },
      { slug: "k-of-n", name: "Engine-out: k-of-n voting", sceneId: "sysKofN", ready: true },
    ],
  },
  {
    id: "diagnostics",
    slug: "diagnostics",
    title: "The diagnostics",
    part: "reliability",
    scenes: [
      { slug: "residuals", name: "Innovation residuals and χ² gates", sceneId: "diagRes", ready: true },
      { slug: "roc", name: "False alarms vs. missed faults", sceneId: "diagRoc", ready: true },
      { slug: "detection-delay", name: "Persistence windows and safe aborts", sceneId: "diagDelay", ready: true },
    ],
  },
];

export const DYNAMICS_PREFIX = "/dynamics";

/** First scene a visitor should see when a path is missing or not ready yet. */
export const DEFAULT_SCENE: SceneId = "state";

export function chapterBySlug(slug: string): CatalogChapter | undefined {
  return CHAPTERS.find((chapter) => chapter.slug === slug);
}

export function chaptersForPart(part: CatalogPart): CatalogChapter[] {
  return CHAPTERS.filter((chapter) => chapter.part === part);
}

export function chapterById(id: ChapterId): CatalogChapter {
  const found = CHAPTERS.find((chapter) => chapter.id === id);
  if (!found) return CHAPTERS[0];
  return found;
}

export function sceneEntry(chapterSlug: string, sceneSlug: string): { chapter: CatalogChapter; scene: CatalogScene } | null {
  const chapter = chapterBySlug(chapterSlug);
  if (!chapter) return null;
  const scene = chapter.scenes.find((item) => item.slug === sceneSlug);
  if (!scene) return null;
  return { chapter, scene };
}

export function pathForEntry(chapterSlug: string, sceneSlug: string): string {
  return `${DYNAMICS_PREFIX}/${chapterSlug}/${sceneSlug}`;
}

export function pathForSceneId(id: SceneId): string {
  for (const chapter of CHAPTERS) {
    for (const scene of chapter.scenes) {
      if (scene.sceneId === id) return pathForEntry(chapter.slug, scene.slug);
    }
  }
  return pathForEntry("state", "spring");
}

export function defaultDynamicsPath(): string {
  return pathForSceneId(DEFAULT_SCENE);
}

export function chapterForSceneId(id: SceneId): CatalogChapter {
  for (const chapter of CHAPTERS) {
    if (chapter.scenes.some((scene) => scene.sceneId === id)) return chapter;
  }
  return CHAPTERS[0];
}

export type ReadyScene = CatalogScene & { sceneId: SceneId };

export function readyScenesInChapter(chapterId: ChapterId): ReadyScene[] {
  return chapterById(chapterId).scenes.filter(
    (scene): scene is ReadyScene => scene.ready && scene.sceneId !== undefined,
  );
}

export type ReadySceneRef = ReadyScene & { chapter: CatalogChapter };

function readyScenesGlobal(): ReadySceneRef[] {
  return CHAPTERS.flatMap((chapter) =>
    readyScenesInChapter(chapter.id).map((scene) => ({ ...scene, chapter })),
  );
}

export function prevSceneGlobal(id: SceneId): ReadySceneRef | null {
  const all = readyScenesGlobal();
  const index = all.findIndex((scene) => scene.sceneId === id);
  if (index <= 0) return null;
  return all[index - 1];
}

export function nextSceneGlobal(id: SceneId): ReadySceneRef | null {
  const all = readyScenesGlobal();
  const index = all.findIndex((scene) => scene.sceneId === id);
  if (index < 0 || index >= all.length - 1) return null;
  return all[index + 1];
}

export function sceneIdFromPath(path: string): SceneId | null {
  const parsed = parseDynamicsPath(path);
  if (!parsed) return null;
  const entry = sceneEntry(parsed.chapterSlug, parsed.sceneSlug);
  if (!entry || !entry.scene.ready || !entry.scene.sceneId) return null;
  return entry.scene.sceneId;
}

export function parseDynamicsPath(path: string): { chapterSlug: string; sceneSlug: string } | null {
  const clean = path.endsWith("/") && path.length > 1 ? path.slice(0, -1) : path;
  if (!clean.startsWith(`${DYNAMICS_PREFIX}/`)) return null;
  const rest = clean.slice(DYNAMICS_PREFIX.length + 1);
  if (!rest) return null;
  const parts = rest.split("/").filter(Boolean);
  if (parts.length === 2) {
    return { chapterSlug: parts[0], sceneSlug: parts[1] };
  }
  return null;
}

/** Old flat URLs: /dynamics/spring → state/spring */
const LEGACY_SCENE_SLUG: Record<string, { chapterSlug: string; sceneSlug: string }> = {
  spring: { chapterSlug: "state", sceneSlug: "spring" },
  step: { chapterSlug: "state", sceneSlug: "step" },
  burn: { chapterSlug: "state", sceneSlug: "burn" },
  engine: { chapterSlug: "state", sceneSlug: "engine" },
};

const LEGACY_MODEL = "/model";

export function redirectForPath(path: string): string | null {
  const clean = path.endsWith("/") && path.length > 1 ? path.slice(0, -1) : path;

  if (clean === LEGACY_MODEL) return defaultDynamicsPath();

  if (clean === DYNAMICS_PREFIX) return defaultDynamicsPath();

  if (!clean.startsWith(`${DYNAMICS_PREFIX}/`)) return null;

  const rest = clean.slice(DYNAMICS_PREFIX.length + 1);
  const parts = rest.split("/").filter(Boolean);

  if (parts.length === 1) {
    const only = parts[0];
    const legacy = LEGACY_SCENE_SLUG[only];
    if (legacy) return pathForEntry(legacy.chapterSlug, legacy.sceneSlug);
    const chapter = chapterBySlug(only);
    if (chapter) {
      const first = chapter.scenes.find((scene) => scene.ready && scene.sceneId);
      if (first) return pathForEntry(chapter.slug, first.slug);
      return defaultDynamicsPath();
    }
    return defaultDynamicsPath();
  }

  if (parts.length === 2) {
    const entry = sceneEntry(parts[0], parts[1]);
    if (!entry) return defaultDynamicsPath();
    if (!entry.scene.ready || !entry.scene.sceneId) return defaultDynamicsPath();
    return null;
  }

  return defaultDynamicsPath();
}

export function isDynamicsPath(path: string): boolean {
  if (redirectForPath(path) !== null) return true;
  return sceneIdFromPath(path) !== null;
}
