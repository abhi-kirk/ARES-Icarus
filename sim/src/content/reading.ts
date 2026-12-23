import type { SceneId } from "../scenes";
import type { ReadingMap } from "./types";
import { STATE_READING } from "./chapters/state";
import { LOOP_READING } from "./chapters/loop";
import { TURN_READING } from "./chapters/turn";
import { VEHICLE_READING } from "./chapters/vehicle";
import { DESCENT_READING } from "./chapters/descent";
import { PROPELLANT_READING } from "./chapters/propellant";
import { FREQUENCY_READING } from "./chapters/frequency";
import { LOADS_READING } from "./chapters/loads";
import { FATIGUE_READING } from "./chapters/fatigue";
import { WEIBULL_READING } from "./chapters/weibull";
import { SYSTEMS_READING } from "./chapters/systems";
import { DIAGNOSTICS_READING } from "./chapters/diagnostics";

// Public left-side copy. Tutor-only focus strings travel with each thread.
// The first block of a scene is the plain fundamental. The blocks under it carry the equations.

export const READING: ReadingMap = {
  ...STATE_READING,
  ...LOOP_READING,
  ...TURN_READING,
  ...VEHICLE_READING,
  ...DESCENT_READING,
  ...PROPELLANT_READING,
  ...FREQUENCY_READING,
  ...LOADS_READING,
  ...FATIGUE_READING,
  ...WEIBULL_READING,
  ...SYSTEMS_READING,
  ...DIAGNOSTICS_READING,
};

export function readingFor(id: SceneId) {
  return READING[id];
}
