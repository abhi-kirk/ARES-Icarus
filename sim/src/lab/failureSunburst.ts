import { CYCLE_LABELS, SUBSYSTEM_LABELS, type FailureAtlasEvent } from "./failureTypes";

function humanizeToken(raw: string | null | undefined): string {
  if (raw === null || raw === undefined) return "—";
  const trimmed = String(raw).trim();
  if (!trimmed) return "—";
  if (trimmed === "U" || trimmed.toLowerCase() === "unknown") return "Unknown";
  return trimmed
    .replace(/[_-]+/g, " ")
    .replace(/\s+/g, " ")
    .replace(/^[a-z]/, (ch) => ch.toUpperCase());
}

export type SunburstRing = "cycle" | "regime";

export type SunburstNode = {
  name: string;
  key: string;
  kind: "root" | "cycle" | "regime" | "subsystem" | "family";
  token: string;
  count: number;
  children?: SunburstNode[];
};

export function isUnknownToken(value: string | null | undefined): boolean {
  if (value === null || value === undefined) return true;
  const trimmed = String(value).trim().toLowerCase();
  return trimmed === "" || trimmed === "unknown" || trimmed === "u" || trimmed === "null";
}

export function familyToken(event: FailureAtlasEvent): string {
  return event.vehicle_family || event.vehicle || "unknown";
}

export function ringOneToken(event: FailureAtlasEvent, ring: SunburstRing): string {
  if (ring === "regime") return String(event.atlas_regime || "unknown");
  return event.propulsion_cycle || "unknown";
}

export function ringOneLabel(token: string, ring: SunburstRing): string {
  if (ring === "cycle") return CYCLE_LABELS[token] ?? humanizeToken(token);
  return humanizeToken(token);
}

export function subsystemLabel(token: string): string {
  return SUBSYSTEM_LABELS[token] ?? humanizeToken(token);
}

export function eventIsClassified(event: FailureAtlasEvent, ring: SunburstRing): boolean {
  return !isUnknownToken(ringOneToken(event, ring)) && !isUnknownToken(event.subsystem) && !isUnknownToken(familyToken(event));
}

export function sunburstEvents(
  events: FailureAtlasEvent[],
  includeUnknown: boolean,
  ring: SunburstRing,
): FailureAtlasEvent[] {
  if (includeUnknown) return events;
  return events.filter((event) => eventIsClassified(event, ring));
}

function nestCounts(events: FailureAtlasEvent[], ring: SunburstRing): SunburstNode {
  const root: SunburstNode = {
    name: "All failures",
    key: "root",
    kind: "root",
    token: "root",
    count: events.length,
    children: [],
  };

  const ringMap = new Map<string, Map<string, Map<string, number>>>();
  for (const event of events) {
    const a = ringOneToken(event, ring);
    const b = event.subsystem || "unknown";
    const c = familyToken(event);
    let subsystems = ringMap.get(a);
    if (!subsystems) {
      subsystems = new Map();
      ringMap.set(a, subsystems);
    }
    let families = subsystems.get(b);
    if (!families) {
      families = new Map();
      subsystems.set(b, families);
    }
    families.set(c, (families.get(c) ?? 0) + 1);
  }

  const ringKind = ring === "cycle" ? "cycle" : "regime";
  const ringEntries = [...ringMap.entries()].sort((left, right) => {
    const leftCount = [...left[1].values()].reduce((sum, fam) => sum + [...fam.values()].reduce((a, b) => a + b, 0), 0);
    const rightCount = [...right[1].values()].reduce((sum, fam) => sum + [...fam.values()].reduce((a, b) => a + b, 0), 0);
    return rightCount - leftCount || left[0].localeCompare(right[0]);
  });

  for (const [ringToken, subsystems] of ringEntries) {
    const ringNode: SunburstNode = {
      name: ringOneLabel(ringToken, ring),
      key: `${ringKind}:${ringToken}`,
      kind: ringKind,
      token: ringToken,
      count: 0,
      children: [],
    };
    const subsystemEntries = [...subsystems.entries()].sort((left, right) => {
      const leftCount = [...left[1].values()].reduce((a, b) => a + b, 0);
      const rightCount = [...right[1].values()].reduce((a, b) => a + b, 0);
      return rightCount - leftCount || left[0].localeCompare(right[0]);
    });
    for (const [subToken, families] of subsystemEntries) {
      const subNode: SunburstNode = {
        name: subsystemLabel(subToken),
        key: `${ringKind}:${ringToken}|sub:${subToken}`,
        kind: "subsystem",
        token: subToken,
        count: 0,
        children: [],
      };
      const familyEntries = [...families.entries()].sort((left, right) => right[1] - left[1] || left[0].localeCompare(right[0]));
      for (const [famToken, count] of familyEntries) {
        subNode.children!.push({
          name: isUnknownToken(famToken) ? "Unknown" : famToken,
          key: `${subNode.key}|fam:${famToken}`,
          kind: "family",
          token: famToken,
          count,
        });
        subNode.count += count;
      }
      ringNode.children!.push(subNode);
      ringNode.count += subNode.count;
    }
    root.children!.push(ringNode);
  }

  return root;
}

export function buildSunburstTree(
  events: FailureAtlasEvent[],
  includeUnknown: boolean,
  ring: SunburstRing,
): SunburstNode {
  return nestCounts(sunburstEvents(events, includeUnknown, ring), ring);
}

export function sunburstPathFilters(node: SunburstNode): {
  cycle?: string;
  regime?: string;
  subsystem?: string;
  family?: string;
} {
  if (node.kind === "root") return {};
  const parts = node.key.split("|");
  const out: { cycle?: string; regime?: string; subsystem?: string; family?: string } = {};
  for (const part of parts) {
    if (part.startsWith("cycle:")) out.cycle = part.slice(6);
    if (part.startsWith("regime:")) out.regime = part.slice(7);
    if (part.startsWith("sub:")) out.subsystem = part.slice(4);
    if (part.startsWith("fam:")) out.family = part.slice(4);
  }
  return out;
}
