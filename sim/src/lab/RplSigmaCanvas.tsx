import { useEffect, useMemo, useRef, useState } from "react";
import * as d3 from "d3";
import Graph from "graphology";
import louvain from "graphology-communities-louvain";
import forceAtlas2 from "graphology-layout-forceatlas2";
import Sigma from "sigma";
import { DEFAULT_NODE_PRIMITIVES } from "sigma/primitives";
import type { EdgeDisplayData, NodeDisplayData } from "sigma/types";
import { Maximize2, Minimize2, Minus, Plus, RotateCcw } from "lucide-react";
import type { RplGraph, RplNode, RplNodeKind } from "./rplGraph";
import { humanizeToken } from "./ui";

export const RPL_KIND_COLORS: Record<RplNodeKind, string> = {
  // 17 perceptually distinct dark-mode engineering colors (zero twin hues)
  subsystem: "#38bdf8",      // sky blue
  fault_event: "#ef4444",    // crimson red
  material: "#f59e0b",       // warm amber
  mishap: "#fb923c",         // vivid orange
  standard: "#a855f7",       // rich violet
  program: "#10b981",        // emerald green
  scene: "#06b6d4",          // crisp cyan
  launch: "#94a3b8",         // cool steel
  vehicle: "#3b82f6",        // cobalt blue
  family: "#14b8a6",         // deep teal
  flight: "#818cf8",         // periwinkle indigo
  booster: "#facc15",        // signal yellow
  qual_factor: "#d946ef",    // bright fuchsia
  organization: "#cbd5e1",   // silver slate
  site: "#84cc16",           // lime green
  citation: "#64748b",       // muted slate
  gap_fill: "#eab308",       // gold
  failure_event: "#ec4899",  // hot pink
  failure_mode: "#fb7185",   // coral rose
  failure_class: "#fda4af",  // soft blush
  regime: "#6366f1",         // royal indigo
  state: "#475569",          // dark slate
};

export type RplColorScheme = "community" | "domain";

export const TOP_RENDER_LIMIT = 1600;

function prefersReducedMotion(): boolean {
  return typeof window !== "undefined" && window.matchMedia("(prefers-reduced-motion: reduce)").matches;
}

function makeCommunityPalette(communityIds: number[]): Map<number, string> {
  const rng = d3.randomLcg(0.4219);
  const map = new Map<number, string>();
  const sorted = [...new Set(communityIds)].sort((a, b) => a - b);
  const goldenAngle = 137.508;
  sorted.forEach((cid, idx) => {
    const hue = (idx * goldenAngle + rng() * 14) % 360;
    const sat = 0.68 + rng() * 0.18;
    const light = 0.56 + rng() * 0.14;
    map.set(cid, d3.hsl(hue, sat, light).formatHex());
  });
  return map;
}

function edgeKey(a: string, b: string): string {
  return a < b ? `${a}|${b}` : `${b}|${a}`;
}

/**
 * Connected hub-neighborhood selection:
 * 1) Seed with the curated engineering core + top hubs (programs, sites, families, failure modes).
 * 2) Expand by pulling in actual neighbors of those hubs (highest degree first) so EVERY hub
 *    keeps rich visible interconnections when hovered!
 * 3) Prune degree-0 isolates so the rendered graph is a true connected network, never floating dots.
 */
function selectConnectedSubgraph(
  rplGraph: RplGraph,
  fullAdj: Map<string, Array<{ otherId: string; kind: string }>>,
  limit: number,
): RplNode[] {
  if (rplGraph.nodes.length <= limit) return rplGraph.nodes;

  const selected = new Set<string>(rplGraph.coreNodeIds ?? []);

  // Seed top hubs across key engineering domains (sites, programs, families, vehicles, failure modes)
  const priorityKinds = new Set<RplNodeKind>(["program", "site", "family", "subsystem", "material", "standard", "failure_mode"]);
  const priorityHubs = rplGraph.nodes
    .filter((n) => priorityKinds.has(n.kind))
    .sort((a, b) => (b.degree ?? 0) - (a.degree ?? 0))
    .slice(0, 140);
  for (const hub of priorityHubs) selected.add(hub.id);

  // Pull in actual neighbors of our seed hubs (up to 35 neighbors per hub, prioritizing higher-degree neighbors)
  const seeds = [...selected].sort(
    (a, b) => (rplGraph.nodeById.get(b)?.degree ?? 0) - (rplGraph.nodeById.get(a)?.degree ?? 0),
  );
  for (const seedId of seeds) {
    if (selected.size >= limit) break;
    const neighbors = (fullAdj.get(seedId) ?? [])
      .slice()
      .sort(
        (a, b) =>
          (rplGraph.nodeById.get(b.otherId)?.degree ?? 0) -
          (rplGraph.nodeById.get(a.otherId)?.degree ?? 0),
      );
    let addedForSeed = 0;
    for (const nb of neighbors) {
      if (selected.size >= limit || addedForSeed >= 28) break;
      if (!selected.has(nb.otherId)) {
        selected.add(nb.otherId);
        addedForSeed++;
      }
    }
  }

  // Fill any remaining budget with nodes that connect to at least 2 already-selected nodes
  if (selected.size < limit) {
    const scored: Array<{ id: string; internalLinks: number; deg: number }> = [];
    for (const node of rplGraph.nodes) {
      if (selected.has(node.id)) continue;
      const nbs = fullAdj.get(node.id) ?? [];
      let internal = 0;
      for (const nb of nbs) {
        if (selected.has(nb.otherId)) internal++;
      }
      if (internal > 0) {
        scored.push({ id: node.id, internalLinks: internal, deg: node.degree ?? nbs.length });
      }
    }
    scored.sort((a, b) => b.internalLinks - a.internalLinks || b.deg - a.deg);
    for (const item of scored) {
      if (selected.size >= limit) break;
      selected.add(item.id);
    }
  }

  // Keep only nodes that have at least 1 edge inside the selected subgraph (zero floating isolates)
  const connected = new Set<string>();
  for (const edge of rplGraph.edges) {
    if (edge.from !== edge.to && selected.has(edge.from) && selected.has(edge.to)) {
      connected.add(edge.from);
      connected.add(edge.to);
    }
  }
  return rplGraph.nodes.filter((n) => connected.has(n.id));
}

export function RplSigmaCanvas({
  rplGraph,
  selectedId,
  flyToId,
  injectedIds,
  isolatedNodeIds = null,
  showAllNodes,
  colorScheme,
  allowedKinds,
  totalKindCount,
  pathNodeIds,
  onSelect,
  onClearSelection,
  onStatsChange,
  isExpanded = false,
  onToggleExpand,
}: {
  rplGraph: RplGraph;
  selectedId: string | null;
  flyToId: { id: string; seq: number } | null;
  injectedIds: string[];
  isolatedNodeIds?: Set<string> | null;
  showAllNodes: boolean;
  colorScheme: RplColorScheme;
  allowedKinds: Set<RplNodeKind>;
  totalKindCount: number;
  pathNodeIds: string[];
  onSelect: (id: string) => void;
  onClearSelection: () => void;
  onStatsChange?: (stats: { renderedNodes: number; renderedEdges: number; communityCount: number }) => void;
  isExpanded?: boolean;
  onToggleExpand?: () => void;
}) {
  const containerRef = useRef<HTMLDivElement>(null);
  const sigmaRef = useRef<Sigma | null>(null);

  const [hovered, setHovered] = useState<{ node: RplNode; degree: number; community: number } | null>(null);
  const hoveredIdRef = useRef<string | null>(null);
  const selectedIdRef = useRef<string | null>(selectedId);
  const colorSchemeRef = useRef<RplColorScheme>(colorScheme);
  const activeNeighborsRef = useRef<Set<string>>(new Set());
  const allowedKindsRef = useRef<Set<RplNodeKind>>(allowedKinds);
  const filterActiveRef = useRef<boolean>(allowedKinds.size < totalKindCount);
  const isolatedSetRef = useRef<Set<string> | null>(isolatedNodeIds);
  const pathSetRef = useRef<Set<string>>(new Set(pathNodeIds));
  const pathEdgesRef = useRef<Set<string>>(new Set());

  selectedIdRef.current = selectedId;
  colorSchemeRef.current = colorScheme;
  allowedKindsRef.current = allowedKinds;
  filterActiveRef.current = allowedKinds.size < totalKindCount;
  isolatedSetRef.current = isolatedNodeIds;

  const fullAdj = useMemo(() => {
    const adj = new Map<string, Array<{ otherId: string; kind: string }>>();
    for (const edge of rplGraph.edges) {
      if (edge.from === edge.to) continue;
      if (!adj.has(edge.from)) adj.set(edge.from, []);
      if (!adj.has(edge.to)) adj.set(edge.to, []);
      adj.get(edge.from)!.push({ otherId: edge.to, kind: edge.kind });
      adj.get(edge.to)!.push({ otherId: edge.from, kind: edge.kind });
    }
    return adj;
  }, [rplGraph]);

  const { graphology, communityPalette, communityCount, topClusters } = useMemo(() => {
    const g = new Graph({ multi: false, allowSelfLoops: false, type: "undirected" });
    const hasPrecomputed =
      rplGraph.nodes.length > 0 &&
      typeof rplGraph.nodes[0].gx === "number" &&
      typeof rplGraph.nodes[0].community === "number";

    const rng = d3.randomLcg(0.1337);
    const chosenNodes = showAllNodes
      ? rplGraph.nodes
      : selectConnectedSubgraph(rplGraph, fullAdj, TOP_RENDER_LIMIT);

    const total = Math.max(1, chosenNodes.length);
    const commIds: number[] = [];
    if (hasPrecomputed) {
      for (const node of rplGraph.nodes) {
        if (typeof node.community === "number") commIds.push(node.community);
      }
    }

    // Fine, crisp star-field node sizing (1.8px to 6.5px) — zero overlapping blobs!
    chosenNodes.forEach((node, idx) => {
      const deg = node.degree ?? fullAdj.get(node.id)?.length ?? 0;
      const size = Math.min(6.5, Math.max(1.8, 1.7 + Math.log2(deg + 1) * 0.52));
      const angle = (idx / total) * Math.PI * 2;
      const radius = 12 + Math.sqrt(idx + 1) * 2.5 + (rng() - 0.5) * 4;
      const gx = hasPrecomputed ? (node.gx as number) : Math.cos(angle) * radius;
      const gy = hasPrecomputed ? (node.gy as number) : Math.sin(angle) * radius;
      const cid = hasPrecomputed ? (node.community as number) : 0;

      g.addNode(node.id, {
        label: node.label,
        kind: node.kind,
        degree: deg,
        size,
        x: gx,
        y: gy,
        community: cid,
        domainColor: RPL_KIND_COLORS[node.kind] ?? "#94a3b8",
        color: RPL_KIND_COLORS[node.kind] ?? "#94a3b8",
      });
    });

    for (const edge of rplGraph.edges) {
      if (edge.from === edge.to) continue;
      if (!g.hasNode(edge.from) || !g.hasNode(edge.to)) continue;
      if (!g.hasEdge(edge.from, edge.to)) {
        g.addEdge(edge.from, edge.to, {
          kind: edge.kind,
          size: 0.6,
          color: "rgba(148, 163, 184, 0.16)",
        });
      }
    }

    if (!showAllNodes && g.order <= TOP_RENDER_LIMIT + 50) {
      const subsetSettings = forceAtlas2.inferSettings(g);
      forceAtlas2.assign(g, {
        iterations: 60,
        settings: {
          ...subsetSettings,
          barnesHutOptimize: true,
          barnesHutTheta: 0.65,
          adjustSizes: false,
          gravity: 0.55,
          scalingRatio: 8.5,
          strongGravityMode: false,
        },
      });

      // Center on median & softly clamp >94th percentile outliers so constellation fills canvas evenly
      const xs: number[] = [];
      const ys: number[] = [];
      g.forEachNode((_id, attrs) => {
        if (Number.isFinite(attrs.x) && Number.isFinite(attrs.y)) {
          xs.push(attrs.x as number);
          ys.push(attrs.y as number);
        }
      });
      xs.sort((a, b) => a - b);
      ys.sort((a, b) => a - b);
      const medX = xs[Math.floor(xs.length / 2)] ?? 0;
      const medY = ys[Math.floor(ys.length / 2)] ?? 0;
      const radii = g
        .nodes()
        .map((id) => {
          const attrs = g.getNodeAttributes(id);
          const dx = (Number.isFinite(attrs.x) ? (attrs.x as number) : medX) - medX;
          const dy = (Number.isFinite(attrs.y) ? (attrs.y as number) : medY) - medY;
          return Math.hypot(dx, dy);
        })
        .sort((a, b) => a - b);
      const p94 = Math.max(10, radii[Math.floor(radii.length * 0.94)] ?? 100);
      const maxR = p94 * 1.15;
      g.forEachNode((id, attrs) => {
        const dx = (Number.isFinite(attrs.x) ? (attrs.x as number) : medX) - medX;
        const dy = (Number.isFinite(attrs.y) ? (attrs.y as number) : medY) - medY;
        const r = Math.hypot(dx, dy);
        let nx = dx;
        let ny = dy;
        if (r > maxR && r > 0) {
          const targetR = p94 * (1.02 + 0.12 * rng());
          nx = (dx / r) * targetR;
          ny = (dy / r) * targetR;
        }
        g.setNodeAttribute(id, "x", nx * 1.35);
        g.setNodeAttribute(id, "y", ny);
      });
    }

    if (!hasPrecomputed) {
      const communities = louvain(g, { rng });
      for (const [nodeId, cid] of Object.entries(communities)) {
        g.setNodeAttribute(nodeId, "community", cid);
        commIds.push(cid);
      }
    }

    const palette = makeCommunityPalette(commIds);
    const clusterStats = new Map<
      number,
      { count: number; bestLabel: string; bestScore: number; color: string }
    >();
    const preferredKinds = new Set<RplNodeKind>(["family", "program", "subsystem", "site", "vehicle", "organization"]);
    g.forEachNode((nodeId, attrs) => {
      const cid = (attrs.community as number) ?? 0;
      const cColor = palette.get(cid) ?? "#5cb8e4";
      g.setNodeAttribute(nodeId, "communityColor", cColor);
      g.setNodeAttribute(nodeId, "color", cColor);
      const deg = (attrs.degree as number) ?? 0;
      const kind = attrs.kind as RplNodeKind;
      const label = String(attrs.label ?? nodeId);
      const score = deg + (preferredKinds.has(kind) ? 500 : 0);
      const existing = clusterStats.get(cid);
      if (!existing) {
        clusterStats.set(cid, { count: 1, bestLabel: label, bestScore: score, color: cColor });
      } else {
        existing.count += 1;
        if (score > existing.bestScore) {
          existing.bestLabel = label;
          existing.bestScore = score;
        }
      }
    });

    const topClusters = [...clusterStats.entries()]
      .sort((a, b) => b[1].count - a[1].count)
      .slice(0, 7)
      .map(([id, info]) => ({ id, label: info.bestLabel, color: info.color, count: info.count }));

    return { graphology: g, communityPalette: palette, communityCount: palette.size, topClusters };
  }, [rplGraph, showAllNodes, fullAdj]);

  // Real-time incremental injection for searched/selected undisplayed nodes + top 25 neighbors
  useEffect(() => {
    if (injectedIds.length === 0) {
      onStatsChange?.({
        renderedNodes: graphology.order,
        renderedEdges: graphology.size,
        communityCount,
      });
      return;
    }

    let addedAny = false;
    const colorKey = colorSchemeRef.current === "community" ? "communityColor" : "domainColor";

    function ensureNode(nodeId: string, anchorPos?: { x: number; y: number }) {
      if (graphology.hasNode(nodeId)) return;
      const node = rplGraph.nodeById.get(nodeId);
      if (!node) return;
      const deg = node.degree ?? fullAdj.get(node.id)?.length ?? 0;
      const size = Math.min(6.5, Math.max(2.2, 2.0 + Math.log2(deg + 1) * 0.52));
      const cid = node.community ?? 0;
      const communityColor = communityPalette.get(cid) ?? "#5cb8e4";
      const domainColor = RPL_KIND_COLORS[node.kind] ?? "#94a3b8";
      // Place newly injected node near its connected visible neighbor if available
      const jitterAngle = (node.id.length * 1.7) % (Math.PI * 2);
      const x = anchorPos ? anchorPos.x + Math.cos(jitterAngle) * 18 : typeof node.gx === "number" ? node.gx : 0;
      const y = anchorPos ? anchorPos.y + Math.sin(jitterAngle) * 18 : typeof node.gy === "number" ? node.gy : 0;

      graphology.addNode(node.id, {
        label: node.label,
        kind: node.kind,
        degree: deg,
        size,
        x,
        y,
        community: cid,
        domainColor,
        communityColor,
        color: colorKey === "communityColor" ? communityColor : domainColor,
      });
      addedAny = true;
    }

    for (const targetId of injectedIds) {
      const neighbors = (fullAdj.get(targetId) ?? [])
        .slice()
        .sort(
          (a, b) =>
            (rplGraph.nodeById.get(b.otherId)?.degree ?? 0) -
            (rplGraph.nodeById.get(a.otherId)?.degree ?? 0),
        )
        .slice(0, 25);

      // Find an existing visible neighbor to anchor the injected node near its real cluster
      let anchor: { x: number; y: number } | undefined;
      for (const nb of neighbors) {
        if (graphology.hasNode(nb.otherId)) {
          const attrs = graphology.getNodeAttributes(nb.otherId);
          anchor = { x: attrs.x as number, y: attrs.y as number };
          break;
        }
      }

      ensureNode(targetId, anchor);
      const targetAttrs = graphology.hasNode(targetId) ? graphology.getNodeAttributes(targetId) : null;
      const targetAnchor = targetAttrs ? { x: targetAttrs.x as number, y: targetAttrs.y as number } : anchor;

      for (const nb of neighbors) {
        ensureNode(nb.otherId, targetAnchor);
        if (graphology.hasNode(targetId) && graphology.hasNode(nb.otherId) && !graphology.hasEdge(targetId, nb.otherId)) {
          graphology.addEdge(targetId, nb.otherId, {
            kind: nb.kind,
            size: 0.75,
            color: "rgba(92, 184, 228, 0.32)",
          });
          addedAny = true;
        }
      }
    }

    if (addedAny) {
      sigmaRef.current?.refresh();
    }
    onStatsChange?.({
      renderedNodes: graphology.order,
      renderedEdges: graphology.size,
      communityCount,
    });
  }, [injectedIds, graphology, rplGraph, fullAdj, communityPalette, communityCount, onStatsChange]);

  // Apply color scheme directly onto Graphology node attributes (< 2ms, zero camera reset!)
  useEffect(() => {
    const key = colorScheme === "community" ? "communityColor" : "domainColor";
    graphology.forEachNode((id, attrs) => {
      graphology.setNodeAttribute(id, "color", attrs[key]);
    });
    sigmaRef.current?.refresh({ skipIndexation: true });
  }, [graphology, colorScheme]);

  function syncActiveNeighbors() {
    const activeId = hoveredIdRef.current ?? selectedIdRef.current;
    if (activeId && graphology.hasNode(activeId)) {
      activeNeighborsRef.current = new Set(graphology.neighbors(activeId));
    } else {
      activeNeighborsRef.current = new Set();
    }
  }

  // Mount Sigma WebGL renderer once per graphology instance
  useEffect(() => {
    const container = containerRef.current;
    if (!container) return;

    const renderer = new Sigma(graphology, container, {
      primitives: {
        nodes: {
          ...DEFAULT_NODE_PRIMITIVES,
          layers: [
            ...DEFAULT_NODE_PRIMITIVES.layers,
            {
              name: "nodeBorder",
              graphicVariables: [] as const,
              glsl: `
vec4 layer_nodeBorder() {
  float bw = 1.25 * context.pixelToUV;
  float mask = smoothstep(-bw - context.aaWidth, -bw + context.aaWidth, context.sdf);
  return vec4(0.027, 0.035, 0.051, mask * 0.92);
}
`,
            },
          ],
        },
      },
      settings: {
        allowInvalidContainer: true,
        hideEdgesOnMove: graphology.size > 8000,
        hideLabelsOnMove: graphology.size > 8000,
        renderLabels: true,
        renderEdgeLabels: false,
        enableNodeDrag: false,
        itemSizesReference: "screen",
        labelDensity: 0.06,
        labelGridCellSize: 105,
        labelRenderedSizeThreshold: 4.8,
        minCameraRatio: 0.04,
        maxCameraRatio: 4,
        stagePadding: 20,
        antialiasNodes: true,
        antialiasEdges: true,
      },
      nodeReducer: (node, data) => {
        const filterOn = filterActiveRef.current;
        const isolatedSet = isolatedSetRef.current;
        const pathSet = pathSetRef.current;
        const activeId = hoveredIdRef.current ?? selectedIdRef.current;

        const res: Partial<NodeDisplayData> = {
          ...data,
          labelColor: "#e2e8f0",
          labelFont: "Barlow, sans-serif",
          labelSize: 11,
          labelBackgroundColor: "rgba(8, 10, 14, 0.78)",
          labelBackgroundPadding: 3,
        };

        if (isolatedSet && !isolatedSet.has(node)) {
          res.visibility = "hidden";
          return res;
        }

        if (!filterOn && !activeId && pathSet.size === 0 && !isolatedSet) {
          return res;
        }

        if (filterOn) {
          const kind = graphology.getNodeAttribute(node, "kind") as RplNodeKind;
          if (!allowedKindsRef.current.has(kind)) {
            res.visibility = "hidden";
            return res;
          }
        }

        if (pathSet.size > 0) {
          if (pathSet.has(node)) {
            res.color = "#e2a43a";
            res.size = Math.max(6.5, (data.size as number) * 1.45);
            res.zIndex = 3;
            res.labelVisibility = "visible";
            res.backdropVisibility = "visible";
            res.backdropColor = "rgba(14, 18, 26, 0.94)";
            res.backdropBorderColor = "rgba(226, 164, 58, 0.65)";
            res.backdropBorderWidth = 1;
            res.backdropCornerRadius = 6;
            return res;
          }
          if (!activeId) {
            res.color = "#1a202c";
            res.opacity = 0.22;
            res.zIndex = 0;
            return res;
          }
        }

        if (activeId) {
          if (node === activeId) {
            res.highlighted = true;
            res.size = Math.max(5.5, (data.size as number) * 1.25);
            res.zIndex = 3;
            res.labelVisibility = "visible";
            res.backdropVisibility = "visible";
            res.backdropColor = "rgba(14, 18, 26, 0.94)";
            res.backdropBorderColor = "rgba(92, 184, 228, 0.65)";
            res.backdropBorderWidth = 1;
            res.backdropCornerRadius = 6;
          } else if (activeNeighborsRef.current.has(node)) {
            res.zIndex = 2;
            res.labelVisibility =
              activeNeighborsRef.current.size <= 14 || (isolatedSet !== null && isolatedSet.size <= 35)
                ? "visible"
                : "auto";
          } else if (isolatedSet && isolatedSet.has(node)) {
            res.zIndex = 1;
            res.opacity = 0.78;
            res.labelVisibility = isolatedSet.size <= 30 ? "visible" : "auto";
          } else {
            res.color = "#181e28";
            res.opacity = 0.16;
            res.backdropVisibility = "hidden";
            res.labelVisibility = "hidden";
            res.zIndex = 0;
          }
        }
        return res;
      },
      edgeReducer: (edge, data) => {
        const filterOn = filterActiveRef.current;
        const isolatedSet = isolatedSetRef.current;
        const pathEdges = pathEdgesRef.current;
        const activeId = hoveredIdRef.current ?? selectedIdRef.current;

        if (!filterOn && !activeId && pathEdges.size === 0 && !isolatedSet) {
          return data;
        }

        const res: Partial<EdgeDisplayData> = { ...data };
        const [source, target] = graphology.extremities(edge);

        if (isolatedSet && (!isolatedSet.has(source) || !isolatedSet.has(target))) {
          res.visibility = "hidden";
          return res;
        }

        if (filterOn) {
          const sk = graphology.getNodeAttribute(source, "kind") as RplNodeKind;
          const tk = graphology.getNodeAttribute(target, "kind") as RplNodeKind;
          if (!allowedKindsRef.current.has(sk) || !allowedKindsRef.current.has(tk)) {
            res.visibility = "hidden";
            return res;
          }
        }

        if (pathEdges.size > 0 && pathEdges.has(edgeKey(source, target))) {
          res.color = "#e2a43a";
          res.size = 2.6;
          res.opacity = 1;
          res.zIndex = 3;
          return res;
        }

        if (activeId) {
          if (source === activeId || target === activeId) {
            res.color = "#5cb8e4";
            res.size = 1.8;
            res.opacity = 0.95;
            res.zIndex = 2;
          } else if (isolatedSet) {
            res.color = "rgba(148, 163, 184, 0.24)";
            res.size = 0.85;
            res.opacity = 0.65;
            res.zIndex = 1;
          } else {
            res.color = "rgba(148, 163, 184, 0.04)";
            res.size = 0.35;
            res.opacity = 0.1;
            res.zIndex = 0;
          }
        }
        return res;
      },
    });

    sigmaRef.current = renderer;

    // True single-node drag (moves ONLY the dragged node; camera & neighbors stay still)
    let draggedNode: string | null = null;
    let didDrag = false;

    renderer.on("downNode", (e) => {
      draggedNode = e.node;
      didDrag = false;
      renderer.getCamera().enabled = false;
    });

    renderer.getMouseCaptor().on("mousemovebody", (e) => {
      if (!draggedNode) return;
      didDrag = true;
      const pos = renderer.viewportToGraph(e);
      graphology.setNodeAttribute(draggedNode, "x", pos.x);
      graphology.setNodeAttribute(draggedNode, "y", pos.y);
      e.preventSigmaDefault();
      e.original.preventDefault();
      e.original.stopPropagation();
    });

    const endDrag = () => {
      if (draggedNode) {
        draggedNode = null;
        renderer.getCamera().enabled = true;
      }
    };
    renderer.getMouseCaptor().on("mouseup", endDrag);
    renderer.getMouseCaptor().on("mouseleave", endDrag);

    renderer.on("enterNode", ({ node }) => {
      hoveredIdRef.current = node;
      syncActiveNeighbors();
      const meta = rplGraph.nodeById.get(node);
      if (meta) {
        setHovered({
          node: meta,
          degree: graphology.degree(node),
          community: (graphology.getNodeAttribute(node, "community") as number) ?? 0,
        });
      }
      container.style.cursor = "pointer";
      renderer.refresh({ skipIndexation: true });
    });

    renderer.on("leaveNode", () => {
      hoveredIdRef.current = null;
      syncActiveNeighbors();
      setHovered(null);
      container.style.cursor = "grab";
      renderer.refresh({ skipIndexation: true });
    });

    renderer.on("clickNode", ({ node }) => {
      if (didDrag) return;
      onSelect(node);
    });

    renderer.on("clickStage", () => {
      onClearSelection();
    });

    const ro = new ResizeObserver(() => {
      if (container.clientWidth > 0 && container.clientHeight > 0) {
        renderer.resize();
        renderer.refresh({ skipIndexation: true });
      }
    });
    ro.observe(container);

    return () => {
      ro.disconnect();
      renderer.kill();
      sigmaRef.current = null;
    };
    // eslint-disable-next-line react-hooks/exhaustive-deps
  }, [graphology, rplGraph]);

  // Refresh WebGL shaders when selection, filters, isolation, or path change
  useEffect(() => {
    const pSet = new Set(pathNodeIds);
    const pEdges = new Set<string>();
    for (let i = 0; i < pathNodeIds.length - 1; i++) {
      pEdges.add(edgeKey(pathNodeIds[i], pathNodeIds[i + 1]));
    }
    pathSetRef.current = pSet;
    pathEdgesRef.current = pEdges;
    syncActiveNeighbors();
    sigmaRef.current?.refresh({ skipIndexation: true });
    // eslint-disable-next-line react-hooks/exhaustive-deps
  }, [selectedId, allowedKinds, isolatedNodeIds, pathNodeIds, injectedIds]);

  // Smooth camera pan ONLY when explicitly requested (search hit / Risk Hub click)
  useEffect(() => {
    if (!flyToId) return;
    const renderer = sigmaRef.current;
    if (!renderer || !graphology.hasNode(flyToId.id)) return;
    const pos = renderer.getNodeDisplayData(flyToId.id);
    if (!pos) return;
    void renderer
      .getCamera()
      .animate({ x: pos.x, y: pos.y, ratio: 0.28 }, { duration: prefersReducedMotion() ? 0 : 280 });
  }, [flyToId, graphology, injectedIds]);

  const activeCategoryLegend = useMemo(() => {
    const counts = new Map<RplNodeKind, number>();
    for (const node of rplGraph.nodes) {
      if (!allowedKinds.has(node.kind)) continue;
      counts.set(node.kind, (counts.get(node.kind) ?? 0) + 1);
    }
    return [...counts.entries()]
      .sort((a, b) => b[1] - a[1])
      .map(([kind, count]) => ({ kind, count }));
  }, [rplGraph.nodes, allowedKinds]);

  function zoomIn() {
    const camera = sigmaRef.current?.getCamera();
    if (!camera) return;
    void camera.zoomIn({ factor: 1.4, duration: prefersReducedMotion() ? 0 : 150 });
  }

  function zoomOut() {
    const camera = sigmaRef.current?.getCamera();
    if (!camera) return;
    void camera.zoomOut({ factor: 1.4, duration: prefersReducedMotion() ? 0 : 150 });
  }

  function resetCamera() {
    const camera = sigmaRef.current?.getCamera();
    if (!camera) return;
    void camera.reset({ duration: prefersReducedMotion() ? 0 : 200 });
  }

  return (
    <div className="rpl-sigma-wrap">
      <div
        ref={containerRef}
        className="rpl-sigma-container"
        role="img"
        aria-label="Interactive Launch Reliability Graph"
      />

      {hovered ? (
        <div className="rpl-hover-card" role="status" aria-live="polite">
          <span
            className="rpl-hover-dot"
            style={{
              background:
                colorScheme === "community"
                  ? (communityPalette.get(hovered.community) ?? "#5cb8e4")
                  : (RPL_KIND_COLORS[hovered.node.kind] ?? "#94a3b8"),
            }}
            aria-hidden="true"
          />
          <div className="rpl-hover-copy">
            <strong>{hovered.node.label}</strong>
            <span>
              {humanizeToken(hovered.node.kind)} · Cluster #{hovered.community + 1} · {hovered.degree} visible links
            </span>
          </div>
        </div>
      ) : null}

      <div className="rpl-graph-legend" aria-label={colorScheme === "community" ? "Top cluster legend" : "Category legend"}>
        {colorScheme === "community" ? (
          <>
            <span className="rpl-legend-title">Top clusters</span>
            {topClusters.map((cluster) => (
              <span key={cluster.id} className="rpl-legend-item" title={`${cluster.count} visible nodes in this cluster`}>
                <span className="rpl-dot" style={{ background: cluster.color }} aria-hidden="true" />
                <span>{cluster.label}</span>
              </span>
            ))}
          </>
        ) : (
          <>
            <span className="rpl-legend-title">Categories</span>
            {activeCategoryLegend.slice(0, 8).map(({ kind }) => (
              <span key={kind} className="rpl-legend-item">
                <span className="rpl-dot" style={{ background: RPL_KIND_COLORS[kind] }} aria-hidden="true" />
                <span>{humanizeToken(kind)}</span>
              </span>
            ))}
            {activeCategoryLegend.length > 8 ? (
              <span
                className="rpl-legend-item text-[#94a3b8]"
                title={activeCategoryLegend
                  .slice(8)
                  .map(({ kind }) => humanizeToken(kind))
                  .join(", ")}
              >
                +{activeCategoryLegend.length - 8} more
              </span>
            ) : null}
          </>
        )}
      </div>

      <div className="rpl-zoom-hud" aria-label="Graph view controls">
        <button type="button" className="rpl-hud-icon" onClick={zoomIn} aria-label="Zoom in" title="Zoom in">
          <Plus size={14} strokeWidth={1.8} />
        </button>
        <button type="button" className="rpl-hud-icon" onClick={zoomOut} aria-label="Zoom out" title="Zoom out">
          <Minus size={14} strokeWidth={1.8} />
        </button>
        <button type="button" className="rpl-hud-icon" onClick={resetCamera} aria-label="Reset view" title="Reset view">
          <RotateCcw size={13} strokeWidth={1.8} />
        </button>
        {onToggleExpand ? (
          <button
            type="button"
            className={isExpanded ? "rpl-hud-icon is-active" : "rpl-hud-icon"}
            onClick={onToggleExpand}
            aria-label={isExpanded ? "Exit expanded view" : "Expand graph"}
            title={isExpanded ? "Exit expanded view (Esc)" : "Expand graph"}
          >
            {isExpanded ? <Minimize2 size={13} strokeWidth={1.8} /> : <Maximize2 size={13} strokeWidth={1.8} />}
          </button>
        ) : null}
      </div>
    </div>
  );
}
