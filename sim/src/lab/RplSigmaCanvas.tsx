import { useEffect, useMemo, useRef, useState } from "react";
import * as d3 from "d3";
import Graph from "graphology";
import louvain from "graphology-communities-louvain";
import { circular } from "graphology-layout";
import forceAtlas2 from "graphology-layout-forceatlas2";
import Sigma from "sigma";
import type { EdgeDisplayData, NodeDisplayData } from "sigma/types";
import { Maximize2, Minus, Plus } from "lucide-react";
import type { RplGraph, RplNode, RplNodeKind } from "./rplGraph";
import { humanizeToken } from "./ui";

export const RPL_KIND_COLORS: Record<RplNodeKind, string> = {
  subsystem: "#5cb8e4",
  fault_event: "#f87171",
  material: "#e2a43a",
  mishap: "#fb923c",
  standard: "#a78bfa",
  program: "#34d399",
  scene: "#7dd3fc",
  launch: "#64748b",
  vehicle: "#38bdf8",
  family: "#2dd4bf",
  flight: "#60a5fa",
  booster: "#22d3ee",
  qual_factor: "#c084fc",
  organization: "#94a3b8",
  site: "#a3e635",
  citation: "#475569",
  gap_fill: "#eab308",
  failure_event: "#f472b6",
  failure_mode: "#fb7185",
  failure_class: "#fda4af",
  regime: "#818cf8",
  state: "#64748b",
};

export type RplColorScheme = "community" | "domain";
export type RplLayoutMode = "galaxy" | "circle";

type CachedCoords = Record<string, [number, number]>;

function cacheKey(graph: RplGraph, layout: RplLayoutMode): string {
  return `icarus:rpl-layout:v1:${layout}:${graph.nodes.length}:${graph.edges.length}`;
}

function readCachedLayout(key: string): CachedCoords | null {
  try {
    const raw = window.localStorage.getItem(key);
    if (!raw) return null;
    const parsed = JSON.parse(raw) as unknown;
    if (!parsed || typeof parsed !== "object") return null;
    return parsed as CachedCoords;
  } catch {
    return null;
  }
}

function writeCachedLayout(key: string, coords: CachedCoords): void {
  try {
    window.localStorage.setItem(key, JSON.stringify(coords));
  } catch {
    // Ignore storage quota errors cleanly
  }
}

function makeCommunityPalette(communityIds: number[]): Map<number, string> {
  const rng = d3.randomLcg(0.4219);
  const map = new Map<number, string>();
  const sorted = [...new Set(communityIds)].sort((a, b) => a - b);
  const goldenAngle = 137.508;
  sorted.forEach((cid, idx) => {
    const hue = (idx * goldenAngle + rng() * 14) % 360;
    const sat = 0.62 + rng() * 0.2;
    const light = 0.56 + rng() * 0.14;
    map.set(cid, d3.hsl(hue, sat, light).formatHex());
  });
  return map;
}

function edgeKey(a: string, b: string): string {
  return a < b ? `${a}|${b}` : `${b}|${a}`;
}

export function RplSigmaCanvas({
  rplGraph,
  selectedId,
  flyToId,
  colorScheme,
  layoutMode,
  allowedKinds,
  pathNodeIds,
  onSelect,
  onClearSelection,
  onCommunityCount,
}: {
  rplGraph: RplGraph;
  selectedId: string | null;
  flyToId: { id: string; seq: number } | null;
  colorScheme: RplColorScheme;
  layoutMode: RplLayoutMode;
  allowedKinds: Set<RplNodeKind>;
  pathNodeIds: string[];
  onSelect: (id: string) => void;
  onClearSelection: () => void;
  onCommunityCount?: (count: number) => void;
}) {
  const containerRef = useRef<HTMLDivElement>(null);
  const sigmaRef = useRef<Sigma | null>(null);
  const graphRef = useRef<Graph | null>(null);

  const [hovered, setHovered] = useState<{ node: RplNode; degree: number; community: number } | null>(null);
  const hoveredIdRef = useRef<string | null>(null);
  const selectedIdRef = useRef<string | null>(selectedId);
  const colorSchemeRef = useRef<RplColorScheme>(colorScheme);
  const allowedKindsRef = useRef<Set<RplNodeKind>>(allowedKinds);
  const pathSetRef = useRef<Set<string>>(new Set(pathNodeIds));
  const pathEdgesRef = useRef<Set<string>>(new Set());

  selectedIdRef.current = selectedId;
  colorSchemeRef.current = colorScheme;
  allowedKindsRef.current = allowedKinds;

  const { graphology, communityPalette, communityCount } = useMemo(() => {
    const g = new Graph({ multi: false, allowSelfLoops: false, type: "undirected" });
    const rng = d3.randomLcg(0.1337);
    const total = Math.max(1, rplGraph.nodes.length);

    const degreeMap = new Map<string, number>();
    for (const edge of rplGraph.edges) {
      degreeMap.set(edge.from, (degreeMap.get(edge.from) ?? 0) + 1);
      degreeMap.set(edge.to, (degreeMap.get(edge.to) ?? 0) + 1);
    }

    rplGraph.nodes.forEach((node, idx) => {
      const deg = degreeMap.get(node.id) ?? 0;
      const angle = (idx / total) * Math.PI * 2;
      const radius = 10 + Math.sqrt(idx + 1) * 2.2 + (rng() - 0.5) * 4;
      const size = Math.min(12, Math.max(2.2, 2.0 + Math.pow(deg, 0.42) * 1.15));
      g.addNode(node.id, {
        label: node.label,
        kind: node.kind,
        degree: deg,
        size,
        x: Math.cos(angle) * radius,
        y: Math.sin(angle) * radius,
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
          size: 0.45,
          color: "rgba(148, 163, 184, 0.055)",
        });
      }
    }

    const communities = louvain(g, { rng });
    const commIds: number[] = [];
    for (const [nodeId, cid] of Object.entries(communities)) {
      g.setNodeAttribute(nodeId, "community", cid);
      commIds.push(cid);
    }
    const palette = makeCommunityPalette(commIds);
    g.forEachNode((nodeId, attrs) => {
      const cid = (attrs.community as number) ?? 0;
      g.setNodeAttribute(nodeId, "communityColor", palette.get(cid) ?? "#5cb8e4");
    });

    return { graphology: g, communityPalette: palette, communityCount: palette.size };
  }, [rplGraph]);

  useEffect(() => {
    onCommunityCount?.(communityCount);
  }, [communityCount, onCommunityCount]);

  // Apply Galaxy (ForceAtlas2) or Circle layout with localStorage caching
  useEffect(() => {
    const g = graphology;
    const key = cacheKey(rplGraph, layoutMode);
    const cached = readCachedLayout(key);

    if (cached) {
      let matched = 0;
      g.forEachNode((id) => {
        const pt = cached[id];
        if (pt && Number.isFinite(pt[0]) && Number.isFinite(pt[1])) {
          g.setNodeAttribute(id, "x", pt[0]);
          g.setNodeAttribute(id, "y", pt[1]);
          matched++;
        }
      });
      if (matched >= g.order * 0.95) {
        sigmaRef.current?.refresh();
        void sigmaRef.current?.getCamera().reset({ duration: 240 });
        return;
      }
    }

    if (layoutMode === "circle") {
      // Sort nodes by community so circular arcs form clean clusters
      const ordered = g.nodes().sort((a, b) => {
        const ca = (g.getNodeAttribute(a, "community") as number) ?? 0;
        const cb = (g.getNodeAttribute(b, "community") as number) ?? 0;
        if (ca !== cb) return ca - cb;
        return ((g.getNodeAttribute(b, "degree") as number) ?? 0) - ((g.getNodeAttribute(a, "degree") as number) ?? 0);
      });
      const radius = Math.max(80, Math.sqrt(ordered.length) * 14);
      ordered.forEach((id, idx) => {
        const theta = (idx / Math.max(1, ordered.length)) * Math.PI * 2 - Math.PI / 2;
        g.setNodeAttribute(id, "x", Math.cos(theta) * radius);
        g.setNodeAttribute(id, "y", Math.sin(theta) * radius);
      });
      if (ordered.length === 0) circular.assign(g);
    } else {
      const settings = forceAtlas2.inferSettings(g);
      forceAtlas2.assign(g, {
        iterations: g.order > 1000 ? 75 : 140,
        settings: {
          ...settings,
          barnesHutOptimize: g.order > 400,
          barnesHutTheta: 0.65,
          gravity: g.order > 1000 ? 0.9 : 1.2,
          scalingRatio: g.order > 1000 ? 12 : 4,
          strongGravityMode: false,
        },
      });
    }

    const toSave: CachedCoords = {};
    g.forEachNode((id, attrs) => {
      toSave[id] = [Number((attrs.x as number).toFixed(2)), Number((attrs.y as number).toFixed(2))];
    });
    writeCachedLayout(key, toSave);
    sigmaRef.current?.refresh();
    void sigmaRef.current?.getCamera().reset({ duration: 240 });
  }, [graphology, rplGraph, layoutMode]);

  // Mount Sigma WebGL renderer once per graphology instance
  useEffect(() => {
    const container = containerRef.current;
    if (!container) return;

    graphRef.current = graphology;

    const renderer = new Sigma(graphology, container, {
      settings: {
        allowInvalidContainer: true,
        renderLabels: true,
        renderEdgeLabels: false,
        enableNodeDrag: true,
        labelDensity: 0.08,
        labelGridCellSize: 75,
        labelRenderedSizeThreshold: 6.5,
        minCameraRatio: 0.04,
        maxCameraRatio: 4,
        stagePadding: 28,
        antialiasNodes: true,
        antialiasEdges: true,
      },
      nodeReducer: (node, data) => {
        const res: Partial<NodeDisplayData> = {
          ...data,
          labelFont: "Barlow, sans-serif",
          labelSize: 11.5,
          labelColor: "#e2e8f0",
          backdropColor: "rgba(14, 18, 26, 0.94)",
          backdropBorderColor: "rgba(245, 245, 245, 0.24)",
          backdropBorderWidth: 1,
          backdropCornerRadius: 6,
        };
        const attrs = graphology.getNodeAttributes(node);
        const kind = attrs.kind as RplNodeKind;
        const baseColor =
          colorSchemeRef.current === "community"
            ? (attrs.communityColor as string)
            : (attrs.domainColor as string);
        res.color = baseColor;
        res.opacity = 1;

        if (!allowedKindsRef.current.has(kind)) {
          res.visibility = "hidden";
          return res;
        }

        const pathSet = pathSetRef.current;
        const activeId = hoveredIdRef.current ?? selectedIdRef.current;

        if (pathSet.size > 0) {
          if (pathSet.has(node)) {
            res.color = "#e2a43a";
            res.size = Math.max(7.5, (data.size as number) * 1.35);
            res.zIndex = 3;
            res.labelVisibility = "visible";
            res.backdropVisibility = "visible";
            return res;
          }
          if (!activeId) {
            res.color = "#1a202c";
            res.opacity = 0.26;
            res.zIndex = 0;
            return res;
          }
        }

        if (activeId && graphology.hasNode(activeId)) {
          if (node === activeId) {
            res.highlighted = true;
            res.size = Math.max(8, (data.size as number) * 1.35);
            res.zIndex = 3;
            res.labelVisibility = "visible";
            res.backdropVisibility = "visible";
            res.backdropBorderColor = "rgba(92, 184, 228, 0.55)";
          } else if (graphology.areNeighbors(activeId, node)) {
            res.zIndex = 2;
            res.labelVisibility = graphology.degree(activeId) <= 6 ? "visible" : "auto";
          } else {
            res.color = "#1a202c";
            res.opacity = 0.2;
            res.labelVisibility = "hidden";
            res.zIndex = 0;
          }
        }
        return res;
      },
      edgeReducer: (edge, data) => {
        const res: Partial<EdgeDisplayData> = { ...data };
        const [source, target] = graphology.extremities(edge);
        const sk = graphology.getNodeAttribute(source, "kind") as RplNodeKind;
        const tk = graphology.getNodeAttribute(target, "kind") as RplNodeKind;
        if (!allowedKindsRef.current.has(sk) || !allowedKindsRef.current.has(tk)) {
          res.visibility = "hidden";
          return res;
        }

        const pathEdges = pathEdgesRef.current;
        if (pathEdges.size > 0 && pathEdges.has(edgeKey(source, target))) {
          res.color = "#e2a43a";
          res.size = 2.6;
          res.opacity = 1;
          res.zIndex = 3;
          return res;
        }

        const activeId = hoveredIdRef.current ?? selectedIdRef.current;
        if (activeId) {
          if (source === activeId || target === activeId) {
            res.color = "rgba(92, 184, 228, 0.78)";
            res.size = 1.4;
            res.opacity = 1;
            res.zIndex = 2;
          } else {
            res.color = "rgba(148, 163, 184, 0.05)";
            res.size = 0.4;
            res.opacity = 0.14;
            res.zIndex = 0;
          }
        }
        return res;
      },
    });

    sigmaRef.current = renderer;

    renderer.on("enterNode", ({ node }) => {
      hoveredIdRef.current = node;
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
      setHovered(null);
      container.style.cursor = "grab";
      renderer.refresh({ skipIndexation: true });
    });

    renderer.on("clickNode", ({ node }) => {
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

  // Refresh WebGL shaders/reducers when selection, colorScheme, filters, or path change
  useEffect(() => {
    const pSet = new Set(pathNodeIds);
    const pEdges = new Set<string>();
    for (let i = 0; i < pathNodeIds.length - 1; i++) {
      pEdges.add(edgeKey(pathNodeIds[i], pathNodeIds[i + 1]));
    }
    pathSetRef.current = pSet;
    pathEdgesRef.current = pEdges;
    sigmaRef.current?.refresh({ skipIndexation: true });
  }, [selectedId, colorScheme, allowedKinds, pathNodeIds]);

  // Smooth camera pan ONLY when explicitly requested (search hit / Risk Hub click)
  useEffect(() => {
    if (!flyToId) return;
    const renderer = sigmaRef.current;
    if (!renderer || !graphology.hasNode(flyToId.id)) return;
    const pos = renderer.getNodeDisplayData(flyToId.id);
    if (!pos) return;
    renderer.getCamera().animate({ x: pos.x, y: pos.y, ratio: 0.22 }, { duration: 360 });
  }, [flyToId, graphology]);

  function zoomIn() {
    const camera = sigmaRef.current?.getCamera();
    if (!camera) return;
    void camera.zoomIn({ factor: 1.4, duration: 180 });
  }

  function zoomOut() {
    const camera = sigmaRef.current?.getCamera();
    if (!camera) return;
    void camera.zoomOut({ factor: 1.4, duration: 180 });
  }

  function resetCamera() {
    const camera = sigmaRef.current?.getCamera();
    if (!camera) return;
    void camera.reset({ duration: 240 });
  }

  return (
    <div className="rpl-sigma-wrap">
      <div
        ref={containerRef}
        className="rpl-sigma-container"
        role="img"
        aria-label="Interactive WebGL Reliability Physics Library graph"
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
              {humanizeToken(hovered.node.kind)} · Cluster #{hovered.community + 1} · {hovered.degree} links
            </span>
          </div>
        </div>
      ) : null}

      <div className="rpl-zoom-hud" aria-label="Graph camera controls">
        <button type="button" className="rpl-hud-icon" onClick={zoomIn} aria-label="Zoom in">
          <Plus size={14} strokeWidth={1.8} />
        </button>
        <button type="button" className="rpl-hud-icon" onClick={zoomOut} aria-label="Zoom out">
          <Minus size={14} strokeWidth={1.8} />
        </button>
        <button type="button" className="rpl-hud-icon" onClick={resetCamera} aria-label="Reset camera">
          <Maximize2 size={13} strokeWidth={1.8} />
        </button>
      </div>
    </div>
  );
}
