import { useEffect, useMemo, useRef, useState } from "react";
import * as d3 from "d3";
import Graph from "graphology";
import louvain from "graphology-communities-louvain";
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

function makeCommunityPalette(communityIds: number[]): Map<number, string> {
  const rng = d3.randomLcg(0.4219);
  const map = new Map<number, string>();
  const sorted = [...new Set(communityIds)].sort((a, b) => a - b);
  const goldenAngle = 137.508;
  sorted.forEach((cid, idx) => {
    const hue = (idx * goldenAngle + rng() * 14) % 360;
    const sat = 0.64 + rng() * 0.2;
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
  totalKindCount,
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
  totalKindCount: number;
  pathNodeIds: string[];
  onSelect: (id: string) => void;
  onClearSelection: () => void;
  onCommunityCount?: (count: number) => void;
}) {
  const containerRef = useRef<HTMLDivElement>(null);
  const sigmaRef = useRef<Sigma | null>(null);
  const prevLayoutRef = useRef<RplLayoutMode>(layoutMode);

  const [hovered, setHovered] = useState<{ node: RplNode; degree: number; community: number } | null>(null);
  const hoveredIdRef = useRef<string | null>(null);
  const selectedIdRef = useRef<string | null>(selectedId);
  const activeNeighborsRef = useRef<Set<string>>(new Set());
  const allowedKindsRef = useRef<Set<RplNodeKind>>(allowedKinds);
  const filterActiveRef = useRef<boolean>(allowedKinds.size < totalKindCount);
  const pathSetRef = useRef<Set<string>>(new Set(pathNodeIds));
  const pathEdgesRef = useRef<Set<string>>(new Set());

  selectedIdRef.current = selectedId;
  allowedKindsRef.current = allowedKinds;
  filterActiveRef.current = allowedKinds.size < totalKindCount;

  // Build Graphology once per rplGraph using precomputed community + galaxy/circle coords (0ms Louvain/FA2!)
  const { graphology, communityPalette, communityCount } = useMemo(() => {
    const g = new Graph({ multi: false, allowSelfLoops: false, type: "undirected" });
    const hasPrecomputed =
      rplGraph.nodes.length > 0 &&
      typeof rplGraph.nodes[0].gx === "number" &&
      typeof rplGraph.nodes[0].cx === "number" &&
      typeof rplGraph.nodes[0].community === "number";

    const rng = d3.randomLcg(0.1337);
    const total = Math.max(1, rplGraph.nodes.length);

    let degreeMap: Map<string, number> | null = null;
    if (!hasPrecomputed) {
      degreeMap = new Map<string, number>();
      for (const edge of rplGraph.edges) {
        degreeMap.set(edge.from, (degreeMap.get(edge.from) ?? 0) + 1);
        degreeMap.set(edge.to, (degreeMap.get(edge.to) ?? 0) + 1);
      }
    }

    const commIds: number[] = [];
    rplGraph.nodes.forEach((node, idx) => {
      const deg = node.degree ?? degreeMap?.get(node.id) ?? 0;
      const size = Math.min(12, Math.max(2.2, 2.0 + Math.pow(deg, 0.42) * 1.15));
      const angle = (idx / total) * Math.PI * 2;
      const radius = 10 + Math.sqrt(idx + 1) * 2.2 + (rng() - 0.5) * 4;
      const gx = hasPrecomputed ? (node.gx as number) : Math.cos(angle) * radius;
      const gy = hasPrecomputed ? (node.gy as number) : Math.sin(angle) * radius;
      const cx = hasPrecomputed ? (node.cx as number) : Math.cos(angle) * 120;
      const cy = hasPrecomputed ? (node.cy as number) : Math.sin(angle) * 120;
      const cid = hasPrecomputed ? (node.community as number) : 0;
      if (hasPrecomputed) commIds.push(cid);

      g.addNode(node.id, {
        label: node.label,
        kind: node.kind,
        degree: deg,
        size,
        x: gx,
        y: gy,
        gx,
        gy,
        cx,
        cy,
        community: cid,
        domainColor: RPL_KIND_COLORS[node.kind] ?? "#94a3b8",
        color: RPL_KIND_COLORS[node.kind] ?? "#94a3b8",
        labelFont: "Barlow, sans-serif",
        labelSize: 11.5,
        labelColor: "#e2e8f0",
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

    if (!hasPrecomputed) {
      const communities = louvain(g, { rng });
      for (const [nodeId, cid] of Object.entries(communities)) {
        g.setNodeAttribute(nodeId, "community", cid);
        commIds.push(cid);
      }
      const settings = forceAtlas2.inferSettings(g);
      forceAtlas2.assign(g, { iterations: 120, settings: { ...settings, gravity: 1.1 } });
      g.forEachNode((id, attrs) => {
        g.setNodeAttribute(id, "gx", attrs.x);
        g.setNodeAttribute(id, "gy", attrs.y);
      });
    }

    const palette = makeCommunityPalette(commIds);
    g.forEachNode((nodeId, attrs) => {
      const cid = (attrs.community as number) ?? 0;
      const cColor = palette.get(cid) ?? "#5cb8e4";
      g.setNodeAttribute(nodeId, "communityColor", cColor);
      g.setNodeAttribute(nodeId, "color", cColor);
    });

    return { graphology: g, communityPalette: palette, communityCount: palette.size };
  }, [rplGraph]);

  useEffect(() => {
    onCommunityCount?.(communityCount);
  }, [communityCount, onCommunityCount]);

  // Apply color scheme directly onto Graphology node attributes (< 5ms, zero camera reset!)
  useEffect(() => {
    const key = colorScheme === "community" ? "communityColor" : "domainColor";
    graphology.forEachNode((id, attrs) => {
      graphology.setNodeAttribute(id, "color", attrs[key]);
    });
    sigmaRef.current?.refresh({ skipIndexation: true });
  }, [graphology, colorScheme]);

  // Apply Galaxy / Circle coordinates directly from precomputed attributes (< 8ms!)
  useEffect(() => {
    const xKey = layoutMode === "galaxy" ? "gx" : "cx";
    const yKey = layoutMode === "galaxy" ? "gy" : "cy";
    graphology.forEachNode((id, attrs) => {
      graphology.setNodeAttribute(id, "x", attrs[xKey]);
      graphology.setNodeAttribute(id, "y", attrs[yKey]);
    });
    const layoutChanged = prevLayoutRef.current !== layoutMode;
    prevLayoutRef.current = layoutMode;
    if (sigmaRef.current) {
      sigmaRef.current.refresh();
      if (layoutChanged) {
        void sigmaRef.current.getCamera().reset({ duration: 220 });
      }
    }
  }, [graphology, layoutMode]);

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
      settings: {
        allowInvalidContainer: true,
        hideEdgesOnMove: true,
        hideLabelsOnMove: true,
        renderLabels: true,
        renderEdgeLabels: false,
        enableNodeDrag: false,
        labelDensity: 0.06,
        labelGridCellSize: 80,
        labelRenderedSizeThreshold: 7,
        minCameraRatio: 0.04,
        maxCameraRatio: 4,
        stagePadding: 28,
        antialiasNodes: true,
        antialiasEdges: false,
      },
      nodeReducer: (node, data) => {
        const filterOn = filterActiveRef.current;
        const pathSet = pathSetRef.current;
        const activeId = hoveredIdRef.current ?? selectedIdRef.current;

        // O(1) ultra-fast path when idle (no hover, no selection, no path, no filter)
        if (!filterOn && !activeId && pathSet.size === 0) {
          return data;
        }

        const res: Partial<NodeDisplayData> = { ...data };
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
            res.size = Math.max(7.5, (data.size as number) * 1.35);
            res.zIndex = 3;
            res.labelVisibility = "visible";
            res.backdropVisibility = "visible";
            res.backdropColor = "rgba(14, 18, 26, 0.94)";
            res.backdropBorderColor = "rgba(226, 164, 58, 0.55)";
            res.backdropBorderWidth = 1;
            res.backdropCornerRadius = 6;
            return res;
          }
          if (!activeId) {
            res.color = "#1a202c";
            res.opacity = 0.25;
            res.zIndex = 0;
            return res;
          }
        }

        if (activeId) {
          if (node === activeId) {
            res.highlighted = true;
            res.size = Math.max(8, (data.size as number) * 1.35);
            res.zIndex = 3;
            res.labelVisibility = "visible";
            res.backdropVisibility = "visible";
            res.backdropColor = "rgba(14, 18, 26, 0.94)";
            res.backdropBorderColor = "rgba(92, 184, 228, 0.55)";
            res.backdropBorderWidth = 1;
            res.backdropCornerRadius = 6;
          } else if (activeNeighborsRef.current.has(node)) {
            res.zIndex = 2;
            res.labelVisibility = activeNeighborsRef.current.size <= 6 ? "visible" : "auto";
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
        const filterOn = filterActiveRef.current;
        const pathEdges = pathEdgesRef.current;
        const activeId = hoveredIdRef.current ?? selectedIdRef.current;

        // O(1) ultra-fast path when idle
        if (!filterOn && !activeId && pathEdges.size === 0) {
          return data;
        }

        const res: Partial<EdgeDisplayData> = { ...data };
        const [source, target] = graphology.extremities(edge);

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
            res.color = "rgba(92, 184, 228, 0.78)";
            res.size = 1.4;
            res.opacity = 1;
            res.zIndex = 2;
          } else {
            res.color = "rgba(148, 163, 184, 0.04)";
            res.size = 0.35;
            res.opacity = 0.12;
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
      const xKey = prevLayoutRef.current === "galaxy" ? "gx" : "cx";
      const yKey = prevLayoutRef.current === "galaxy" ? "gy" : "cy";
      graphology.setNodeAttribute(draggedNode, xKey, pos.x);
      graphology.setNodeAttribute(draggedNode, yKey, pos.y);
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

  // Refresh WebGL shaders when selection, filters, or path change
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
  }, [selectedId, allowedKinds, pathNodeIds]);

  // Smooth camera pan ONLY when explicitly requested (search hit / Risk Hub click)
  useEffect(() => {
    if (!flyToId) return;
    const renderer = sigmaRef.current;
    if (!renderer || !graphology.hasNode(flyToId.id)) return;
    const pos = renderer.getNodeDisplayData(flyToId.id);
    if (!pos) return;
    void renderer.getCamera().animate({ x: pos.x, y: pos.y, ratio: 0.22 }, { duration: 320 });
  }, [flyToId, graphology]);

  function zoomIn() {
    const camera = sigmaRef.current?.getCamera();
    if (!camera) return;
    void camera.zoomIn({ factor: 1.4, duration: 160 });
  }

  function zoomOut() {
    const camera = sigmaRef.current?.getCamera();
    if (!camera) return;
    void camera.zoomOut({ factor: 1.4, duration: 160 });
  }

  function resetCamera() {
    const camera = sigmaRef.current?.getCamera();
    if (!camera) return;
    void camera.reset({ duration: 220 });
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
