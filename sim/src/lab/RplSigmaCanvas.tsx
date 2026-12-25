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

export const TOP_RENDER_LIMIT = 1200;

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
  injectedIds,
  showAllNodes,
  colorScheme,
  layoutMode,
  allowedKinds,
  totalKindCount,
  pathNodeIds,
  onSelect,
  onClearSelection,
  onStatsChange,
}: {
  rplGraph: RplGraph;
  selectedId: string | null;
  flyToId: { id: string; seq: number } | null;
  injectedIds: string[];
  showAllNodes: boolean;
  colorScheme: RplColorScheme;
  layoutMode: RplLayoutMode;
  allowedKinds: Set<RplNodeKind>;
  totalKindCount: number;
  pathNodeIds: string[];
  onSelect: (id: string) => void;
  onClearSelection: () => void;
  onStatsChange?: (stats: { renderedNodes: number; renderedEdges: number; communityCount: number }) => void;
}) {
  const containerRef = useRef<HTMLDivElement>(null);
  const sigmaRef = useRef<Sigma | null>(null);
  const prevLayoutRef = useRef<RplLayoutMode>(layoutMode);

  const [hovered, setHovered] = useState<{ node: RplNode; degree: number; community: number } | null>(null);
  const hoveredIdRef = useRef<string | null>(null);
  const selectedIdRef = useRef<string | null>(selectedId);
  const colorSchemeRef = useRef<RplColorScheme>(colorScheme);
  const activeNeighborsRef = useRef<Set<string>>(new Set());
  const allowedKindsRef = useRef<Set<RplNodeKind>>(allowedKinds);
  const filterActiveRef = useRef<boolean>(allowedKinds.size < totalKindCount);
  const pathSetRef = useRef<Set<string>>(new Set(pathNodeIds));
  const pathEdgesRef = useRef<Set<string>>(new Set());

  selectedIdRef.current = selectedId;
  colorSchemeRef.current = colorScheme;
  allowedKindsRef.current = allowedKinds;
  filterActiveRef.current = allowedKinds.size < totalKindCount;

  // Build adjacency index once per rplGraph for instant on-demand node + top-interconnection injection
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

  // Build base Graphology instance with ONLY top ~600 highest-degree + core nodes (or all if showAllNodes)
  const { graphology, communityPalette, communityCount } = useMemo(() => {
    const g = new Graph({ multi: false, allowSelfLoops: false, type: "undirected" });
    const hasPrecomputed =
      rplGraph.nodes.length > 0 &&
      typeof rplGraph.nodes[0].gx === "number" &&
      typeof rplGraph.nodes[0].cx === "number" &&
      typeof rplGraph.nodes[0].community === "number";

    const rng = d3.randomLcg(0.1337);

    // Select top connected nodes + curated engineering core (exact Tesla-ART subset strategy)
    let chosenNodes: RplNode[];
    if (showAllNodes || rplGraph.nodes.length <= TOP_RENDER_LIMIT) {
      chosenNodes = rplGraph.nodes;
    } else {
      const selected = new Set<string>(rplGraph.coreNodeIds ?? []);
      const ranked = [...rplGraph.nodes].sort(
        (a, b) => (b.degree ?? 0) - (a.degree ?? 0) || (b.betweenness ?? 0) - (a.betweenness ?? 0),
      );
      for (const node of ranked) {
        if (selected.size >= TOP_RENDER_LIMIT) break;
        selected.add(node.id);
      }
      chosenNodes = rplGraph.nodes.filter((node) => selected.has(node.id));
    }

    const total = Math.max(1, chosenNodes.length);
    const commIds: number[] = [];
    if (hasPrecomputed) {
      for (const node of rplGraph.nodes) {
        if (typeof node.community === "number") commIds.push(node.community);
      }
    }

    chosenNodes.forEach((node, idx) => {
      const deg = node.degree ?? fullAdj.get(node.id)?.length ?? 0;
      const size = Math.min(11.5, Math.max(3.0, 2.8 + Math.pow(deg, 0.38) * 1.1));
      const angle = (idx / total) * Math.PI * 2;
      const radius = 10 + Math.sqrt(idx + 1) * 2.2 + (rng() - 0.5) * 4;
      const gx = hasPrecomputed ? (node.gx as number) : Math.cos(angle) * radius;
      const gy = hasPrecomputed ? (node.gy as number) : Math.sin(angle) * radius;
      const cx = hasPrecomputed ? (node.cx as number) : Math.cos(angle) * 120;
      const cy = hasPrecomputed ? (node.cy as number) : Math.sin(angle) * 120;
      const cid = hasPrecomputed ? (node.community as number) : 0;

      g.addNode(node.id, {
        label: node.label,
        kind: node.kind,
        degree: deg,
        size,
        x: gx * 1.6,
        y: gy,
        gx: gx * 1.6,
        gy,
        cx,
        cy,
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
          size: 0.75,
          color: "rgba(148, 163, 184, 0.18)",
        });
      }
    }

    // Airy ForceAtlas2 constellation across the wide 16:9 viewport (no adjustSizes NaN risk!)
    if (!showAllNodes && g.order <= TOP_RENDER_LIMIT + 50) {
      const subsetSettings = forceAtlas2.inferSettings(g);
      forceAtlas2.assign(g, {
        iterations: 50,
        settings: {
          ...subsetSettings,
          barnesHutOptimize: true,
          barnesHutTheta: 0.65,
          adjustSizes: false,
          gravity: 0.7,
          scalingRatio: 6.5,
          strongGravityMode: false,
        },
      });
      const orderedCircle = g.nodes().sort((a, b) => {
        const ca = (g.getNodeAttribute(a, "community") as number) ?? 0;
        const cb = (g.getNodeAttribute(b, "community") as number) ?? 0;
        if (ca !== cb) return ca - cb;
        return ((g.getNodeAttribute(b, "degree") as number) ?? 0) - ((g.getNodeAttribute(a, "degree") as number) ?? 0);
      });
      const cRad = Math.max(70, Math.sqrt(orderedCircle.length) * 10);
      orderedCircle.forEach((id, idx) => {
        const theta = (idx / Math.max(1, orderedCircle.length)) * Math.PI * 2 - Math.PI / 2;
        g.setNodeAttribute(id, "cx", Math.cos(theta) * cRad);
        g.setNodeAttribute(id, "cy", Math.sin(theta) * cRad);
      });
      // Center on median & softly clamp drifted disconnected outliers so the constellation fills 100% of the canvas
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
      const p92 = Math.max(10, radii[Math.floor(radii.length * 0.92)] ?? 100);
      const maxR = p92 * 1.18;
      g.forEachNode((id, attrs) => {
        const dx = (Number.isFinite(attrs.x) ? (attrs.x as number) : medX) - medX;
        const dy = (Number.isFinite(attrs.y) ? (attrs.y as number) : medY) - medY;
        const r = Math.hypot(dx, dy);
        let nx = dx;
        let ny = dy;
        if (r > maxR && r > 0) {
          const targetR = p92 * (1.02 + 0.14 * rng());
          nx = (dx / r) * targetR;
          ny = (dy / r) * targetR;
        }
        const sx = nx * 1.45;
        g.setNodeAttribute(id, "x", sx);
        g.setNodeAttribute(id, "y", ny);
        g.setNodeAttribute(id, "gx", sx);
        g.setNodeAttribute(id, "gy", ny);
      });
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
  }, [rplGraph, showAllNodes, fullAdj]);

  // Real-time incremental injection: add searched/selected undisplayed nodes + their top 25 interconnections!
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
    const xKey = prevLayoutRef.current === "galaxy" ? "gx" : "cx";
    const yKey = prevLayoutRef.current === "galaxy" ? "gy" : "cy";
    const colorKey = colorSchemeRef.current === "community" ? "communityColor" : "domainColor";

    function ensureNode(nodeId: string) {
      if (graphology.hasNode(nodeId)) return;
      const node = rplGraph.nodeById.get(nodeId);
      if (!node) return;
      const deg = node.degree ?? fullAdj.get(node.id)?.length ?? 0;
      const size = Math.min(13, Math.max(3.2, 2.8 + Math.pow(deg, 0.4) * 1.15));
      const cid = node.community ?? 0;
      const communityColor = communityPalette.get(cid) ?? "#5cb8e4";
      const domainColor = RPL_KIND_COLORS[node.kind] ?? "#94a3b8";
      const gx = typeof node.gx === "number" ? node.gx : 0;
      const gy = typeof node.gy === "number" ? node.gy : 0;
      const cx = typeof node.cx === "number" ? node.cx : 0;
      const cy = typeof node.cy === "number" ? node.cy : 0;

      graphology.addNode(node.id, {
        label: node.label,
        kind: node.kind,
        degree: deg,
        size,
        x: xKey === "gx" ? gx : cx,
        y: yKey === "gy" ? gy : cy,
        gx,
        gy,
        cx,
        cy,
        community: cid,
        domainColor,
        communityColor,
        color: colorKey === "communityColor" ? communityColor : domainColor,
        labelFont: "Barlow, sans-serif",
        labelSize: 11.5,
        labelColor: "#e2e8f0",
      });
      addedAny = true;
    }

    for (const targetId of injectedIds) {
      ensureNode(targetId);
      const neighbors = (fullAdj.get(targetId) ?? [])
        .slice()
        .sort(
          (a, b) =>
            (rplGraph.nodeById.get(b.otherId)?.degree ?? 0) -
            (rplGraph.nodeById.get(a.otherId)?.degree ?? 0),
        )
        .slice(0, 25);

      for (const nb of neighbors) {
        ensureNode(nb.otherId);
        if (graphology.hasNode(targetId) && graphology.hasNode(nb.otherId) && !graphology.hasEdge(targetId, nb.otherId)) {
          graphology.addEdge(targetId, nb.otherId, {
            kind: nb.kind,
            size: 0.65,
            color: "rgba(92, 184, 228, 0.25)",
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

  // Apply Galaxy / Circle coordinates directly from precomputed attributes (< 3ms!)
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
        void sigmaRef.current.getCamera().reset({ duration: 200 });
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
        hideEdgesOnMove: graphology.size > 6000,
        hideLabelsOnMove: graphology.size > 6000,
        renderLabels: true,
        renderEdgeLabels: false,
        enableNodeDrag: false,
        itemSizesReference: "screen",
        labelDensity: 0.08,
        labelGridCellSize: 90,
        labelRenderedSizeThreshold: 6.5,
        minCameraRatio: 0.04,
        maxCameraRatio: 4,
        stagePadding: 22,
        antialiasNodes: true,
        antialiasEdges: graphology.size <= 6000,
      },
      nodeReducer: (node, data) => {
        const filterOn = filterActiveRef.current;
        const pathSet = pathSetRef.current;
        const activeId = hoveredIdRef.current ?? selectedIdRef.current;

        const res: Partial<NodeDisplayData> = {
          ...data,
          labelColor: "#e2e8f0",
          labelFont: "Barlow, sans-serif",
          labelSize: 11.5,
          labelBackgroundColor: "rgba(8, 10, 14, 0.76)",
          labelBackgroundPadding: 3,
        };

        if (!filterOn && !activeId && pathSet.size === 0) {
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
            res.labelVisibility = activeNeighborsRef.current.size <= 8 ? "visible" : "auto";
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
            res.color = "rgba(92, 184, 228, 0.82)";
            res.size = 1.5;
            res.opacity = 1;
            res.zIndex = 2;
          } else {
            res.color = "rgba(148, 163, 184, 0.045)";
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
          degree: meta.degree ?? graphology.degree(node),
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
  }, [selectedId, allowedKinds, pathNodeIds, injectedIds]);

  // Smooth camera pan ONLY when explicitly requested (search hit / Risk Hub click)
  useEffect(() => {
    if (!flyToId) return;
    const renderer = sigmaRef.current;
    if (!renderer || !graphology.hasNode(flyToId.id)) return;
    const pos = renderer.getNodeDisplayData(flyToId.id);
    if (!pos) return;
    void renderer.getCamera().animate({ x: pos.x, y: pos.y, ratio: 0.28 }, { duration: 280 });
  }, [flyToId, graphology, injectedIds]);

  function zoomIn() {
    const camera = sigmaRef.current?.getCamera();
    if (!camera) return;
    void camera.zoomIn({ factor: 1.4, duration: 150 });
  }

  function zoomOut() {
    const camera = sigmaRef.current?.getCamera();
    if (!camera) return;
    void camera.zoomOut({ factor: 1.4, duration: 150 });
  }

  function resetCamera() {
    const camera = sigmaRef.current?.getCamera();
    if (!camera) return;
    void camera.reset({ duration: 200 });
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
