import { useCallback, useEffect, useMemo, useRef, useState } from "react";
import { useQuery } from "@tanstack/react-query";
import * as Popover from "@radix-ui/react-popover";
import { ArrowRight, ChevronDown, ChevronRight, Compass, ExternalLink, Filter, Route, Search, X } from "lucide-react";
import { pathForSceneId } from "../catalog";
import {
  graphCounts,
  hydrateRplGraph,
  incidentEdges,
  isRplFullFile,
  kindCounts,
  neighborhood,
  nodeHrefFor,
  rankRiskHubs,
  resolveRplId,
  RPL_FULL_KINDS,
  RPL_GRAPH,
  searchRplNodes,
  shortestPath,
  type RplGraph,
  type RplHub,
  type RplNode,
  type RplNodeKind,
} from "../lab/rplGraph";
import {
  RPL_KIND_COLORS,
  RplSigmaCanvas,
  TOP_RENDER_LIMIT,
  type RplColorScheme,
} from "../lab/RplSigmaCanvas";
import { fetchLabDataset } from "../lab/fetchDataset";
import { Badge, humanizeToken, InfoTip, KpiTile, LabShell, SegmentedControl, useDrawerFocus } from "../lab/ui";
import { LabDataGrid, type LabGridColumn } from "../lab/ui/LabDataGrid";
import type { CustomCellRendererProps } from "ag-grid-react";
import { follow } from "../route";
import type { SceneId } from "../scenes/types";

const PATH_PRESETS = [
  { from: "COPV", to: "Falcon 9 CRS-7", label: "COPV → CRS-7" },
  { from: "Inconel 718", to: "Starship Flight 8", label: "Inconel → Flight 8" },
  { from: "B1067", to: "NASA-STD-5012", label: "B1067 → NASA-STD-5012" },
];

const HUB_FILTERS: Array<{ value: RplNodeKind | "all"; label: string }> = [
  { value: "all", label: "All" },
  { value: "subsystem", label: "Subsystems" },
  { value: "material", label: "Materials" },
  { value: "program", label: "Programs" },
  { value: "site", label: "Launch sites" },
  { value: "fault_event", label: "Fault events" },
  { value: "standard", label: "Standards" },
];

function nodeHref(node: RplNode): string | null {
  if (node.kind === "scene") return pathForSceneId(node.id as SceneId);
  return nodeHrefFor(node);
}

function formatBridgeScore(value: number, maxVal: number): string {
  if (!Number.isFinite(value) || value <= 0 || maxVal <= 0) return "0";
  const scaled = Math.min(100, Math.max(1, Math.round((value / maxVal) * 100)));
  return String(scaled);
}

function formatCount(value: number): string {
  return value.toLocaleString("en-US");
}

type HubTableRow = RplHub & {
  category: string;
  entity: string;
  bridgeScore: number;
  barPct: number;
};

async function fetchFullRpl(): Promise<RplGraph | null> {
  const payload = await fetchLabDataset("rpl_full.json");
  if (!isRplFullFile(payload)) return null;
  return hydrateRplGraph(payload);
}

export function RplGraphExplorerPage() {
  const { data: fullGraph, isLoading: fullLoading } = useQuery({
    queryKey: ["rpl-full-graph"],
    queryFn: fetchFullRpl,
  });

  const graph = fullGraph ?? RPL_GRAPH;

  const [selectedId, setSelectedId] = useState<string | null>(null);
  const [egoDepth, setEgoDepth] = useState<"0" | "1" | "2">("0");
  const [expandedEdgeKinds, setExpandedEdgeKinds] = useState<Record<string, boolean>>({});
  const [showAllInKind, setShowAllInKind] = useState<Record<string, boolean>>({});
  const [flyTo, setFlyTo] = useState<{ id: string; seq: number } | null>(null);
  const [injectedIds, setInjectedIds] = useState<string[]>([]);
  const [showAllNodes, setShowAllNodes] = useState(false);
  const [isExpanded, setIsExpanded] = useState(false);
  const [colorScheme, setColorScheme] = useState<RplColorScheme>("community");
  const [canvasStats, setCanvasStats] = useState({ renderedNodes: 0, renderedEdges: 0, communityCount: 0 });
  const [query, setQuery] = useState("");
  const [kinds, setKinds] = useState<RplNodeKind[]>([...RPL_FULL_KINDS]);
  const [fromQuery, setFromQuery] = useState("COPV");
  const [toQuery, setToQuery] = useState("Falcon 9 CRS-7");
  const [activePathField, setActivePathField] = useState<"from" | "to" | null>(null);
  const [showPath, setShowPath] = useState(false);
  const [hubKind, setHubKind] = useState<RplNodeKind | "all">("all");

  // Escape closes floating inspector drawer or exits expanded view cleanly
  useEffect(() => {
    function onKeyDown(event: KeyboardEvent) {
      if (event.key === "Escape") {
        if (selectedId) {
          setSelectedId(null);
          setEgoDepth("0");
        } else if (isExpanded) {
          setIsExpanded(false);
        }
      }
    }
    window.addEventListener("keydown", onKeyDown);
    return () => window.removeEventListener("keydown", onKeyDown);
  }, [selectedId, isExpanded]);

  const counts = useMemo(() => graphCounts(graph), [graph]);
  const domainMap = useMemo(() => kindCounts(graph), [graph]);
  const domains = useMemo(
    () =>
      RPL_FULL_KINDS.map((kind) => ({ kind, count: domainMap[kind] ?? 0 }))
        .filter((entry) => entry.count > 0)
        .sort((a, b) => b.count - a.count),
    [domainMap],
  );
  const allowedKinds = useMemo(() => new Set(kinds), [kinds]);
  const activeDomainCount = useMemo(
    () => domains.filter((entry) => allowedKinds.has(entry.kind)).length,
    [domains, allowedKinds],
  );

  const hubs = useMemo(() => rankRiskHubs(graph, 12, hubKind), [graph, hubKind]);
  const globalMaxBetweenness = useMemo(() => {
    const top = rankRiskHubs(graph, 1, "all")[0];
    return Math.max(0.0001, top && Number.isFinite(top.betweenness) ? top.betweenness : 1);
  }, [graph]);
  const maxBetweenness = useMemo(
    () => Math.max(0.0001, ...hubs.map((h) => (Number.isFinite(h.betweenness) ? h.betweenness : 0))),
    [hubs],
  );
  const hubRows = useMemo<HubTableRow[]>(
    () =>
      hubs.map((row) => ({
        ...row,
        entity: humanizeToken(row.label),
        category: humanizeToken(row.kind),
        bridgeScore: Number(formatBridgeScore(row.betweenness, globalMaxBetweenness)),
        barPct: Math.min(100, Math.max(4, (row.betweenness / maxBetweenness) * 100)),
      })),
    [hubs, globalMaxBetweenness, maxBetweenness],
  );
  const hubColumns = useMemo<LabGridColumn<HubTableRow>[]>(
    () => [
      {
        headerName: "Entity",
        field: "entity",
        minWidth: 220,
        wrapText: true,
        autoHeight: true,
        cellRenderer: (params: CustomCellRendererProps<HubTableRow>) => {
          const row = params.data;
          if (!row) return "—";
          return (
            <span className="rpl-table-btn">
              <span
                className="rpl-dot"
                style={{ background: RPL_KIND_COLORS[row.kind] ?? "#94a3b8" }}
                aria-hidden="true"
              />
              <span>{row.entity}</span>
            </span>
          );
        },
      },
      {
        headerName: "Category",
        field: "category",
        minWidth: 160,
        wrapText: true,
        autoHeight: true,
        cellRenderer: (params: CustomCellRendererProps<HubTableRow>) =>
          params.data ? <Badge tone="neutral">{params.data.category}</Badge> : "—",
      },
      {
        headerName: "Connections",
        field: "degree",
        minWidth: 130,
        cellClass: "ls-num",
        filter: "agNumberColumnFilter",
        valueFormatter: (params) => (typeof params.value === "number" ? formatCount(params.value) : "—"),
      },
      {
        headerName: "Bridge Score (0–100)",
        field: "bridgeScore",
        minWidth: 180,
        cellClass: "ls-num",
        filter: "agNumberColumnFilter",
        cellRenderer: (params: CustomCellRendererProps<HubTableRow>) => {
          const row = params.data;
          if (!row) return "—";
          return (
            <div className="rpl-bar-cell">
              <span>{row.bridgeScore}</span>
              <span className="rpl-bar-track" aria-hidden="true">
                <span className="rpl-bar-fill" style={{ width: `${row.barPct}%` }} />
              </span>
            </div>
          );
        },
      },
    ],
    [],
  );

  const selectedNode = selectedId ? (graph.nodeById.get(selectedId) ?? null) : null;
  const stageRef = useRef<HTMLElement>(null);
  const drawerRef = useRef<HTMLElement>(null);
  useDrawerFocus(Boolean(selectedNode), drawerRef);
  const hits = useMemo(() => (query.trim() ? searchRplNodes(graph, query, 8) : []), [graph, query]);
  const fromHits = useMemo(
    () => (showPath && activePathField === "from" && fromQuery.trim() ? searchRplNodes(graph, fromQuery, 6) : []),
    [graph, showPath, activePathField, fromQuery],
  );
  const toHits = useMemo(
    () => (showPath && activePathField === "to" && toQuery.trim() ? searchRplNodes(graph, toQuery, 6) : []),
    [graph, showPath, activePathField, toQuery],
  );

  const egoNeighborhood = useMemo(() => {
    if (!selectedId || egoDepth === "0") return null;
    return neighborhood(graph, selectedId, egoDepth === "1" ? 1 : 2, 240);
  }, [graph, selectedId, egoDepth]);

  const isolatedNodeIds = useMemo(() => {
    if (!egoNeighborhood) return null;
    return new Set(egoNeighborhood.nodes.map((node) => node.id));
  }, [egoNeighborhood]);

  useEffect(() => {
    if (egoNeighborhood && egoNeighborhood.nodes.length > 0) {
      injectNodes(egoNeighborhood.nodes.map((node) => node.id));
    }
  }, [egoNeighborhood]);

  useEffect(() => {
    setExpandedEdgeKinds({});
    setShowAllInKind({});
  }, [selectedId]);

  const path = useMemo(() => {
    if (!showPath) return null;
    const fromId = resolveRplId(graph, fromQuery);
    const toId = resolveRplId(graph, toQuery);
    if (!fromId || !toId) return null;
    return shortestPath(graph, fromId, toId);
  }, [graph, fromQuery, toQuery, showPath]);

  useEffect(() => {
    if (path && path.nodeIds.length > 0) {
      injectNodes(path.nodeIds);
    }
  }, [path]);

  const incident = useMemo(() => {
    if (!selectedNode) return [];
    const raw = incidentEdges(graph, selectedNode.id);
    const out = raw.outgoing
      .map((edge) => {
        const other = graph.nodeById.get(edge.to);
        return other ? { edge, other, direction: "out" as const } : null;
      })
      .filter((item): item is NonNullable<typeof item> => item !== null);
    const inc = raw.incoming
      .map((edge) => {
        const other = graph.nodeById.get(edge.from);
        return other ? { edge, other, direction: "in" as const } : null;
      })
      .filter((item): item is NonNullable<typeof item> => item !== null);
    return [...out, ...inc];
  }, [selectedNode, graph]);

  const incidentGroups = useMemo(() => {
    const map = new Map<RplNodeKind, typeof incident>();
    for (const item of incident) {
      const list = map.get(item.other.kind);
      if (list) list.push(item);
      else map.set(item.other.kind, [item]);
    }
    return [...map.entries()]
      .map(([kind, items]) => ({ kind, items }))
      .sort((a, b) => b.items.length - a.items.length || a.kind.localeCompare(b.kind));
  }, [incident]);

  const selectedHref = selectedNode ? nodeHref(selectedNode) : null;

  function toggleKind(kind: RplNodeKind) {
    setKinds((current) => (current.includes(kind) ? current.filter((item) => item !== kind) : [...current, kind]));
  }

  const selectOnCanvas = useCallback((id: string) => {
    setSelectedId(id);
  }, []);

  const clearSelection = useCallback(() => {
    setSelectedId(null);
    setEgoDepth("0");
  }, []);

  function injectNodes(ids: string[]) {
    setInjectedIds((prev) => {
      const next = new Set(prev);
      let changed = false;
      for (const id of ids) {
        if (!next.has(id)) {
          next.add(id);
          changed = true;
        }
      }
      return changed ? [...next] : prev;
    });
  }

  function focusAndFly(id: string, scrollToStage = false) {
    if (!graph.nodeById.has(id)) return;
    injectNodes([id]);
    setSelectedId(id);
    setFlyTo((prev) => ({ id, seq: (prev?.seq ?? 0) + 1 }));
    setQuery("");
    if (scrollToStage) {
      const reduced = window.matchMedia("(prefers-reduced-motion: reduce)").matches;
      stageRef.current?.scrollIntoView({ behavior: reduced ? "auto" : "smooth", block: "nearest" });
    }
  }

  function applyPreset(from: string, to: string) {
    setFromQuery(from);
    setToQuery(to);
    setShowPath(true);
    const fromId = resolveRplId(graph, from);
    const toId = resolveRplId(graph, to);
    if (fromId && toId) {
      const found = shortestPath(graph, fromId, toId);
      if (found) injectNodes(found.nodeIds);
    }
    if (fromId) {
      injectNodes([fromId]);
      setSelectedId(fromId);
      setFlyTo((prev) => ({ id: fromId, seq: (prev?.seq ?? 0) + 1 }));
    }
  }

  return (
    <LabShell
      active="graph"
      title="Launch Reliability Graph"
      subtitle="Connected engineering network linking launch history, telemetry flights, fault trees, materials, and qualification standards."
      infoTitle="About the Launch Reliability Graph"
      infoBody={
        <>
          <p>
            Connects {formatCount(counts.nodes)} engineering entities and {formatCount(counts.edges)} relationships
            across launches, vehicles, launch sites, subsystems, materials, mishap reports, and qualification
            standards.
          </p>
          <p>
            Hover any node to highlight its direct interconnections; click to open its full engineering details on the
            right without shifting the view. Search any entity to pull it and its key connections into the active view.
          </p>
        </>
      }
      kpis={
        <>
          <KpiTile
            label="Total entities"
            value={formatCount(counts.nodes)}
            sub={`${formatCount(counts.edges)} relationships`}
            tone="accent"
          />
          <KpiTile
            label="Active network"
            value={formatCount(canvasStats.renderedNodes || TOP_RENDER_LIMIT)}
            sub={`${formatCount(canvasStats.renderedEdges)} visible links · search adds live`}
            tone="nominal"
          />
          <KpiTile
            label="Topic clusters"
            value={canvasStats.communityCount > 0 ? formatCount(canvasStats.communityCount) : "—"}
            sub="Grouped by shared links"
          />
          <KpiTile
            label="Mishap reports"
            value={formatCount(domainMap.mishap ?? 0)}
            sub={`${formatCount(domainMap.site ?? 0)} launch sites · ${domains.length} categories`}
          />
        </>
      }
      fullBleed
    >
      {/* Full-width zero-layout-shift network stage; clicking a node opens floating right overlay drawer */}
      <section
        ref={stageRef}
        className={isExpanded ? "rpl-stage-full is-expanded" : "rpl-stage-full"}
        aria-label="Interactive Launch Reliability Graph"
      >
        <div className="rpl-floating-bar">
          <div className="rpl-search-wrap">
            <Search size={14} className="rpl-search-icon" aria-hidden="true" />
            <input
              type="search"
              className="rpl-search-input"
              value={query}
              placeholder={`Search ${formatCount(counts.nodes)} entities (B1067, COPV, CRS-7…)`}
              aria-label="Search Launch Reliability Graph"
              onChange={(event) => setQuery(event.target.value)}
            />
            {query ? (
              <button
                type="button"
                className="rpl-search-clear"
                aria-label="Clear search"
                onClick={() => setQuery("")}
              >
                <X size={13} />
              </button>
            ) : null}
            {hits.length > 0 ? (
              <ul className="rpl-search-menu" role="listbox" aria-label="Matching nodes">
                {hits.map((hit) => (
                  <li key={hit.node.id}>
                    <button type="button" className="rpl-search-hit" onClick={() => focusAndFly(hit.node.id)}>
                      <span
                        className="rpl-dot"
                        style={{ background: RPL_KIND_COLORS[hit.node.kind] ?? "#94a3b8" }}
                        aria-hidden="true"
                      />
                      <span className="rpl-hit-label">{hit.node.label}</span>
                      <span className="rpl-hit-kind">{humanizeToken(hit.node.kind)}</span>
                    </button>
                  </li>
                ))}
              </ul>
            ) : null}
          </div>

          <div className="rpl-hud-group">
            <div className="flex items-center gap-1.5">
              <SegmentedControl
                ariaLabel="Color scheme"
                compact
                value={colorScheme}
                options={[
                  { value: "community", label: "Clusters" },
                  { value: "domain", label: "Categories" },
                ]}
                onChange={setColorScheme}
              />
              <InfoTip label="Clusters vs Categories" title="Clusters vs. Categories">
                <p>
                  <strong>Clusters</strong> color tightly linked programs and topics together (for example, Falcon 9
                  boosters, flights, launch pads, and mishaps share one color).
                </p>
                <p>
                  <strong>Categories</strong> color each node by what kind of engineering entity it is (Rocket family,
                  Launch site, Mishap report, Material, etc.).
                </p>
              </InfoTip>
            </div>

            <Popover.Root>
              <Popover.Trigger asChild>
                <button
                  type="button"
                  className={activeDomainCount < domains.length ? "rpl-hud-btn is-active" : "rpl-hud-btn"}
                >
                  <Filter size={13} strokeWidth={1.8} aria-hidden="true" />
                  <span>
                    Categories ({activeDomainCount}/{domains.length})
                  </span>
                </button>
              </Popover.Trigger>
              <Popover.Portal>
                <Popover.Content className="rpl-filter-popover" sideOffset={8} align="end" collisionPadding={12}>
                  <div className="rpl-filter-head">
                    <strong>Filter categories</strong>
                    <div className="rpl-filter-actions">
                      <button type="button" onClick={() => setKinds([...RPL_FULL_KINDS])}>
                        All
                      </button>
                      <button type="button" onClick={() => setKinds([])}>
                        None
                      </button>
                    </div>
                  </div>
                  <div className="rpl-filter-grid">
                    {domains.map((entry) => {
                      const checked = kinds.includes(entry.kind);
                      return (
                        <button
                          key={entry.kind}
                          type="button"
                          className={checked ? "rpl-domain-chip is-on" : "rpl-domain-chip"}
                          aria-pressed={checked}
                          onClick={() => toggleKind(entry.kind)}
                        >
                          <span
                            className="rpl-dot"
                            style={{ background: RPL_KIND_COLORS[entry.kind] ?? "#94a3b8" }}
                            aria-hidden="true"
                          />
                          <span>{humanizeToken(entry.kind)}</span>
                          <span className="rpl-chip-n">{formatCount(entry.count)}</span>
                        </button>
                      );
                    })}
                  </div>
                </Popover.Content>
              </Popover.Portal>
            </Popover.Root>

            <button
              type="button"
              className={showAllNodes ? "rpl-hud-btn is-active" : "rpl-hud-btn"}
              aria-pressed={showAllNodes}
              title="Toggle between the focused top-hub network and all entities"
              onClick={() => setShowAllNodes((prev) => !prev)}
            >
              <span>{showAllNodes ? "Focused view" : `Show all ${formatCount(counts.nodes)}`}</span>
            </button>

            <button
              type="button"
              className={showPath ? "rpl-hud-btn is-active" : "rpl-hud-btn"}
              aria-pressed={showPath}
              onClick={() => setShowPath((open) => !open)}
            >
              <Route size={13} strokeWidth={1.8} aria-hidden="true" />
              <span>Path finder</span>
            </button>

            {isolatedNodeIds && selectedNode ? (
              <button
                type="button"
                className="rpl-hud-btn is-active"
                onClick={() => setEgoDepth("0")}
                aria-label="Exit ego-network isolation"
              >
                <span>
                  {egoDepth}-hop: {selectedNode.label} ({isolatedNodeIds.size})
                </span>
                <X size={12} strokeWidth={2} aria-hidden="true" />
              </button>
            ) : null}
          </div>
        </div>

        <div className="rpl-chart rpl-chart-full">
          {fullLoading ? (
            <div className="flex h-full w-full items-center justify-center font-mono text-xs text-slate-400">
              Loading Launch Reliability Graph…
            </div>
          ) : (
            <RplSigmaCanvas
              rplGraph={graph}
              selectedId={selectedId}
              flyToId={flyTo}
              injectedIds={injectedIds}
              isolatedNodeIds={isolatedNodeIds}
              showAllNodes={showAllNodes}
              colorScheme={colorScheme}
              allowedKinds={allowedKinds}
              totalKindCount={RPL_FULL_KINDS.length}
              pathNodeIds={path?.nodeIds ?? []}
              onSelect={selectOnCanvas}
              onClearSelection={clearSelection}
              onStatsChange={setCanvasStats}
              isExpanded={isExpanded}
              onToggleExpand={() => setIsExpanded((open) => !open)}
            />
          )}

          {/* Floating Right-Hand Overlay Inspector Drawer (zero layout shift!) */}
          <aside
            ref={drawerRef}
            role={selectedNode ? "dialog" : undefined}
            tabIndex={selectedNode ? -1 : undefined}
            className={selectedNode ? "rpl-inspect rpl-drawer is-open" : "rpl-inspect rpl-drawer"}
            aria-label="Node inspector"
            aria-hidden={!selectedNode}
          >
            {selectedNode ? (
              <>
                <div className="rpl-drawer-top">
                  <div className="rpl-inspect-badges">
                    <span className="rpl-kind-pill">
                      <span
                        className="rpl-dot"
                        style={{ background: RPL_KIND_COLORS[selectedNode.kind] ?? "#94a3b8" }}
                        aria-hidden="true"
                      />
                      {humanizeToken(selectedNode.kind)}
                    </span>
                    {selectedNode.launchTag ? <Badge tone="neutral">{selectedNode.launchTag}</Badge> : null}
                  </div>
                  <button
                    type="button"
                    className="rpl-drawer-close"
                    aria-label="Close inspector"
                    onClick={() => {
                      setSelectedId(null);
                      setEgoDepth("0");
                    }}
                  >
                    <X size={15} strokeWidth={1.8} />
                  </button>
                </div>

                <div className="rpl-inspect-head">
                  <h2>{selectedNode.label}</h2>
                  <p className="rpl-inspect-summary">{selectedNode.summary}</p>
                </div>

                <div className="rpl-inspect-metrics">
                  <div>
                    <span>Connections</span>
                    <strong>{formatCount(selectedNode.degree ?? incident.length)}</strong>
                  </div>
                  <div>
                    <span>Bridge score</span>
                    <strong>{formatBridgeScore(selectedNode.betweenness ?? 0, globalMaxBetweenness)} / 100</strong>
                  </div>
                  <div>
                    <span>Direct links</span>
                    <strong>{formatCount(incident.length)}</strong>
                  </div>
                </div>

                <div className="flex flex-col gap-1.5">
                  <span className="font-mono text-[10px] uppercase tracking-[0.06em] text-[#94a3b8]">
                    Ego-network focus
                  </span>
                  <SegmentedControl
                    ariaLabel="Ego-network isolation depth"
                    compact
                    value={egoDepth}
                    options={[
                      { value: "0", label: "Full network" },
                      { value: "1", label: "Isolate 1-hop" },
                      { value: "2", label: "Isolate 2-hop" },
                    ]}
                    onChange={setEgoDepth}
                  />
                  {egoNeighborhood ? (
                    <span className="font-mono text-[10.5px] tabular-nums text-[#94a3b8]">
                      Showing {formatCount(egoNeighborhood.nodes.length)} connected entities
                      {egoNeighborhood.capped ? ` (top 240 of ${formatCount(egoNeighborhood.totalNodes ?? 0)})` : ""}
                    </span>
                  ) : null}
                </div>

                {selectedHref || selectedNode.sourceUrl ? (
                  <div className="rpl-inspect-links">
                    {selectedHref ? (
                      <a
                        href={selectedHref}
                        className="rpl-action-link"
                        onClick={(event) => follow(event, selectedHref)}
                      >
                        <Compass size={13} strokeWidth={1.8} aria-hidden="true" />
                        <span>Open in Icarus</span>
                      </a>
                    ) : null}
                    {selectedNode.sourceUrl ? (
                      <a
                        href={selectedNode.sourceUrl}
                        target="_blank"
                        rel="noreferrer"
                        className="rpl-action-link is-ghost"
                      >
                        <ExternalLink size={13} strokeWidth={1.8} aria-hidden="true" />
                        <span>Primary source</span>
                      </a>
                    ) : null}
                  </div>
                ) : null}

                <div className="rpl-inspect-edges">
                  <div className="rpl-edges-head">
                    <h3>Connected entities</h3>
                    <span>
                      {formatCount(incident.length)} across {incidentGroups.length}{" "}
                      {incidentGroups.length === 1 ? "category" : "categories"}
                    </span>
                  </div>
                  <div className="flex flex-col gap-1.5">
                    {incidentGroups.map((group, groupIdx) => {
                      const isOpen =
                        expandedEdgeKinds[group.kind] ?? (incidentGroups.length <= 3 || groupIdx < 2);
                      const showingAll = showAllInKind[group.kind] === true;
                      const visibleItems = showingAll ? group.items : group.items.slice(0, 8);
                      return (
                        <div
                          key={group.kind}
                          className="rounded-lg border border-[rgba(245,245,245,0.09)] bg-[rgba(11,14,20,0.75)]"
                        >
                          <button
                            type="button"
                            aria-expanded={isOpen}
                            onClick={() =>
                              setExpandedEdgeKinds((prev) => ({ ...prev, [group.kind]: !isOpen }))
                            }
                            className="flex w-full items-center justify-between gap-2 px-2.5 py-1.5 text-left text-[12px] text-[#e2e8f0] hover:bg-[rgba(245,245,245,0.04)]"
                          >
                            <span className="flex items-center gap-1.5 font-medium">
                              {isOpen ? (
                                <ChevronDown size={13} className="text-[#94a3b8]" aria-hidden="true" />
                              ) : (
                                <ChevronRight size={13} className="text-[#94a3b8]" aria-hidden="true" />
                              )}
                              <span
                                className="rpl-dot"
                                style={{ background: RPL_KIND_COLORS[group.kind] ?? "#94a3b8" }}
                                aria-hidden="true"
                              />
                              <span>{humanizeToken(group.kind)}</span>
                            </span>
                            <span className="font-mono text-[11px] tabular-nums text-[#94a3b8]">
                              {formatCount(group.items.length)}
                            </span>
                          </button>
                          {isOpen ? (
                            <div className="border-t border-[rgba(245,245,245,0.07)] px-1.5 py-1">
                              <ul className="rpl-edge-list">
                                {visibleItems.map((item, idx) => {
                                  const other = item.other;
                                  return (
                                    <li key={`${item.edge.from}-${item.edge.to}-${item.edge.kind}-${idx}`}>
                                      <button
                                        type="button"
                                        className="rpl-edge-row"
                                        onClick={() => focusAndFly(other.id)}
                                      >
                                        <span
                                          className="rpl-dot"
                                          style={{ background: RPL_KIND_COLORS[other.kind] ?? "#94a3b8" }}
                                          aria-hidden="true"
                                        />
                                        <span className="rpl-edge-main">
                                          <strong>{other.label}</strong>
                                          <small>
                                            {item.direction === "out" ? "→" : "←"} {humanizeToken(item.edge.kind)}
                                          </small>
                                        </span>
                                      </button>
                                    </li>
                                  );
                                })}
                              </ul>
                              {group.items.length > 8 ? (
                                <button
                                  type="button"
                                  onClick={() =>
                                    setShowAllInKind((prev) => ({ ...prev, [group.kind]: !showingAll }))
                                  }
                                  className="mt-1 w-full rounded px-2 py-1 font-mono text-[10.5px] text-[#5cb8e4] hover:bg-[rgba(92,184,228,0.1)]"
                                >
                                  {showingAll
                                    ? "Show fewer"
                                    : `Show all ${formatCount(group.items.length)} ${humanizeToken(group.kind).toLowerCase()}`}
                                </button>
                              ) : null}
                            </div>
                          ) : null}
                        </div>
                      );
                    })}
                  </div>
                </div>
              </>
            ) : null}
          </aside>

          {/* Floating Path Finder Overlay (zero layout shift!) */}
          {showPath ? (
            <div className="rpl-path-overlay" aria-label="Shortest path finder">
              <div className="rpl-path-inputs">
                <div className="relative min-w-[140px] flex-1">
                  <input
                    type="text"
                    className="w-full"
                    value={fromQuery}
                    aria-label="Path start node"
                    placeholder="From node…"
                    onFocus={() => setActivePathField("from")}
                    onBlur={() => setActivePathField((cur) => (cur === "from" ? null : cur))}
                    onChange={(event) => {
                      setFromQuery(event.target.value);
                      setActivePathField("from");
                    }}
                  />
                  {fromHits.length > 0 ? (
                    <ul
                      className="rpl-search-menu"
                      role="listbox"
                      aria-label="Matching start nodes"
                      onMouseDown={(event) => event.preventDefault()}
                    >
                      {fromHits.map((hit) => (
                        <li key={hit.node.id}>
                          <button
                            type="button"
                            className="rpl-search-hit"
                            onClick={() => {
                              setFromQuery(hit.node.label);
                              setActivePathField(null);
                              injectNodes([hit.node.id]);
                            }}
                          >
                            <span
                              className="rpl-dot"
                              style={{ background: RPL_KIND_COLORS[hit.node.kind] ?? "#94a3b8" }}
                              aria-hidden="true"
                            />
                            <span className="rpl-hit-label">{hit.node.label}</span>
                            <span className="rpl-hit-kind">{humanizeToken(hit.node.kind)}</span>
                          </button>
                        </li>
                      ))}
                    </ul>
                  ) : null}
                </div>
                <ArrowRight size={14} className="rpl-path-arrow" aria-hidden="true" />
                <div className="relative min-w-[140px] flex-1">
                  <input
                    type="text"
                    className="w-full"
                    value={toQuery}
                    aria-label="Path end node"
                    placeholder="To node…"
                    onFocus={() => setActivePathField("to")}
                    onBlur={() => setActivePathField((cur) => (cur === "to" ? null : cur))}
                    onChange={(event) => {
                      setToQuery(event.target.value);
                      setActivePathField("to");
                    }}
                  />
                  {toHits.length > 0 ? (
                    <ul
                      className="rpl-search-menu"
                      role="listbox"
                      aria-label="Matching end nodes"
                      onMouseDown={(event) => event.preventDefault()}
                    >
                      {toHits.map((hit) => (
                        <li key={hit.node.id}>
                          <button
                            type="button"
                            className="rpl-search-hit"
                            onClick={() => {
                              setToQuery(hit.node.label);
                              setActivePathField(null);
                              injectNodes([hit.node.id]);
                            }}
                          >
                            <span
                              className="rpl-dot"
                              style={{ background: RPL_KIND_COLORS[hit.node.kind] ?? "#94a3b8" }}
                              aria-hidden="true"
                            />
                            <span className="rpl-hit-label">{hit.node.label}</span>
                            <span className="rpl-hit-kind">{humanizeToken(hit.node.kind)}</span>
                          </button>
                        </li>
                      ))}
                    </ul>
                  ) : null}
                </div>
                <div className="rpl-path-presets">
                  {PATH_PRESETS.map((preset) => (
                    <button
                      key={preset.label}
                      type="button"
                      className="rpl-preset-btn"
                      onClick={() => applyPreset(preset.from, preset.to)}
                    >
                      {preset.label}
                    </button>
                  ))}
                </div>
                <button
                  type="button"
                  className="rpl-drawer-close"
                  aria-label="Close path finder"
                  onClick={() => setShowPath(false)}
                >
                  <X size={14} strokeWidth={1.8} />
                </button>
              </div>
              {path ? (
                <div className="rpl-path-chain" role="status">
                  {path.nodeIds.map((id, idx) => {
                    const node = graph.nodeById.get(id);
                    const edge = path.edges[idx];
                    return (
                      <span key={id} className="rpl-chain-step">
                        <button type="button" className="rpl-chain-node" onClick={() => focusAndFly(id)}>
                          {node?.label ?? id}
                        </button>
                        {edge ? <span className="rpl-chain-rel">{humanizeToken(edge.kind)}</span> : null}
                      </span>
                    );
                  })}
                </div>
              ) : (
                <p className="rpl-path-empty" role="status">
                  No path found between those two terms in the graph.
                </p>
              )}
            </div>
          ) : null}
        </div>
      </section>

      <section className="rpl-hubs-section" aria-label="Key cross-domain hubs">
        <div className="rpl-hubs-head">
          <div className="rpl-hubs-title">
            <h2>Key Cross-Domain Hubs</h2>
            <InfoTip label="About Bridge Score" title="Bridge Score (0–100)">
              <p>
                Ranks entities by how many cross-domain failure and hardware pathways pass through them (100 = highest
                bridging hub in the network) alongside their total direct connections. Click any row to focus it above.
              </p>
            </InfoTip>
          </div>
          <SegmentedControl
            ariaLabel="Filter key hubs by category"
            compact
            value={hubKind}
            options={HUB_FILTERS}
            onChange={setHubKind}
          />
        </div>

        <LabDataGrid
          className="rpl-table"
          rowData={hubRows}
          columnDefs={hubColumns}
          ariaLabel="Key cross-domain hubs"
          getRowId={(row) => row.id}
          selectedRowId={selectedId}
          onRowClick={(row) => focusAndFly(row.id, true)}
        />
      </section>
    </LabShell>
  );
}
