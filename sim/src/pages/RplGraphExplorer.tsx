import { useEffect, useMemo, useState } from "react";
import { ChartView } from "../ChartView";
import { pathForSceneId } from "../catalog";
import { rplGraphOption } from "../lab/rplCharts";
import {
  coreSubgraph,
  graphCounts,
  hydrateRplGraph,
  incidentEdges,
  isRplFullFile,
  kindCounts,
  MAX_VISIBLE_NODES,
  neighborhood,
  nodeHrefFor,
  rankRiskHubs,
  resolveRplId,
  RPL_FULL_KINDS,
  RPL_GRAPH,
  searchRplNodes,
  shortestPath,
  type RplGraph,
  type RplNode,
  type RplNodeKind,
} from "../lab/rplGraph";
import { follow } from "../route";
import type { SceneId } from "../scenes/types";

const KIND_LABELS: Record<RplNodeKind, string> = {
  subsystem: "Subsystems",
  fault_event: "Fault events",
  material: "Materials",
  mishap: "Mishaps",
  standard: "Standards",
  program: "Programs",
  scene: "Scenes",
  launch: "Launches",
  vehicle: "Vehicles",
  family: "Families",
  flight: "Flights",
  booster: "Boosters",
  qual_factor: "Qual factors",
  organization: "Organizations",
  site: "Sites",
  citation: "Citations",
  gap_fill: "Gap fills",
  failure_event: "Failure events",
  failure_mode: "Failure modes",
  failure_class: "Failure classes",
  regime: "Regimes",
  state: "States",
};

const DEFAULT_FOCUS = "copv-carbon-epoxy";
const PATH_PRESETS = [
  { from: "COPV", to: "Falcon 9 CRS-7" },
  { from: "Inconel 718", to: "Starship Flight 8" },
  { from: "B1067", to: "NASA-STD-5012" },
];
const HUB_FILTERS: Array<RplNodeKind | "all"> = ["all", "subsystem", "material", "program", "fault_event", "standard"];

function nodeHref(node: RplNode): string | null {
  if (node.kind === "scene") return pathForSceneId(node.id as SceneId);
  return nodeHrefFor(node);
}

function formatCentrality(value: number): string {
  if (!Number.isFinite(value)) return "0";
  if (value >= 100) return value.toFixed(1);
  if (value >= 1) return value.toFixed(2);
  return value.toFixed(4);
}

function formatCount(value: number): string {
  return value.toLocaleString("en-US");
}

export function RplGraphExplorerPage() {
  const [graph, setGraph] = useState<RplGraph>(RPL_GRAPH);
  const [fullReady, setFullReady] = useState(false);
  const [viewMode, setViewMode] = useState<"core" | "focus">("core");
  const [focusId, setFocusId] = useState(DEFAULT_FOCUS);
  const [query, setQuery] = useState("");
  const [depth, setDepth] = useState<1 | 2>(1);
  const [layout, setLayout] = useState<"force" | "circular">("force");
  const [kinds, setKinds] = useState<RplNodeKind[]>([...RPL_FULL_KINDS]);
  const [fromQuery, setFromQuery] = useState("COPV");
  const [toQuery, setToQuery] = useState("Falcon 9 CRS-7");
  const [pathNote, setPathNote] = useState("");
  const [hubKind, setHubKind] = useState<RplNodeKind | "all">("all");

  useEffect(() => {
    let cancelled = false;
    void fetch("/lab-data/rpl_full.json")
      .then(async (response) => {
        if (!response.ok) return null;
        return (await response.json()) as unknown;
      })
      .then((payload) => {
        if (cancelled || !isRplFullFile(payload)) return;
        setGraph(hydrateRplGraph(payload));
        setFullReady(true);
      })
      .catch(() => {
        if (!cancelled) setFullReady(false);
      });
    return () => {
      cancelled = true;
    };
  }, []);

  const counts = useMemo(() => graphCounts(graph), [graph]);
  const domains = useMemo(() => kindCounts(graph), [graph]);
  const hubs = useMemo(() => rankRiskHubs(graph, 12, hubKind), [graph, hubKind]);
  const hubById = useMemo(() => {
    const rows = rankRiskHubs(graph, graph.nodes.length, "all");
    return new Map(rows.map((hub) => [hub.id, hub]));
  }, [graph]);
  const focus = graph.nodeById.get(focusId) ?? graph.nodeById.get(DEFAULT_FOCUS) ?? graph.nodes[0];
  const hood = useMemo(() => {
    if (viewMode === "core") return coreSubgraph(graph.coreNodeIds ? graph : RPL_GRAPH);
    return neighborhood(graph, focus.id, depth, MAX_VISIBLE_NODES);
  }, [graph, viewMode, focus.id, depth]);
  const visible = useMemo(() => {
    const allowed = new Set(kinds);
    const nodes = hood.nodes.filter((node) => node.id === hood.focusId || viewMode === "core" || allowed.has(node.kind));
    const ids = new Set(nodes.map((node) => node.id));
    return {
      ...hood,
      nodes,
      edges: hood.edges.filter((edge) => ids.has(edge.from) && ids.has(edge.to)),
    };
  }, [hood, kinds, viewMode]);
  const option = useMemo(
    () => rplGraphOption(visible, viewMode === "focus" ? focus.id : "", layout),
    [visible, focus.id, layout, viewMode],
  );
  const hits = useMemo(() => (query.trim() ? searchRplNodes(graph, query, 8) : []), [graph, query]);
  const path = useMemo(() => {
    const fromId = resolveRplId(graph, fromQuery);
    const toId = resolveRplId(graph, toQuery);
    if (!fromId || !toId) return null;
    return shortestPath(graph, fromId, toId);
  }, [graph, fromQuery, toQuery]);
  const incident = incidentEdges(graph, focus.id);
  const hub = hubById.get(focus.id);
  const href = nodeHref(focus);
  const badge = fullReady
    ? `Full RPL (${formatCount(counts.nodes)} nodes · ${formatCount(counts.edges)} edges)`
    : `Core RPL (${RPL_GRAPH.nodes.length} nodes)`;

  function toggleKind(kind: RplNodeKind) {
    setKinds((current) => (current.includes(kind) ? current.filter((item) => item !== kind) : [...current, kind]));
  }

  function focusNode(id: string) {
    if (!graph.nodeById.has(id)) return;
    setFocusId(id);
    setViewMode("focus");
  }

  function runSearch() {
    const top = searchRplNodes(graph, query, 1)[0];
    if (top) focusNode(top.node.id);
  }

  function runPath() {
    if (!path) {
      setPathNote("No cross-domain path connects those two names in this library.");
      return;
    }
    setPathNote("");
    focusNode(path.nodeIds[0]);
  }

  return (
    <main className="rpl-page" id="reading-main">
      <header className="rpl-head">
        <p className="rpl-kicker">
          <a href="/lab" onClick={(event) => follow(event, "/lab")}>
            Flight Records
          </a>
          {" · "}
          <a href="/lab/failures" onClick={(event) => follow(event, "/lab/failures")}>
            Failure atlas
          </a>
          {" · "}
          <a href="/lab/systems" onClick={(event) => follow(event, "/lab/systems")}>
            Subsystem fault tree
          </a>
          {" · "}
          <a href="/lab/demrel" onClick={(event) => follow(event, "/lab/demrel")}>
            Demonstrated reliability
          </a>
          {" · "}
          <a href="/lab/materials" onClick={(event) => follow(event, "/lab/materials")}>
            Rocket materials
          </a>
        </p>
        <h1>Reliability physics library</h1>
        <p className="rpl-lead">
          This graph joins launch failures, vehicles, flights, boosters, the methalox fault tree, cited materials,
          qualification factors, official mishap reports, and Rocket Dynamics scenes. The canvas opens on the
          cross-domain core. Search or click any of the loaded nodes to open a capped neighborhood, or ask the path
          finder for a shortest chain across the full library.
        </p>
        <p className="rpl-note">
          Degree counts how many neighbors a node has. Betweenness counts how often that node sits on the shortest path
          between other nodes. {graph.betweennessNote ?? "Core betweenness is exact Brandes on the compact graph."}{" "}
          Provenance stays on each node, so paths travel through engineering entities.
        </p>
      </header>

      <section className="rpl-kpis" aria-label="Library readings">
        <p>
          <strong>{formatCount(counts.nodes)}</strong> nodes
        </p>
        <p>
          <strong>{formatCount(counts.edges)}</strong> edges
        </p>
        <p>
          <strong>{counts.kinds}</strong> entity domains
        </p>
        <p>
          <strong>{visible.nodes.length}</strong> drawn now
        </p>
        <p className="rpl-badge">{badge}</p>
      </section>

      <div className="rpl-chips" role="group" aria-label="Domain counts">
        {RPL_FULL_KINDS.filter((kind) => (domains[kind] ?? 0) > 0).map((kind) => (
          <span key={kind} className="rpl-domain">
            {KIND_LABELS[kind]} {formatCount(domains[kind] ?? 0)}
          </span>
        ))}
      </div>

      <section className="rpl-controls" aria-label="Graph controls">
        <label className="rpl-search">
          <span>Search the library</span>
          <input
            type="search"
            value={query}
            onChange={(event) => setQuery(event.target.value)}
            onKeyDown={(event) => {
              if (event.key === "Enter") runSearch();
            }}
            aria-label="Search reliability physics library nodes"
          />
        </label>
        <button type="button" className="rpl-preset" onClick={runSearch}>
          Focus match
        </button>
        <div className="rpl-presets" role="group" aria-label="View mode">
          <button
            type="button"
            className={viewMode === "core" ? "rpl-preset is-current" : "rpl-preset"}
            onClick={() => setViewMode("core")}
          >
            Cross-domain core
          </button>
          <button
            type="button"
            className={viewMode === "focus" ? "rpl-preset is-current" : "rpl-preset"}
            onClick={() => setViewMode("focus")}
          >
            Focus neighborhood
          </button>
        </div>
        <div className="rpl-presets" role="group" aria-label="Neighborhood depth">
          <button
            type="button"
            className={depth === 1 ? "rpl-preset is-current" : "rpl-preset"}
            onClick={() => {
              setDepth(1);
              setViewMode("focus");
            }}
          >
            1-hop
          </button>
          <button
            type="button"
            className={depth === 2 ? "rpl-preset is-current" : "rpl-preset"}
            onClick={() => {
              setDepth(2);
              setViewMode("focus");
            }}
          >
            2-hop
          </button>
        </div>
        <div className="rpl-presets" role="group" aria-label="Graph layout">
          <button
            type="button"
            className={layout === "force" ? "rpl-preset is-current" : "rpl-preset"}
            onClick={() => setLayout("force")}
          >
            Force
          </button>
          <button
            type="button"
            className={layout === "circular" ? "rpl-preset is-current" : "rpl-preset"}
            onClick={() => setLayout("circular")}
          >
            Circular
          </button>
        </div>
      </section>

      <div className="rpl-chips" role="group" aria-label="Node kinds">
        {RPL_FULL_KINDS.filter((kind) => (domains[kind] ?? 0) > 0).map((kind) => (
          <button
            key={kind}
            type="button"
            className={kinds.includes(kind) ? "rpl-preset is-current" : "rpl-preset"}
            onClick={() => toggleKind(kind)}
          >
            {KIND_LABELS[kind]}
          </button>
        ))}
      </div>

      {hits.length > 0 ? (
        <ul className="rpl-hits">
          {hits.map((hit) => (
            <li key={hit.node.id}>
              <button type="button" className="rpl-hit" onClick={() => focusNode(hit.node.id)}>
                {hit.node.label}
                <span>{KIND_LABELS[hit.node.kind]}</span>
              </button>
            </li>
          ))}
        </ul>
      ) : null}

      <section className="rpl-path" aria-label="Path finder">
        <label>
          <span>From</span>
          <input value={fromQuery} onChange={(event) => setFromQuery(event.target.value)} aria-label="Path start node" />
        </label>
        <label>
          <span>To</span>
          <input value={toQuery} onChange={(event) => setToQuery(event.target.value)} aria-label="Path end node" />
        </label>
        <button type="button" className="rpl-preset" onClick={runPath}>
          Find path
        </button>
        {PATH_PRESETS.map((preset) => (
          <button
            key={`${preset.from}-${preset.to}`}
            type="button"
            className="rpl-preset"
            onClick={() => {
              setFromQuery(preset.from);
              setToQuery(preset.to);
            }}
          >
            {preset.from} to {preset.to}
          </button>
        ))}
        {path ? (
          <p className="rpl-path-chain">
            {path.nodeIds.map((id, index) => {
              const node = graph.nodeById.get(id);
              return (
                <span key={id}>
                  {index > 0 ? " → " : ""}
                  <button type="button" className="rpl-path-node" onClick={() => focusNode(id)}>
                    {node?.label ?? id}
                  </button>
                </span>
              );
            })}
          </p>
        ) : (
          <p className="rpl-note">{pathNote || "Enter two library names to see the shortest cross-domain chain."}</p>
        )}
      </section>

      <div className="rpl-split">
        <div className="rpl-chart">
          <p className="rpl-chart-label">
            {viewMode === "core"
              ? `Cross-domain core, ${visible.nodes.length} nodes`
              : `${depth}-hop neighborhood of ${focus.label}`}
          </p>
          {viewMode === "focus" && hood.capped ? (
            <p className="rpl-cap">
              Showing {visible.nodes.length} of {hood.totalNodes} neighbors. Filter by domain or search to narrow.
            </p>
          ) : null}
          <ChartView
            key={`${viewMode}-${layout}-${depth}-${focus.id}-${visible.nodes.length}`}
            option={option}
            onSelect={(params) => {
              const item = params as { dataType?: string; data?: { id?: string } };
              if (item.dataType === "node" && item.data?.id) focusNode(item.data.id);
            }}
          />
        </div>
        <aside className="rpl-inspect" aria-label="Node inspector">
          <p className="rpl-kind">{KIND_LABELS[focus.kind]}</p>
          <h2>{focus.label}</h2>
          <p>{focus.summary}</p>
          <p className="rpl-meta">
            Degree {hub?.degree ?? focus.degree ?? 0}, degree centrality{" "}
            {formatCentrality(hub?.degreeCentrality ?? focus.degreeCentrality ?? 0)}, betweenness{" "}
            {formatCentrality(hub?.betweenness ?? focus.betweenness ?? 0)}.
          </p>
          {href ? (
            <p>
              <a href={href} onClick={(event) => follow(event, href)}>
                Open the matching lab or dynamics page
              </a>
            </p>
          ) : null}
          {focus.sourceUrl ? (
            <p>
              <a href={focus.sourceUrl} target="_blank" rel="noreferrer">
                Cited source
              </a>
              {focus.launchTag ? ` · ${focus.launchTag}` : ""}
            </p>
          ) : focus.launchTag ? (
            <p>Launch tag {focus.launchTag}</p>
          ) : null}
          {focus.provenance ? <p>Provenance {focus.provenance}</p> : null}
          <h3>Outgoing edges</h3>
          {incident.outgoing.length === 0 ? <p className="rpl-note">This node has no outgoing edges.</p> : null}
          <ul>
            {incident.outgoing.slice(0, 24).map((edge) => {
              const other = graph.nodeById.get(edge.to);
              return (
                <li key={`${edge.kind}-${edge.to}`}>
                  {edge.kind}{" "}
                  <button type="button" className="rpl-path-node" onClick={() => focusNode(edge.to)}>
                    {other?.label ?? edge.to}
                  </button>
                </li>
              );
            })}
          </ul>
          <h3>Incoming edges</h3>
          {incident.incoming.length === 0 ? <p className="rpl-note">This node has no incoming edges.</p> : null}
          <ul>
            {incident.incoming.slice(0, 24).map((edge) => {
              const other = graph.nodeById.get(edge.from);
              return (
                <li key={`${edge.kind}-${edge.from}`}>
                  {edge.kind}{" "}
                  <button type="button" className="rpl-path-node" onClick={() => focusNode(edge.from)}>
                    {other?.label ?? edge.from}
                  </button>
                </li>
              );
            })}
          </ul>
        </aside>
      </div>

      <section className="rpl-section" aria-labelledby="rpl-hubs-title">
        <h2 id="rpl-hubs-title">Top risk hubs</h2>
        <p className="rpl-note">
          These nodes sit on the largest number of shortest paths between other library entries. Click a row to focus
          that node.
        </p>
        <div className="rpl-chips" role="group" aria-label="Hub domain filter">
          {HUB_FILTERS.map((kind) => (
            <button
              key={kind}
              type="button"
              className={hubKind === kind ? "rpl-preset is-current" : "rpl-preset"}
              onClick={() => setHubKind(kind)}
            >
              {kind === "all" ? "All" : KIND_LABELS[kind]}
            </button>
          ))}
        </div>
        <div className="rpl-table-wrap">
          <table className="rpl-table">
            <thead>
              <tr>
                <th scope="col">Node</th>
                <th scope="col">Kind</th>
                <th scope="col">Degree</th>
                <th scope="col">Betweenness</th>
              </tr>
            </thead>
            <tbody>
              {hubs.map((row) => (
                <tr key={row.id}>
                  <th scope="row">
                    <button type="button" className="rpl-path-node" onClick={() => focusNode(row.id)}>
                      {row.label}
                    </button>
                  </th>
                  <td>{KIND_LABELS[row.kind]}</td>
                  <td>{row.degree}</td>
                  <td>{formatCentrality(row.betweenness)}</td>
                </tr>
              ))}
            </tbody>
          </table>
        </div>
      </section>
    </main>
  );
}
