import { useMemo, useState } from "react";
import { ChartView } from "../ChartView";
import { pathForSceneId } from "../catalog";
import {
  analyzeFaultTree,
  betaSensitivity,
  CCF_BETA_MAX,
  DEFAULT_CCF_BETA,
  findNode,
  formatPercent,
  formatProbability,
  PRA_PRIOR_LABEL,
  walkGates,
  type FaultNode,
  type InjectionMode,
} from "../lab/faultTree";
import { betaSensitivityOption, importanceBarOption } from "../lab/faultTreeCharts";
import { BASIC_EVENT_COUNT, BASIC_EVENTS, ROCKET_TREE, TOP_EVENT_NAME, TREE_TITLE } from "../lab/rocketTreeData";
import { follow } from "../route";
import { sceneById } from "../scenes";

const BETA_SWEEP = [0, 0.025, 0.05, 0.08, 0.1, 0.15, 0.2, 0.25];

function gateLabel(node: Extract<FaultNode, { kind: "gate" }>): string {
  if (node.gate === "K_OF_N") return `${node.k}-of-${node.children.length}`;
  return node.gate;
}

function eventName(id: string): string {
  if (id.startsWith("ccf:")) {
    const group = id.slice(4);
    if (group === "imu-cluster") return "Shared IMU cluster";
    if (group === "flight-computers") return "Shared flight-computer bus";
    if (group === "ascent-engines") return "Shared ascent-engine feed";
    return `Shared ${group.replace(/-/g, " ")}`;
  }
  return BASIC_EVENTS.find((event) => event.id === id)?.name ?? id;
}

export function SystemsFaultTreePage() {
  const [selectedId, setSelectedId] = useState(BASIC_EVENTS[0]?.id ?? "lov");
  const [beta, setBeta] = useState(DEFAULT_CCF_BETA);
  const [probabilities, setProbabilities] = useState<Record<string, number>>({});
  const [injections, setInjections] = useState<Record<string, InjectionMode>>({});
  const [openGates, setOpenGates] = useState<Record<string, boolean>>(() =>
    Object.fromEntries(walkGates(ROCKET_TREE).map((item) => [item.id, true])),
  );

  const options = useMemo(() => ({ probabilities, injections, beta }), [probabilities, injections, beta]);
  const analysis = useMemo(() => analyzeFaultTree(ROCKET_TREE, options), [options]);
  const selected = findNode(ROCKET_TREE, selectedId);
  const importanceOption = useMemo(() => importanceBarOption(analysis.importance), [analysis.importance]);
  const betaOption = useMemo(
    () => betaSensitivityOption(betaSensitivity(ROCKET_TREE, { probabilities, injections }, BETA_SWEEP)),
    [probabilities, injections],
  );
  const orderOne = new Set(analysis.orderOne);

  function setInjection(id: string, mode: InjectionMode) {
    setInjections((current) => ({ ...current, [id]: mode }));
  }

  function resetLab() {
    setBeta(DEFAULT_CCF_BETA);
    setProbabilities({});
    setInjections({});
    setSelectedId(BASIC_EVENTS[0]?.id ?? "lov");
  }

  return (
    <main className="ft-page" id="reading-main">
      <header className="ft-head">
        <p className="ft-kicker">
          <a href="/lab" onClick={(event) => follow(event, "/lab")}>
            Flight Records
          </a>
          {" · "}
          <a href="/lab/failures" onClick={(event) => follow(event, "/lab/failures")}>
            Failure atlas
          </a>
          {" · "}
          <a href="/simulator/faults" onClick={(event) => follow(event, "/simulator/faults")}>
            Fault matrix
          </a>
          {" · "}
          <a href="/lab/demrel" onClick={(event) => follow(event, "/lab/demrel")}>
            Demonstrated reliability
          </a>
          {" · "}
          <a href="/lab/materials" onClick={(event) => follow(event, "/lab/materials")}>
            Rocket materials
          </a>
          {" · "}
          <a href="/lab/graph" onClick={(event) => follow(event, "/lab/graph")}>
            Reliability physics library
          </a>
        </p>
        <h1>Subsystem fault tree</h1>
        <p className="ft-lead">
          A fault tree starts from the lost mission and walks down to the hardware that can cause it. An OR gate fails
          when any child fails, an AND gate fails only when every child fails, and a 2-of-3 vote fails when two of the
          three lanes fail. {TREE_TITLE} uses {BASIC_EVENT_COUNT} basic events under {TOP_EVENT_NAME}.
        </p>
        <p className="ft-note">{PRA_PRIOR_LABEL}. Each prior is a lab number you can move. It is a teaching stand-in for a flight PRA model.</p>
      </header>

      <section className="ft-kpis" aria-label="Top event risk">
        <p>
          <strong>{formatPercent(analysis.pLov)}</strong> P(LOV)
        </p>
        <p>
          <strong>{analysis.cutSets.length}</strong> minimal cut sets
        </p>
        <p>
          <strong>{analysis.orderOne.length}</strong> order-1 cuts
        </p>
        <p>
          <strong>{analysis.method === "independent-recursive" ? "exact recursive" : "exact inclusion-exclusion"}</strong>
        </p>
      </section>

      <div className="ft-toolbar">
        <label className="ft-slider">
          <span>Common-cause β {beta.toFixed(2)}</span>
          <input
            type="range"
            min={0}
            max={CCF_BETA_MAX}
            step={0.01}
            value={beta}
            aria-label="Common-cause beta"
            onChange={(event) => setBeta(Number(event.target.value))}
          />
        </label>
        <button type="button" className="ft-reset" onClick={resetLab}>
          Reset priors and injections
        </button>
      </div>
      <p className="ft-note">
        β is the share of a redundant group’s failure rate that arrives as one shared cause. At β = 0 the lanes are
        independent. Raising β puts a single shared cut in front of the 2-of-3 votes, which is how a common bus or a
        shared feed defeats naive redundancy.
      </p>

      <div className="ft-split">
        <section className="ft-tree" aria-label="Fault tree">
          <TreeNode
            node={ROCKET_TREE}
            analysis={analysis}
            selectedId={selectedId}
            orderOne={orderOne}
            openGates={openGates}
            onToggle={(id) => setOpenGates((current) => ({ ...current, [id]: !current[id] }))}
            onSelect={setSelectedId}
            onForce={(id) => setInjection(id, injections[id] === "failed" ? "nominal" : "failed")}
          />
        </section>
        <Inspector
          node={selected}
          analysis={analysis}
          probabilities={probabilities}
          injections={injections}
          beta={beta}
          onProbability={(id, value) => setProbabilities((current) => ({ ...current, [id]: value }))}
          onInjection={setInjection}
          onBeta={setBeta}
        />
      </div>

      <section className="ft-charts" aria-label="PRA charts">
        <div className="ft-chart">
          <p className="ft-chart-label">Birnbaum and Fussell-Vesely importance</p>
          <ChartView option={importanceOption} />
        </div>
        <div className="ft-chart">
          <p className="ft-chart-label">Common-cause β sensitivity, P(LOV)</p>
          <ChartView option={betaOption} />
        </div>
      </section>
      <p className="ft-note">
        Birnbaum importance is how much P(LOV) moves when that event is forced failed versus forced working.
        Fussell-Vesely importance is the share of current risk that disappears if the event cannot fail. RAW, shown in
        the inspector for the selected event, is P(LOV) with the event forced failed, divided by today’s P(LOV).
      </p>

      <section className="ft-table-wrap" aria-label="Minimal cut sets">
        <table className="ft-table">
          <thead>
            <tr>
              <th scope="col">Order</th>
              <th scope="col">Minimal cut set</th>
              <th scope="col">P(cut)</th>
              <th scope="col">Contribution</th>
              <th scope="col">Active</th>
            </tr>
          </thead>
          <tbody>
            {analysis.cutSets.map((cut) => (
              <tr key={cut.events.join("|")} className={cut.active ? "is-active" : undefined}>
                <td>{cut.order}</td>
                <th scope="row">{cut.events.map(eventName).join(" · ")}</th>
                <td>{formatProbability(cut.probability)}</td>
                <td>{formatPercent(cut.contribution)}</td>
                <td>{cut.active ? "yes" : "no"}</td>
              </tr>
            ))}
          </tbody>
        </table>
      </section>
    </main>
  );
}

function TreeNode({
  node,
  analysis,
  selectedId,
  orderOne,
  openGates,
  onToggle,
  onSelect,
  onForce,
}: {
  node: FaultNode;
  analysis: ReturnType<typeof analyzeFaultTree>;
  selectedId: string;
  orderOne: Set<string>;
  openGates: Record<string, boolean>;
  onToggle: (id: string) => void;
  onSelect: (id: string) => void;
  onForce: (id: string) => void;
}) {
  const failed = analysis.nodeFailed[node.id] === true;
  const selected = selectedId === node.id;
  const p = analysis.nodeProbability[node.id];
  if (node.kind === "basic") {
    return (
      <div className={failed ? "ft-node is-failed" : selected ? "ft-node is-current" : "ft-node"}>
        <button type="button" className="ft-node-main" onClick={() => onSelect(node.id)}>
          <span>{node.name}</span>
          <span className="ft-p">{formatProbability(p ?? node.p)}</span>
        </button>
        {orderOne.has(node.id) ? <span className="ft-badge">order-1</span> : null}
        <button type="button" className="ft-force" onClick={() => onForce(node.id)}>
          {failed ? "Clear" : "Fail"}
        </button>
      </div>
    );
  }

  const open = openGates[node.id] !== false;
  return (
    <div className={failed ? "ft-gate is-failed" : "ft-gate"}>
      <div className={selected ? "ft-gate-head is-current" : "ft-gate-head"}>
        <button type="button" className="ft-twist" onClick={() => onToggle(node.id)} aria-expanded={open}>
          {open ? "▾" : "▸"}
        </button>
        <button type="button" className="ft-node-main" onClick={() => onSelect(node.id)}>
          <span className="ft-gate-kind">{gateLabel(node)}</span>
          <span>{node.name}</span>
          <span className="ft-p">{formatProbability(p ?? 0)}</span>
        </button>
      </div>
      {open ? (
        <div className="ft-children">
          {node.children.map((child) => (
            <TreeNode
              key={child.id}
              node={child}
              analysis={analysis}
              selectedId={selectedId}
              orderOne={orderOne}
              openGates={openGates}
              onToggle={onToggle}
              onSelect={onSelect}
              onForce={onForce}
            />
          ))}
        </div>
      ) : null}
    </div>
  );
}

function Inspector({
  node,
  analysis,
  probabilities,
  injections,
  beta,
  onProbability,
  onInjection,
  onBeta,
}: {
  node: FaultNode | null;
  analysis: ReturnType<typeof analyzeFaultTree>;
  probabilities: Record<string, number>;
  injections: Record<string, InjectionMode>;
  beta: number;
  onProbability: (id: string, value: number) => void;
  onInjection: (id: string, mode: InjectionMode) => void;
  onBeta: (value: number) => void;
}) {
  if (!node) {
    return (
      <aside className="ft-card">
        <p>Select a gate or a basic event.</p>
      </aside>
    );
  }

  if (node.kind === "gate") {
    return (
      <aside className="ft-card" aria-label="Gate inspector">
        <h2>{node.name}</h2>
        <p className="ft-card-meta">
          {gateLabel(node)} · P = {formatProbability(analysis.nodeProbability[node.id] ?? 0)}
        </p>
        <p>{node.role}</p>
        {node.ccfGroup ? (
          <label className="ft-slider">
            <span>Group β {beta.toFixed(2)}</span>
            <input
              type="range"
              min={0}
              max={CCF_BETA_MAX}
              step={0.01}
              value={beta}
              aria-label="Group common-cause beta"
              onChange={(event) => onBeta(Number(event.target.value))}
            />
          </label>
        ) : null}
      </aside>
    );
  }

  const scene = sceneById(node.dynamicsSceneId);
  const path = pathForSceneId(node.dynamicsSceneId);
  const p = probabilities[node.id] ?? node.p;
  const mode = injections[node.id] ?? "nominal";
  const importance = analysis.importance.find((row) => row.id === node.id);

  return (
    <aside className="ft-card" aria-label="Basic event inspector">
      <h2>{node.name}</h2>
      <p className="ft-card-meta">
        {PRA_PRIOR_LABEL} · live p = {formatProbability(analysis.nodeProbability[node.id] ?? p)}
      </p>
      <dl>
        <div>
          <dt>Role</dt>
          <dd>{node.role}</dd>
        </div>
        <div>
          <dt>Failure mechanism</dt>
          <dd>{node.mechanism}</dd>
        </div>
        <div>
          <dt>Observable signature</dt>
          <dd>{node.signature}</dd>
        </div>
      </dl>
      <label className="ft-slider">
        <span>Prior p {p.toExponential(2)}</span>
        <input
          type="range"
          min={0}
          max={0.02}
          step={0.00005}
          value={Math.min(0.02, p)}
          aria-label="Basic event probability"
          onChange={(event) => onProbability(node.id, Number(event.target.value))}
        />
      </label>
      <div className="ft-inject" role="group" aria-label="Fault injection">
        {(["nominal", "degraded", "failed"] as const).map((item) => (
          <button
            key={item}
            type="button"
            className={mode === item ? "ft-inject-btn is-current" : "ft-inject-btn"}
            onClick={() => onInjection(node.id, item)}
          >
            {item === "nominal" ? "Nominal" : item === "degraded" ? "Degraded 10×" : "Forced failed"}
          </button>
        ))}
      </div>
      {importance ? (
        <p className="ft-card-meta">
          Birnbaum {importance.birnbaum.toFixed(3)} · Fussell-Vesely {importance.fussellVesely.toFixed(3)} · RAW{" "}
          {Number.isFinite(importance.raw) ? importance.raw.toFixed(2) : "n/a"}
        </p>
      ) : null}
      <p>
        <a href={path} onClick={(event) => follow(event, path)}>
          {scene.title}
        </a>
      </p>
      <ul className="ft-mishaps">
        {node.mishaps.map((mishap) => (
          <li key={`${mishap.launchTag}-${mishap.url}`}>
            <strong>
              {mishap.launchTag} · {mishap.mission}
            </strong>
            <span>{mishap.note}</span>
            <a href={mishap.url} target="_blank" rel="noreferrer">
              Open source
            </a>
          </li>
        ))}
      </ul>
    </aside>
  );
}
