import { useMemo, useState } from "react";
import { ChartView } from "../ChartView";
import { pathForSceneId } from "../catalog";
import { FaultTreeCanvas } from "../lab/FaultTreeCanvas";
import {
  analyzeFaultTree,
  betaSensitivity,
  CCF_BETA_MAX,
  DEFAULT_CCF_BETA,
  findNode,
  formatPercent,
  formatProbability,
  PRA_PRIOR_LABEL,
  type FaultNode,
  type FaultTreeAnalysis,
  type InjectionMode,
} from "../lab/faultTree";
import { betaSensitivityOption, importanceBarOption, type ImportanceMetric } from "../lab/faultTreeCharts";
import { collectGateIds, gateBadge } from "../lab/faultTreeLayout";
import { BASIC_EVENT_COUNT, BASIC_EVENTS, ROCKET_TREE, TOP_EVENT_NAME, TREE_TITLE } from "../lab/rocketTreeData";
import { Badge, InfoTip, KpiTile, LabShell, LabSlider, SegmentedControl } from "../lab/ui";
import { follow } from "../route";
import { sceneById } from "../scenes";

const BETA_SWEEP = [0, 0.025, 0.05, 0.08, 0.1, 0.15, 0.2, 0.25];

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
  const [collapsed, setCollapsed] = useState<Record<string, boolean>>(() =>
    Object.fromEntries(collectGateIds(ROCKET_TREE).filter((id) => id !== "lov").map((id) => [id, true])),
  );
  const [orientation, setOrientation] = useState<"ltr" | "ttb">("ltr");
  const [metric, setMetric] = useState<ImportanceMetric>("birnbaum");

  const options = useMemo(() => ({ probabilities, injections, beta }), [probabilities, injections, beta]);
  const analysis = useMemo(() => analyzeFaultTree(ROCKET_TREE, options), [options]);
  const selected = findNode(ROCKET_TREE, selectedId);
  const importanceOption = useMemo(() => importanceBarOption(analysis.importance, 12, metric), [analysis.importance, metric]);
  const betaOption = useMemo(
    () => betaSensitivityOption(betaSensitivity(ROCKET_TREE, { probabilities, injections }, BETA_SWEEP)),
    [probabilities, injections],
  );

  function setInjection(id: string, mode: InjectionMode) {
    setInjections((current) => ({ ...current, [id]: mode }));
  }

  function resetLab() {
    setBeta(DEFAULT_CCF_BETA);
    setProbabilities({});
    setInjections({});
    setCollapsed(Object.fromEntries(collectGateIds(ROCKET_TREE).filter((id) => id !== "lov").map((id) => [id, true])));
    setSelectedId(BASIC_EVENTS[0]?.id ?? "lov");
  }

  return (
    <LabShell
      active="systems"
      title="Fault Tree"
      subtitle={`${TREE_TITLE}: ${BASIC_EVENT_COUNT} basic events under ${TOP_EVENT_NAME}.`}
      infoTitle="How this fault tree is solved"
      infoBody={
        <>
          <p>
            The tree starts at the lost mission and walks down to hardware. An OR gate fails when any child fails, an AND
            gate fails only when every child fails, and a 2-of-3 vote fails when two of the three lanes fail.
          </p>
          <p>
            {PRA_PRIOR_LABEL}. Each prior is a lab number you can move. β is the share of a redundant group’s failure rate
            that arrives as one shared cause. Birnbaum importance is how much P(LOV) moves when that event is forced failed
            versus forced working. Fussell-Vesely is the share of current risk that disappears if the event cannot fail.
          </p>
        </>
      }
      actions={
        <Badge tone={analysis.pLov >= 0.2 ? "critical" : analysis.pLov >= 0.05 ? "warn" : "nominal"} dot>
          P(LOV) {formatPercent(analysis.pLov)}
        </Badge>
      }
      kpis={
        <>
          <KpiTile label="P(LOV)" value={formatPercent(analysis.pLov)} sub="Top-event probability" tone="accent" />
          <KpiTile label="Minimal cut sets" value={String(analysis.cutSets.length)} sub="MOCUS with absorption" />
          <KpiTile
            label="Order-1 cuts"
            value={String(analysis.orderOne.length)}
            sub="Single-point losses"
            tone={analysis.orderOne.length > 0 ? "warn" : "nominal"}
          />
          <KpiTile
            label="Solve method"
            value={analysis.method === "independent-recursive" ? "Recursive" : "Inclusion"}
            sub={analysis.method === "independent-recursive" ? "Independent events" : "Exact inclusion-exclusion"}
          />
        </>
      }
    >
      <section
        className="grid min-h-[620px] grid-cols-1 gap-3 lg:grid-cols-[minmax(0,1.45fr)_minmax(280px,0.72fr)]"
        aria-label="Fault tree workspace"
      >
        <div className="ft-tree relative flex min-h-[560px] flex-col overflow-hidden rounded-[14px] border border-[rgba(245,245,245,0.11)] bg-[#080a0e]">
          <div className="z-20 flex flex-wrap items-end gap-2 border-b border-[rgba(245,245,245,0.11)] bg-[rgba(16,20,27,0.88)] p-2.5 backdrop-blur-[14px]">
            <div className="min-w-[180px] flex-1">
              <LabSlider
                label="Common-cause β"
                valueText={beta.toFixed(2)}
                value={beta}
                min={0}
                max={CCF_BETA_MAX}
                step={0.01}
                ariaLabel="Common-cause beta"
                info={
                  <p>
                    β is the share of a redundant group’s failure rate that arrives as one shared cause. At β = 0 the lanes
                    are independent. Raising β puts a single shared cut in front of the 2-of-3 votes.
                  </p>
                }
                onChange={setBeta}
              />
            </div>
            <SegmentedControl
              ariaLabel="Tree orientation"
              compact
              value={orientation}
              options={[
                { value: "ltr", label: "Left to right" },
                { value: "ttb", label: "Top down" },
              ]}
              onChange={setOrientation}
            />
            <button
              type="button"
              className="h-8 rounded-md border border-[rgba(245,245,245,0.11)] bg-[#161b24] px-2.5 text-[12px] text-[#e2e8f0] focus-visible:outline focus-visible:outline-2 focus-visible:outline-offset-2 focus-visible:outline-[#f5f5f5]"
              onClick={resetLab}
            >
              Reset
            </button>
            <button
              type="button"
              className="h-8 rounded-md border border-[rgba(245,245,245,0.11)] bg-[#161b24] px-2.5 text-[12px] text-[#e2e8f0] focus-visible:outline focus-visible:outline-2 focus-visible:outline-offset-2 focus-visible:outline-[#f5f5f5]"
              onClick={() => setCollapsed({})}
            >
              Expand all
            </button>
            <button
              type="button"
              className="h-8 rounded-md border border-[rgba(245,245,245,0.11)] bg-[#161b24] px-2.5 text-[12px] text-[#e2e8f0] focus-visible:outline focus-visible:outline-2 focus-visible:outline-offset-2 focus-visible:outline-[#f5f5f5]"
              onClick={() =>
                setCollapsed(Object.fromEntries(collectGateIds(ROCKET_TREE).filter((id) => id !== "lov").map((id) => [id, true])))
              }
            >
              Collapse gates
            </button>
          </div>
          <div className="h-[440px] min-h-[400px] flex-1 md:h-[680px] md:min-h-[520px]">
            <FaultTreeCanvas
              tree={ROCKET_TREE}
              analysis={analysis}
              injections={injections}
              collapsed={collapsed}
              selectedId={selectedId}
              orientation={orientation}
              onSelect={setSelectedId}
              onToggle={(id) => setCollapsed((current) => ({ ...current, [id]: !current[id] }))}
              onForce={(id) => setInjection(id, injections[id] === "failed" ? "nominal" : "failed")}
            />
          </div>
        </div>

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
      </section>

      <section className="grid grid-cols-1 gap-3 lg:grid-cols-2" aria-label="PRA charts">
        <div className="ft-chart overflow-hidden rounded-[10px] border border-[rgba(245,245,245,0.11)] bg-[#080a0e]">
          <div className="flex items-center justify-between gap-2 px-3 pt-2">
            <p className="ft-chart-label m-0">Importance</p>
            <div className="flex items-center gap-1.5">
              <SegmentedControl
                ariaLabel="Importance metric"
                compact
                value={metric}
                options={[
                  { value: "birnbaum", label: "Birnbaum" },
                  { value: "fussellVesely", label: "Fussell-Vesely" },
                ]}
                onChange={setMetric}
              />
              <InfoTip label="About importance measures" title="Importance measures">
                <p>
                  Birnbaum importance is how much P(LOV) moves when that event is forced failed versus forced working.
                  Fussell-Vesely importance is the share of current risk that disappears if the event cannot fail. The two
                  scales are shown one at a time so the smaller Fussell-Vesely bars stay readable.
                </p>
              </InfoTip>
            </div>
          </div>
          <ChartView option={importanceOption} />
        </div>
        <div className="ft-chart overflow-hidden rounded-[10px] border border-[rgba(245,245,245,0.11)] bg-[#080a0e]">
          <div className="flex items-center gap-1.5 px-3 pt-2">
            <p className="ft-chart-label m-0">Common-cause β sensitivity, P(LOV)</p>
            <InfoTip label="About beta sensitivity" title="Common-cause β">
              <p>
                The curve is P(LOV) as β sweeps from 0 to 0.25. A rising curve means shared causes, not independent lane
                failures, dominate the redundant votes.
              </p>
            </InfoTip>
          </div>
          <ChartView option={betaOption} />
        </div>
      </section>

      <section aria-label="Minimal cut sets">
        <div className="mb-2 flex items-center gap-1.5">
          <h2 className="m-0 text-[1.02rem] font-semibold text-[#f5f5f5]">Minimal cut sets</h2>
          <InfoTip label="About minimal cut sets" title="Minimal cut sets">
            <p>
              A cut set is a combination of basic events that is enough to lose the mission. A minimal cut set drops any
              event that is not required. Order-1 cuts are single-point losses. Active means every event in the cut is
              currently forced failed.
            </p>
          </InfoTip>
        </div>
        <div className="ls-table-wrap ft-table-wrap">
          <table className="ft-table ls-table">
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
                <tr key={cut.events.join("|")} className={cut.active ? "is-selected" : undefined}>
                  <td className="ls-num">{cut.order}</td>
                  <th scope="row">{cut.events.map(eventName).join(" · ")}</th>
                  <td className="ls-num">{formatProbability(cut.probability)}</td>
                  <td className="ls-num">{formatPercent(cut.contribution)}</td>
                  <td>
                    <Badge tone={cut.active ? "critical" : "neutral"}>{cut.active ? "Active" : "Quiet"}</Badge>
                  </td>
                </tr>
              ))}
            </tbody>
          </table>
        </div>
      </section>
    </LabShell>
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
  analysis: FaultTreeAnalysis;
  probabilities: Record<string, number>;
  injections: Record<string, InjectionMode>;
  beta: number;
  onProbability: (id: string, value: number) => void;
  onInjection: (id: string, mode: InjectionMode) => void;
  onBeta: (value: number) => void;
}) {
  if (!node) {
    return (
      <aside className="sticky top-14 max-h-[620px] overflow-y-auto overscroll-contain rounded-[14px] border border-[rgba(245,245,245,0.11)] bg-[#10141b] p-4">
        <p className="m-0 text-[13px] text-[#94a3b8]">Select a gate or a basic event.</p>
      </aside>
    );
  }

  if (node.kind === "gate") {
    const p = analysis.nodeProbability[node.id] ?? analysis.nodeProbability[`${node.id}-ccf`] ?? 0;
    return (
      <aside
        className="sticky top-14 flex max-h-[620px] flex-col gap-3 overflow-y-auto overscroll-contain rounded-[14px] border border-[rgba(245,245,245,0.11)] bg-[#10141b] p-4"
        aria-label="Gate inspector"
      >
        <div className="flex items-start justify-between gap-2">
          <h2 className="m-0 text-[1.05rem] font-semibold text-[#f5f5f5]">{node.name}</h2>
          <Badge tone="accent">{gateBadge({ gate: node.gate, k: node.k, childCount: node.children.length })}</Badge>
        </div>
        <p className="m-0 font-mono text-[12px] tabular-nums text-[#94a3b8]">P = {formatProbability(p)}</p>
        <p className="m-0 text-[13px] leading-relaxed text-[#cbd5e1]">{node.role}</p>
        {node.ccfGroup ? (
          <LabSlider
            label="Group β"
            valueText={beta.toFixed(2)}
            value={beta}
            min={0}
            max={CCF_BETA_MAX}
            step={0.01}
            ariaLabel="Group common-cause beta"
            onChange={onBeta}
          />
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
    <aside
      className="sticky top-14 flex max-h-[620px] flex-col gap-3 overflow-y-auto overscroll-contain rounded-[14px] border border-[rgba(245,245,245,0.11)] bg-[#10141b] p-4"
      aria-label="Basic event inspector"
    >
      <div className="flex items-start justify-between gap-2">
        <h2 className="m-0 text-[1.05rem] font-semibold text-[#f5f5f5]">{node.name}</h2>
        <Badge tone={mode === "failed" ? "critical" : mode === "degraded" ? "warn" : "nominal"} dot>
          {mode === "nominal" ? "Nominal" : mode === "degraded" ? "Degraded" : "Forced failed"}
        </Badge>
      </div>
      <p className="m-0 font-mono text-[12px] tabular-nums text-[#94a3b8]">
        Live p = {formatProbability(analysis.nodeProbability[node.id] ?? p)}
      </p>
      <dl className="m-0 grid gap-2">
        <div>
          <dt className="font-mono text-[10px] uppercase tracking-[0.06em] text-[#94a3b8]">Role</dt>
          <dd className="m-0 text-[13px] leading-relaxed text-[#cbd5e1]">{node.role}</dd>
        </div>
        <div>
          <dt className="font-mono text-[10px] uppercase tracking-[0.06em] text-[#94a3b8]">Failure mechanism</dt>
          <dd className="m-0 text-[13px] leading-relaxed text-[#cbd5e1]">{node.mechanism}</dd>
        </div>
        <div>
          <dt className="font-mono text-[10px] uppercase tracking-[0.06em] text-[#94a3b8]">Observable signature</dt>
          <dd className="m-0 text-[13px] leading-relaxed text-[#cbd5e1]">{node.signature}</dd>
        </div>
      </dl>
      <LabSlider
        label="Prior p"
        valueText={p.toExponential(2)}
        value={Math.min(0.02, p)}
        min={0}
        max={0.02}
        step={0.00005}
        ariaLabel="Basic event probability"
        info={<p>{PRA_PRIOR_LABEL}.</p>}
        onChange={(value) => onProbability(node.id, value)}
      />
      <SegmentedControl
        ariaLabel="Fault injection"
        value={mode}
        options={[
          { value: "nominal", label: "Nominal" },
          { value: "degraded", label: "Degraded 10×" },
          { value: "failed", label: "Forced failed" },
        ]}
        onChange={(value) => onInjection(node.id, value)}
      />
      {importance ? (
        <div className="grid grid-cols-3 gap-2">
          <div className="rounded-md border border-[rgba(245,245,245,0.11)] bg-[#161b24] px-2 py-1.5">
            <span className="block font-mono text-[10px] uppercase tracking-[0.06em] text-[#94a3b8]">Birnbaum</span>
            <strong className="font-mono text-[13px] tabular-nums text-[#f5f5f5]">{importance.birnbaum.toFixed(3)}</strong>
          </div>
          <div className="rounded-md border border-[rgba(245,245,245,0.11)] bg-[#161b24] px-2 py-1.5">
            <span className="block font-mono text-[10px] uppercase tracking-[0.06em] text-[#94a3b8]">FV</span>
            <strong className="font-mono text-[13px] tabular-nums text-[#f5f5f5]">{importance.fussellVesely.toFixed(3)}</strong>
          </div>
          <div className="rounded-md border border-[rgba(245,245,245,0.11)] bg-[#161b24] px-2 py-1.5">
            <span className="block font-mono text-[10px] uppercase tracking-[0.06em] text-[#94a3b8]">RAW</span>
            <strong className="font-mono text-[13px] tabular-nums text-[#f5f5f5]">
              {Number.isFinite(importance.raw) ? importance.raw.toFixed(2) : "—"}
            </strong>
          </div>
        </div>
      ) : null}
      <p className="m-0">
        <a className="text-[13px] text-[#5cb8e4] no-underline" href={path} onClick={(event) => follow(event, path)}>
          {scene.title}
        </a>
      </p>
      <ul className="m-0 flex list-none flex-col gap-2 p-0">
        {node.mishaps.map((mishap) => (
          <li key={`${mishap.launchTag}-${mishap.url}`} className="rounded-md border border-[rgba(245,245,245,0.11)] bg-[#161b24] p-2.5">
            <strong className="block text-[12px] text-[#f5f5f5]">
              {mishap.launchTag} · {mishap.mission}
            </strong>
            <span className="mt-1 block text-[12px] leading-relaxed text-[#94a3b8]">{mishap.note}</span>
            <a className="mt-1 inline-block text-[12px] text-[#5cb8e4] no-underline" href={mishap.url} target="_blank" rel="noreferrer">
              Open source
            </a>
          </li>
        ))}
      </ul>
    </aside>
  );
}
