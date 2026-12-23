import { useEffect, useMemo, useState, type CSSProperties } from "react";
import { ChartView } from "../ChartView";
import { POLICY_LABEL, reuseFailureModeOption, reuseParetoOption, reuseSurvivalOption } from "../flight/reuseCharts";
import {
  DEFAULT_KNOBS,
  ILLUSTRATIVE_COSTS,
  ILLUSTRATIVE_LAB_LABEL,
  ILLUSTRATIVE_WEIBULL,
  applyWeibullSummary,
  parseSurvivalFile,
  parseWeibullSummary,
  runCampaign,
  type PolicyId,
  type ReuseKnobs,
  type WeibullSummary,
} from "../flight/reuseSim";
import { CONTROLLERS, type ControllerId, type SurvivalFile } from "../lab/types";
import { follow } from "../route";

type LoadState =
  | { status: "loading" }
  | {
      status: "ready";
      survival: SurvivalFile | null;
      weibull: WeibullSummary | null;
    };

const POLICY_ORDER: PolicyId[] = ["run_to_failure", "fixed_interval", "residual_gate"];

function fillOf(value: number, min: number, max: number): CSSProperties {
  const span = max - min;
  const fill = span <= 0 ? 0 : ((value - min) / span) * 100;
  return { "--fill": `${fill}%` } as CSSProperties;
}

function formatPct(value: number): string {
  return `${(value * 100).toFixed(1)}%`;
}

function formatNum(value: number, digits = 2): string {
  return value.toFixed(digits);
}

async function readJson(path: string): Promise<unknown | null> {
  try {
    const response = await fetch(path);
    if (!response.ok) return null;
    return await response.json();
  } catch {
    return null;
  }
}

function Slider({
  id,
  label,
  value,
  min,
  max,
  step,
  show,
  onChange,
}: {
  id: string;
  label: string;
  value: number;
  min: number;
  max: number;
  step: number;
  show: string;
  onChange: (value: number) => void;
}) {
  return (
    <label className="reuse-slider" htmlFor={id}>
      <span className="reuse-slider-name">
        <span>{label}</span>
        <output>{show}</output>
      </span>
      <input
        id={id}
        type="range"
        min={min}
        max={max}
        step={step}
        value={value}
        aria-valuetext={show}
        style={fillOf(value, min, max)}
        onChange={(event) => onChange(Number(event.target.value))}
      />
    </label>
  );
}

export function ReuseExplorerPage() {
  const [load, setLoad] = useState<LoadState>({ status: "loading" });
  const [knobs, setKnobs] = useState<ReuseKnobs>(DEFAULT_KNOBS);

  useEffect(() => {
    let cancelled = false;
    void Promise.all([readJson("/lab-data/survival_runs.json"), readJson("/lab-data/weibull_summary.json")]).then(
      ([survivalRaw, weibullRaw]) => {
        if (cancelled) return;
        const survival = parseSurvivalFile(survivalRaw);
        const weibull = parseWeibullSummary(weibullRaw);
        setLoad({ status: "ready", survival, weibull });
        if (weibull) setKnobs((current) => applyWeibullSummary(current, weibull));
      },
    );
    return () => {
      cancelled = true;
    };
  }, []);

  const survival = load.status === "ready" ? load.survival : null;
  const weibull = load.status === "ready" ? load.weibull : null;
  const campaign = useMemo(
    () => runCampaign(knobs, { survival, weibullSummary: weibull }),
    [knobs, survival, weibull],
  );

  const survivalOption = useMemo(() => reuseSurvivalOption(campaign), [campaign]);
  const failureOption = useMemo(() => reuseFailureModeOption(campaign), [campaign]);
  const paretoOption = useMemo(() => reuseParetoOption(campaign), [campaign]);

  const survivalNote =
    load.status !== "ready"
      ? "Loading optional lab data"
      : survival
        ? `Stress baselines from ${survival.n_runs} staged survival runs`
        : "Using documented nominal and fault stress presets";
  const weibullNote =
    load.status !== "ready"
      ? "Checking weibull_summary.json"
      : weibull
        ? "weibull_summary.json staged"
        : "weibull_summary.json is not staged";

  function patch(next: Partial<ReuseKnobs>) {
    setKnobs((current) => ({ ...current, ...next }));
  }

  return (
    <main className="reuse-page" id="reading-main" aria-busy={load.status === "loading"}>
      <header className="reuse-head">
        <div className="reuse-head-bar">
          <div>
            <p className="reuse-kicker">Simulator</p>
            <h1>Reuse explorer</h1>
          </div>
          <div className="reuse-head-links">
            <a className="reuse-back" href="/simulator/faults" onClick={(event) => follow(event, "/simulator/faults")}>
              Fault matrix
            </a>
            <a className="reuse-back" href="/simulator" onClick={(event) => follow(event, "/simulator")}>
              Back to Simulator
            </a>
          </div>
        </div>
        <p className="reuse-lead">
          A fleet of {campaign.knobs.fleet} boosters flies up to 30 times under one controller. The
          same random draws feed three turnaround policies, so the survival curves, the failure
          counts, and the cost tradeoff can be compared on one campaign.
        </p>
      </header>

      <p className="reuse-meta">
        {survivalNote}. {weibullNote}. Seed {campaign.knobs.seed}. {ILLUSTRATIVE_LAB_LABEL}.
      </p>

      <section className="reuse-panel" aria-labelledby="reuse-controls-title">
        <h2 id="reuse-controls-title">Campaign knobs</h2>
        <p className="reuse-copy">
          TVC wear is gimbal-actuator damage that grows with gimbal travel. Structure fatigue is
          aero-bending damage that grows with the square of peak q·α. Shock and unrecovered faults
          are random losses that a refurbishment does not reset. Fixed-interval refurbishment
          resets the two wear-out modes every K flights. The residual gate inspects when cumulative
          wear crosses a threshold, with a detection recall and a false-alarm inspection cost.
        </p>
        <div className="reuse-tabs" role="tablist" aria-label="Fleet controller">
          {CONTROLLERS.map((item) => (
            <button
              key={item.id}
              type="button"
              role="tab"
              aria-selected={knobs.controller === item.id}
              className={knobs.controller === item.id ? "reuse-tab is-current" : "reuse-tab"}
              onClick={() => patch({ controller: item.id as ControllerId })}
            >
              {item.label}
            </button>
          ))}
        </div>
        <div className="reuse-knobs">
          <Slider
            id="reuse-k"
            label="Fixed interval K"
            value={knobs.intervalK}
            min={3}
            max={15}
            step={1}
            show={`${knobs.intervalK} flights`}
            onChange={(intervalK) => patch({ intervalK })}
          />
          <Slider
            id="reuse-gate"
            label="Residual-gate sensitivity"
            value={knobs.gateSensitivity}
            min={0.15}
            max={0.95}
            step={0.05}
            show={knobs.gateSensitivity.toFixed(2)}
            onChange={(gateSensitivity) => patch({ gateSensitivity })}
          />
          <Slider
            id="reuse-recall"
            label="Detection recall"
            value={knobs.detectionRecall}
            min={0.4}
            max={1}
            step={0.05}
            show={knobs.detectionRecall.toFixed(2)}
            onChange={(detectionRecall) => patch({ detectionRecall })}
          />
          <Slider
            id="reuse-tvc-beta"
            label="TVC wear shape β"
            value={knobs.tvcBetaMul}
            min={0.4}
            max={1.4}
            step={0.05}
            show={`${(campaign.knobs.weibull.tvc.beta * knobs.tvcBetaMul).toFixed(2)}`}
            onChange={(tvcBetaMul) => patch({ tvcBetaMul })}
          />
          <Slider
            id="reuse-tvc-eta"
            label="TVC wear scale η"
            value={knobs.tvcEtaMul}
            min={0.5}
            max={1.8}
            step={0.05}
            show={`${(campaign.knobs.weibull.tvc.eta * knobs.tvcEtaMul).toFixed(1)} flights`}
            onChange={(tvcEtaMul) => patch({ tvcEtaMul })}
          />
          <Slider
            id="reuse-struct-beta"
            label="Structure shape β"
            value={knobs.structureBetaMul}
            min={0.4}
            max={1.4}
            step={0.05}
            show={`${(campaign.knobs.weibull.structure.beta * knobs.structureBetaMul).toFixed(2)}`}
            onChange={(structureBetaMul) => patch({ structureBetaMul })}
          />
          <Slider
            id="reuse-struct-eta"
            label="Structure scale η"
            value={knobs.structureEtaMul}
            min={0.5}
            max={1.8}
            step={0.05}
            show={`${(campaign.knobs.weibull.structure.eta * knobs.structureEtaMul).toFixed(1)} flights`}
            onChange={(structureEtaMul) => patch({ structureEtaMul })}
          />
          <Slider
            id="reuse-cost-lov"
            label="LOV cost"
            value={knobs.costs.lov}
            min={20}
            max={200}
            step={5}
            show={String(knobs.costs.lov)}
            onChange={(lov) => patch({ costs: { ...knobs.costs, lov } })}
          />
          <Slider
            id="reuse-cost-refurb"
            label="Planned refurb cost"
            value={knobs.costs.plannedRefurb}
            min={1}
            max={12}
            step={0.5}
            show={String(knobs.costs.plannedRefurb)}
            onChange={(plannedRefurb) => patch({ costs: { ...knobs.costs, plannedRefurb } })}
          />
          <Slider
            id="reuse-cost-inspect"
            label="Unplanned inspection cost"
            value={knobs.costs.unplannedInspect}
            min={1}
            max={16}
            step={0.5}
            show={String(knobs.costs.unplannedInspect)}
            onChange={(unplannedInspect) => patch({ costs: { ...knobs.costs, unplannedInspect } })}
          />
        </div>
        <p className="reuse-note">
          Default Weibull values are β {ILLUSTRATIVE_WEIBULL.tvc.beta} / η {ILLUSTRATIVE_WEIBULL.tvc.eta}{" "}
          for TVC wear, β {ILLUSTRATIVE_WEIBULL.structure.beta} / η {ILLUSTRATIVE_WEIBULL.structure.eta}{" "}
          for structure fatigue, and β {ILLUSTRATIVE_WEIBULL.shock.beta} / η {ILLUSTRATIVE_WEIBULL.shock.eta}{" "}
          for shock. Default costs are LOV {ILLUSTRATIVE_COSTS.lov}, planned refurb{" "}
          {ILLUSTRATIVE_COSTS.plannedRefurb}, and unplanned inspection {ILLUSTRATIVE_COSTS.unplannedInspect}.
          These values are illustrative lab parameters (not SpaceX proprietary data).
        </p>
      </section>

      <section className="reuse-panel" aria-labelledby="reuse-survival-title">
        <h2 id="reuse-survival-title">Fleet survival</h2>
        <p className="reuse-copy">
          Each curve is the fraction of the fleet that is still flying after that flight. The dashed
          line is 90% survival, which is the B10 life where one booster in ten has already been lost.
        </p>
        <div className="reuse-chart">
          <ChartView option={survivalOption} />
        </div>
      </section>

      <section className="reuse-panel" aria-labelledby="reuse-modes-title">
        <h2 id="reuse-modes-title">Failure-mode breakdown</h2>
        <p className="reuse-copy">
          A booster is lost when any one competing mode reaches its limit. The bars count those
          losses as TVC wear, structure fatigue, or shock and unrecovered mid-flight faults.
        </p>
        <div className="reuse-chart">
          <ChartView option={failureOption} />
        </div>
      </section>

      <section className="reuse-panel" aria-labelledby="reuse-pareto-title">
        <h2 id="reuse-pareto-title">Cost and loss tradeoff</h2>
        <p className="reuse-copy">
          Each mark is one policy setting. The horizontal axis is losses per 100 flights, and the
          vertical axis is normalized cost per flight. The outlined marks are the current K and
          residual-gate settings, and the diamonds are the three active policies.
        </p>
        <div className="reuse-chart">
          <ChartView option={paretoOption} />
        </div>
      </section>

      <section className="reuse-panel" aria-labelledby="reuse-table-title">
        <h2 id="reuse-table-title">Policy comparison</h2>
        <div className="reuse-table-wrap">
          <table className="reuse-table">
            <thead>
              <tr>
                <th scope="col">Policy</th>
                <th scope="col">R@10</th>
                <th scope="col">R@20</th>
                <th scope="col">R@30</th>
                <th scope="col">LOV / 100</th>
                <th scope="col">Refurbs / 100</th>
                <th scope="col">False alarms / 100</th>
                <th scope="col">Cost / flight</th>
              </tr>
            </thead>
            <tbody>
              {POLICY_ORDER.map((policy) => {
                const metrics = campaign.policies[policy];
                return (
                  <tr key={policy}>
                    <th scope="row">{POLICY_LABEL[policy]}</th>
                    <td>{formatPct(metrics.r10)}</td>
                    <td>{formatPct(metrics.r20)}</td>
                    <td>{formatPct(metrics.r30)}</td>
                    <td>{formatNum(metrics.lovPer100Flights)}</td>
                    <td>{formatNum(metrics.refurbsPer100Flights)}</td>
                    <td>{formatNum(metrics.falseAlarmsPer100Flights)}</td>
                    <td>{formatNum(metrics.costPerFlight)}</td>
                  </tr>
                );
              })}
            </tbody>
          </table>
        </div>
      </section>

      <p className="reuse-footnote">
        This explorer uses illustrative lab parameters (not SpaceX proprietary data) until the campaign is paired with
        hardware or fleet data. Optional files `/lab-data/survival_runs.json` and
        `/lab-data/weibull_summary.json` replace the stress baselines and the Weibull defaults when
        they are staged, and the built-in presets stay in place when those files are absent.
      </p>
    </main>
  );
}
