import { useMemo, useState } from "react";
import { ChartView } from "../ChartView";
import { pathForSceneId } from "../catalog";
import {
  betaPosterior,
  clopperPearsonLower,
  DEFAULT_QUAL_SUBSYSTEMS,
  failureTrialsOf,
  fitCrowAmsaa,
  formatPercent,
  formatReliability,
  MIL_HDBK_189C_URL,
  NASA_STD_5012_URL,
  PRIOR_PRESETS,
  priorById,
  PROGRAM_HISTORIES,
  programById,
  programCounts,
  requiredTests,
  seriesReliability,
  SMC_S_016_URL,
  type PriorPresetId,
  type ProgramHistory,
} from "../lab/demrel";
import { bayesianPosteriorOption, growthCurveOption, testSizingOption } from "../lab/demrelCharts";
import { follow } from "../route";

const DEFAULT_R = 0.99;
const DEFAULT_C = 0.9;
const DEFAULT_SUCCESSES = 22;
const DEFAULT_FAILURES = 0;

function growthSentence(program: ProgramHistory, beta: number, badge: string): string {
  if (badge === "No failures") {
    return `${program.shortName} has no unsuccessful flights in this cited sequence, so Crow-AMSAA has no failure times to fit and the growth shape stays undefined.`;
  }
  if (badge === "Improving") {
    return `${program.shortName} has Crow-AMSAA β = ${beta.toFixed(3)}. A growth shape below 1 means failures arrived more often early in the sequence, which is the test-analyze-and-fix pattern: later flights fail less often than the first ones.`;
  }
  if (badge === "Degrading") {
    return `${program.shortName} has Crow-AMSAA β = ${beta.toFixed(3)}. A growth shape above 1 means failures bunched toward the later flights, so the sequence is getting worse rather than settling.`;
  }
  return `${program.shortName} has Crow-AMSAA β = ${beta.toFixed(3)}. A growth shape near 1 means the failure intensity stayed roughly flat across the cited flights.`;
}

export function DemRelPlannerPage() {
  const [reliability, setReliability] = useState(DEFAULT_R);
  const [confidence, setConfidence] = useState(DEFAULT_C);
  const [successes, setSuccesses] = useState(DEFAULT_SUCCESSES);
  const [failures, setFailures] = useState(DEFAULT_FAILURES);
  const [priorId, setPriorId] = useState<PriorPresetId>("uniform");
  const [programId, setProgramId] = useState<ProgramHistory["id"]>("falcon9");
  const [completed, setCompleted] = useState<Record<string, number>>(() =>
    Object.fromEntries(DEFAULT_QUAL_SUBSYSTEMS.map((row) => [row.id, row.defaultCompleted])),
  );

  const prior = priorById(priorId);
  const program = programById(programId);
  const counts = programCounts(program.flights);
  const nZero = requiredTests(reliability, confidence, 0);
  const nOne = requiredTests(reliability, confidence, 1);
  const nTwo = requiredTests(reliability, confidence, 2);
  const trials = successes + failures;
  const frequentist = clopperPearsonLower(successes, trials, confidence);
  const posterior = betaPosterior(prior.alpha0, prior.beta0, successes, failures, confidence);
  const fit = useMemo(
    () => fitCrowAmsaa(failureTrialsOf(program.flights), program.flights.length),
    [program],
  );
  const sizingOption = useMemo(() => testSizingOption(reliability, confidence), [reliability, confidence]);
  const posteriorOption = useMemo(
    () =>
      bayesianPosteriorOption(
        prior.alpha0,
        prior.beta0,
        successes,
        failures,
        reliability,
        confidence,
        frequentist,
      ),
    [prior.alpha0, prior.beta0, successes, failures, reliability, confidence, frequentist],
  );
  const growthOption = useMemo(() => growthCurveOption(program.flights, fit), [program.flights, fit]);

  const qualRows = DEFAULT_QUAL_SUBSYSTEMS.map((row) => {
    const done = Math.max(0, Math.floor(completed[row.id] ?? row.defaultCompleted));
    const lcb = clopperPearsonLower(done, done, confidence);
    return { ...row, done, lcb, ready: done >= row.target };
  });
  const systemLcb = seriesReliability(qualRows.map((row) => row.lcb));
  const readyCount = qualRows.filter((row) => row.ready).length;

  function resetPlanner() {
    setReliability(DEFAULT_R);
    setConfidence(DEFAULT_C);
    setSuccesses(DEFAULT_SUCCESSES);
    setFailures(DEFAULT_FAILURES);
    setPriorId("uniform");
    setProgramId("falcon9");
    setCompleted(Object.fromEntries(DEFAULT_QUAL_SUBSYSTEMS.map((row) => [row.id, row.defaultCompleted])));
  }

  return (
    <main className="dr-page" id="reading-main">
      <header className="dr-head">
        <p className="dr-kicker">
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
          <a href="/lab/materials" onClick={(event) => follow(event, "/lab/materials")}>
            Rocket materials
          </a>
          {" · "}
          <a href="/lab/graph" onClick={(event) => follow(event, "/lab/graph")}>
            Reliability physics library
          </a>
          {" · "}
          <a href="/simulator/reuse" onClick={(event) => follow(event, "/simulator/reuse")}>
            Reuse explorer
          </a>
        </p>
        <h1>Demonstrated reliability</h1>
        <p className="dr-lead">
          Demonstrated reliability is the reliability a test campaign has actually shown, at a stated confidence. If a
          hot-fire, a cycle, or a flight can only succeed or fail, a run of n tests with k failures tells you how high
          the reliability can be claimed. Raising the target reliability or the confidence raises the number of tests
          you still need.
        </p>
        <p className="dr-note">
          The binomial and Beta numbers on this page are exact teaching calculations. Qualification targets in the
          readiness matrix are labeled lab defaults. Flight outcomes come from GCAT LaunchCode, with recovery notes
          from the local failure atlas.
        </p>
      </header>

      <section className="dr-kpis" aria-label="Demonstrated reliability readings">
        <p>
          <strong>{nZero}</strong> zero-failure tests
        </p>
        <p>
          <strong>{formatReliability(frequentist)}</strong> frequentist LCB
        </p>
        <p>
          <strong>{formatReliability(posterior.lowerCredibleBound)}</strong> Bayesian LCB
        </p>
        <p>
          <strong>{fit.failures === 0 ? "n/a" : fit.beta.toFixed(3)}</strong> Crow-AMSAA β
        </p>
        <p>
          <strong>{fit.badge}</strong>
        </p>
      </section>

      <section className="dr-section" aria-labelledby="dr-sizing-title">
        <h2 id="dr-sizing-title">Test sizing and Bayesian updating</h2>
        <p className="dr-note">
          Target reliability R is the success probability you want to claim. Confidence C is how sure you want to be
          that the claim is not an accident of a short run. With zero failures, the smallest n is the ceiling of
          ln(1 − C) / ln(R). Allowing one or two failures raises n, because those failures have to be paid for with
          extra successes.
        </p>
        <div className="dr-toolbar">
          <label className="dr-slider">
            <span>Target reliability R {reliability.toFixed(3)}</span>
            <input
              type="range"
              min={0.8}
              max={0.999}
              step={0.001}
              value={reliability}
              aria-label="Target reliability"
              onChange={(event) => setReliability(Number(event.target.value))}
            />
          </label>
          <label className="dr-slider">
            <span>Confidence C {confidence.toFixed(2)}</span>
            <input
              type="range"
              min={0.5}
              max={0.99}
              step={0.01}
              value={confidence}
              aria-label="Confidence"
              onChange={(event) => setConfidence(Number(event.target.value))}
            />
          </label>
          <label className="dr-slider">
            <span>Observed successes {successes}</span>
            <input
              type="range"
              min={0}
              max={400}
              step={1}
              value={successes}
              aria-label="Observed successes"
              onChange={(event) => setSuccesses(Number(event.target.value))}
            />
          </label>
          <label className="dr-slider">
            <span>Observed failures {failures}</span>
            <input
              type="range"
              min={0}
              max={40}
              step={1}
              value={failures}
              aria-label="Observed failures"
              onChange={(event) => setFailures(Number(event.target.value))}
            />
          </label>
        </div>
        <div className="dr-presets" role="group" aria-label="Prior preset">
          {PRIOR_PRESETS.map((preset) => (
            <button
              key={preset.id}
              type="button"
              className={preset.id === priorId ? "dr-preset is-current" : "dr-preset"}
              onClick={() => setPriorId(preset.id)}
            >
              {preset.label}
            </button>
          ))}
          <button type="button" className="dr-reset" onClick={resetPlanner}>
            Reset planner
          </button>
        </div>
        <p className="dr-note">{prior.note}</p>
        <p className="dr-note">
          At R = {reliability.toFixed(3)} and C = {confidence.toFixed(2)}, the campaign needs {nZero} tests with no
          failures, {nOne} tests with at most one failure, or {nTwo} tests with at most two failures. After {successes}{" "}
          successes and {failures} failures, the Clopper-Pearson lower bound is {formatPercent(frequentist)}. The{" "}
          {prior.label} posterior mean is {formatPercent(posterior.mean)}, and the Bayesian lower credible bound is{" "}
          {formatPercent(posterior.lowerCredibleBound)}.
        </p>
        <div className="dr-charts">
          <div className="dr-chart">
            <p className="dr-chart-label">Required tests n versus target reliability R</p>
            <ChartView option={sizingOption} />
          </div>
          <div className="dr-chart">
            <p className="dr-chart-label">Prior and posterior reliability density</p>
            <ChartView option={posteriorOption} />
          </div>
        </div>
      </section>

      <section className="dr-section" aria-labelledby="dr-growth-title">
        <h2 id="dr-growth-title">Real rocket reliability growth</h2>
        <p className="dr-note">
          Crow-AMSAA, also called the Duane model in cumulative form, treats failures as a process whose intensity
          can fall as design fixes land. The growth shape β is fit from the flight numbers of the unsuccessful
          flights. MIL-HDBK-189C is the public reliability-growth handbook for that test-analyze-and-fix loop.
        </p>
        <div className="dr-presets" role="group" aria-label="Rocket program">
          {PROGRAM_HISTORIES.map((item) => (
            <button
              key={item.id}
              type="button"
              className={item.id === programId ? "dr-preset is-current" : "dr-preset"}
              onClick={() => setProgramId(item.id)}
            >
              {item.name}
            </button>
          ))}
        </div>
        <p className="dr-note">{growthSentence(program, fit.beta, fit.badge)}</p>
        <p className="dr-note">
          {program.shortName} in this extract: {counts.trials} flights, {counts.successes} successes, {counts.failures}{" "}
          non-successes. {program.scopeNote}
        </p>
        <div className="dr-chart dr-chart-wide">
          <p className="dr-chart-label">Cumulative success and Crow-AMSAA intensity</p>
          <ChartView option={growthOption} />
        </div>
        <p className="dr-cite">
          {program.sourceNote}{" "}
          <a href={MIL_HDBK_189C_URL} target="_blank" rel="noreferrer">
            MIL-HDBK-189C
          </a>
        </p>
        <div className="dr-table-wrap">
          <table className="dr-table">
            <thead>
              <tr>
                <th scope="col">n</th>
                <th scope="col">Date</th>
                <th scope="col">Flight</th>
                <th scope="col">GCAT</th>
                <th scope="col">LaunchCode</th>
                <th scope="col">Outcome</th>
                <th scope="col">Note</th>
              </tr>
            </thead>
            <tbody>
              {(program.flights.length > 40
                ? program.flights.filter((flight) => !flight.success || flight.n <= 20)
                : program.flights
              ).map((flight) => (
                <tr key={`${program.id}-${flight.launchTag}`} className={flight.success ? undefined : "is-fail"}>
                  <td>{flight.n}</td>
                  <td>{flight.date}</td>
                  <th scope="row">{flight.flight}</th>
                  <td>{flight.launchTag}</td>
                  <td>{flight.launchCode}</td>
                  <td>{flight.success ? "success" : "non-success"}</td>
                  <td>{flight.note || "none"}</td>
                </tr>
              ))}
            </tbody>
          </table>
        </div>
        {program.flights.length > 40 ? (
          <p className="dr-note">
            The table shows the first 20 flights and every non-success. The chart uses the full cited sequence of{" "}
            {program.flights.length} flights.
          </p>
        ) : null}
      </section>

      <section className="dr-section" aria-labelledby="dr-qual-title">
        <h2 id="dr-qual-title">Qualification readiness matrix</h2>
        <p className="dr-note">
          Each row is one rocket subsystem and the qualification test that stands in for its flight life. Completed
          tests are treated as successful demonstrations with zero failures, so the demonstrated lower bound is the
          Clopper-Pearson bound after that many successes. The program roll-up is the series product of those bounds,
          the same weakest-link idea as the series-chain scene.
        </p>
        <p className="dr-cite">
          Public standards cited here:{" "}
          <a href={NASA_STD_5012_URL} target="_blank" rel="noreferrer">
            NASA-STD-5012
          </a>
          {", "}
          <a href={SMC_S_016_URL} target="_blank" rel="noreferrer">
            SMC-S-016
          </a>
          {", "}
          <a href={MIL_HDBK_189C_URL} target="_blank" rel="noreferrer">
            MIL-HDBK-189C
          </a>
          . Targets and completed counts start as teaching defaults.
        </p>
        <div className="dr-kpis" aria-label="Qualification roll-up">
          <p>
            <strong>
              {readyCount}/{qualRows.length}
            </strong>{" "}
            subsystems at target
          </p>
          <p>
            <strong>{formatReliability(systemLcb)}</strong> series LCB
          </p>
        </div>
        <div className="dr-qual">
          {qualRows.map((row) => {
            const scenePath = pathForSceneId(row.dynamicsSceneId);
            return (
              <article key={row.id} className={row.ready ? "dr-card is-ready" : "dr-card"}>
                <h3>{row.name}</h3>
                <p className="dr-card-meta">
                  {row.testType} · {row.done}/{row.target} {row.unit}
                </p>
                <p>{row.explanation}</p>
                <p className="dr-card-meta">{row.standardNote}</p>
                <label className="dr-slider">
                  <span>
                    Completed {row.unit} {row.done}
                  </span>
                  <input
                    type="range"
                    min={0}
                    max={Math.max(row.target * 2, 12)}
                    step={1}
                    value={row.done}
                    aria-label={`${row.name} completed tests`}
                    onChange={(event) =>
                      setCompleted((current) => ({ ...current, [row.id]: Number(event.target.value) }))
                    }
                  />
                </label>
                <p className="dr-card-meta">
                  Demonstrated LCB {formatReliability(row.lcb)} at C = {confidence.toFixed(2)}
                </p>
                <p className="dr-card-links">
                  <a href={scenePath} onClick={(event) => follow(event, scenePath)}>
                    Dynamics scene
                  </a>
                  {" · "}
                  <a href={row.labPath} onClick={(event) => follow(event, row.labPath)}>
                    Subsystem fault tree
                  </a>
                </p>
              </article>
            );
          })}
        </div>
      </section>
    </main>
  );
}
