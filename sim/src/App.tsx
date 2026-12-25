import { lazy, Suspense, useEffect, useState } from "react";
import { ErrorBoundary } from "./ErrorBoundary";
import { TopBar } from "./TopBar";
import { isDynamicsPath, redirectForPath, sceneFromPath } from "./paths";
import { usePath, visit } from "./route";
import { setScene } from "./sceneStore";
import { FaultMatrixFallback } from "./pages/FaultMatrixShell";

const Landing = lazy(() => import("./Landing").then((mod) => ({ default: mod.Landing })));
const DynamicsModel = lazy(() => import("./pages/DynamicsModel").then((mod) => ({ default: mod.DynamicsModel })));
const CoastLook = lazy(() => import("./pages/CoastLook").then((mod) => ({ default: mod.CoastLook })));
const SimulatorPage = lazy(() => import("./pages/Simulator").then((mod) => ({ default: mod.SimulatorPage })));
const LabPage = lazy(() => import("./pages/Lab").then((mod) => ({ default: mod.LabPage })));
const FleetHealthPage = lazy(() => import("./pages/FleetHealth").then((mod) => ({ default: mod.FleetHealthPage })));
const FailureAtlasPage = lazy(() => import("./pages/FailureAtlas").then((mod) => ({ default: mod.FailureAtlasPage })));
const SystemsFaultTreePage = lazy(() =>
  import("./pages/SystemsFaultTree").then((mod) => ({ default: mod.SystemsFaultTreePage })),
);
const DemRelPlannerPage = lazy(() =>
  import("./pages/DemRelPlanner").then((mod) => ({ default: mod.DemRelPlannerPage })),
);
const MaterialsCatalogPage = lazy(() =>
  import("./pages/MaterialsCatalog").then((mod) => ({ default: mod.MaterialsCatalogPage })),
);
const RplGraphExplorerPage = lazy(() =>
  import("./pages/RplGraphExplorer").then((mod) => ({ default: mod.RplGraphExplorerPage })),
);
const FaultMatrixPage = lazy(() => import("./pages/FaultMatrix").then((mod) => ({ default: mod.FaultMatrixPage })));
const ReuseExplorerPage = lazy(() => import("./pages/ReuseExplorer").then((mod) => ({ default: mod.ReuseExplorerPage })));
const LabChatDock = lazy(() => import("./chat/LabChatDock").then((mod) => ({ default: mod.LabChatDock })));

function RouteFallback() {
  return (
    <p className="stage-fallback" role="status">
      Loading
    </p>
  );
}

export function App() {
  const path = usePath();
  const coast = path === "/simulator/coast";
  const faults = path === "/simulator/faults";
  const reuse = path === "/simulator/reuse";
  const fleet = path === "/lab/fleet";
  const atlas = path === "/lab/failures";
  const systems = path === "/lab/systems";
  const demrel = path === "/lab/demrel";
  const materials = path === "/lab/materials";
  const graph = path === "/lab/graph";
  const lab = path === "/lab" || fleet || atlas || systems || demrel || materials || graph;
  const simulator = path === "/simulator" || coast;
  const dynamics = !simulator && !faults && !reuse && !lab && (isDynamicsPath(path) || redirectForPath(path) !== null);
  const [asking, setAsking] = useState(false);

  useEffect(() => {
    const redirect = redirectForPath(path);
    if (redirect) {
      visit(redirect);
      return;
    }
    const sceneId = sceneFromPath(path);
    if (sceneId) setScene(sceneId);
  }, [path]);

  useEffect(() => {
    document.title = fleet
      ? "Icarus · Fleet health"
      : atlas
      ? "Icarus · Failure atlas"
      : systems
        ? "Icarus · Subsystem fault tree"
        : demrel
          ? "Icarus · Demonstrated reliability"
        : materials
          ? "Icarus · Rocket materials"
        : graph
          ? "Icarus · Launch reliability graph"
        : lab
          ? "Icarus · Lab"
        : faults
        ? "Icarus · Fault matrix"
        : reuse
          ? "Icarus · Reuse explorer"
          : simulator
            ? "Icarus · Simulator"
            : dynamics
              ? "Icarus · Rocket Dynamics"
              : "Icarus";
  }, [atlas, demrel, dynamics, faults, fleet, graph, lab, materials, reuse, simulator, systems]);

  const stage = dynamics || simulator;
  const interior = stage || lab || faults || reuse;

  const labPage = fleet
    ? "fleet"
    : atlas
      ? "failures"
      : systems
        ? "systems"
        : demrel
          ? "demrel"
          : materials
            ? "materials"
            : graph
              ? "graph"
              : "lab";

  return (
    <div className={interior ? "site" : "site is-cover"}>
      {lab || faults || reuse ? (
        <a className="skip-link" href="#reading-main">
          Skip to content
        </a>
      ) : null}
      <TopBar
        showAsk={dynamics || lab}
        current={lab ? "lab" : faults || reuse || simulator ? "simulator" : dynamics ? "dynamics" : ""}
        asking={asking}
        onAsk={() => setAsking((open) => !open)}
      />
      <ErrorBoundary resetKey={path}>
        <Suspense fallback={faults ? <FaultMatrixFallback /> : <RouteFallback />}>
          {fleet ? (
            <FleetHealthPage />
          ) : atlas ? (
            <FailureAtlasPage />
          ) : systems ? (
            <SystemsFaultTreePage />
          ) : demrel ? (
            <DemRelPlannerPage />
          ) : materials ? (
            <MaterialsCatalogPage />
          ) : graph ? (
            <RplGraphExplorerPage />
          ) : lab ? (
            <LabPage />
          ) : faults ? (
            <FaultMatrixPage />
          ) : reuse ? (
            <ReuseExplorerPage />
          ) : coast ? (
            <CoastLook />
          ) : simulator ? (
            <SimulatorPage />
          ) : dynamics ? (
            <DynamicsModel open={asking} onClose={() => setAsking(false)} />
          ) : (
            <Landing />
          )}
        </Suspense>
      </ErrorBoundary>
      {lab && asking ? (
        <Suspense fallback={null}>
          <LabChatDock open={asking} onClose={() => setAsking(false)} page={labPage} />
        </Suspense>
      ) : null}
    </div>
  );
}
