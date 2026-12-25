# Icarus-S

The web workbench for Icarus, deployed at [icarus-arc.com](https://icarus-arc.com). Three connected workspaces: **Rocket Dynamics**, **Simulator**, and **Lab**.

## Rocket Dynamics (`/dynamics`)

Twelve chapters, 53 interactive scenes, one shared clock. Part I covers state, feedback loops, frequency response, gravity turns, vehicle dynamics, optimal descent, and propellant mechanics. Part II covers rocket reliability and physics of failure: structural loads, fatigue, Weibull analysis, fault-tree systems, and residual diagnostics.

Every scene pairs an interactive 3D stage with live ECharts plots, equations, and a tiered Q&A card graded by Grok. Clicking **Ask** opens an assistant over the scene that can inspect the active plot, move the simulation clock, or overlay additional channels.

Requests to `/api/tutor`, `/api/chat`, and `/api/flight` require a one-hour HttpOnly session cookie minted by `POST /api/session` after a Cloudflare Turnstile check (`ICARUS_SESSION_SECRET`). Rate limits and daily caps live in `src/allowance.ts`, enforced by the SQLite-backed `Gate` Durable Object (`worker/gate.ts`). Feedback posts to `POST /api/feedback` (stored in Supabase via a write-only role). Security headers (`CSP`, `X-Frame-Options`, `X-Content-Type-Options`, `Referrer-Policy`) are enforced identically on Worker responses and static assets (`public/_headers`, verified by `worker/parity.test.mjs`).

## Simulator (`/simulator`)

Live 6-DOF powered descent and landing console backed by the Fly.io C++ engine (`engine/` `IcarusStream`):
- **`/simulator`**: Earth hop, Moon divert, recorded orbital climb and hot belly-first entry, selectable controllers (`PID`, `LTV-MPC`, `SCvx`), mid-burn hardware fault injection (`thrust_drop`, `gimbal_stuck`, `gimbal_rate`, `cg_shift`), and 15-state MEKF navigation with configurable sensor noise and altimeter dropout.
- **`/simulator/faults`**: 207-run survival matrix and fault-onset vs. severity heatmaps with one-click deep links into live `/simulator` runs.
- **`/simulator/reuse`**: Deterministic 30-flight booster reuse & refurbishment explorer comparing run-to-failure, fixed-interval, and residual-gated policies.

## Lab (`/lab/*`)

Seven reliability engineering modules sharing a unified matte-aerospace dark shell (`src/lab/ui/`), React Query data fetching, D3/Sigma/ECharts visualizations, AG Grid Community tables (`LabDataGrid`), and a floating **Ask Icarus** assistant (`src/chat/LabChatDock.tsx`, `POST /api/chat` in `mode: "lab"`):

- **`/lab` (Flight Records)**: 668 private 1 Hz webcast telemetry entries (`GET /api/lab/flights` from D1, `GET /api/lab/flights/:id/series` from R2 with `ETag`/`304`): 620 Falcon 9 booster returns, 16 Starship flights (`IFT-1`–`Flight 16`), 20 New Shepard, 7 Electron, 3 New Glenn, 1 Firefly Alpha, and a 549-booster Falcon landing cloud.
- **`/lab/fleet` (Fleet Health)**: D3 booster reuse matrix, dynamic-pressure & Sutton-Graves thermal load proxies, interactive Miner damage & Weibull wear-out curves, ASDS vs. RTLS entry severity, plus empirical Falcon 9 Block 5 Kaplan-Meier survival and 2018–2026 turnaround cadence charts (`survival_study.json`).
- **`/lab/failures` (Failure Atlas)**: 2,853 GCAT & Launch Library 2 losses with a D3 zoomable sunburst, decade breakdown, AG Grid table, and floating forensic drawer backed by 97 primary-source investigation dossiers (`failure_atlas.json`, `forensic_lessons.json`).
- **`/lab/systems` (Fault Tree & DFMEA)**: Collapsible D3 32-event methalox fault tree (exact MOCUS cut sets, Birnbaum / Fussell-Vesely / RAW importance, common-cause β, fault injection) linked 1:1 with a 32-row Aerospace DFMEA.
- **`/lab/demrel` (DemRel)**: Clopper-Pearson zero-failure test sizing, Beta-Binomial updating, Crow-AMSAA growth curves (`public/data/demrel_history.json`), and qualification readiness matrix.
- **`/lab/materials` (Materials)**: D3 cryogenic-to-hot operating envelope (4 K–1,200 K), 24 cited alloys and composites (`materials.json`), LOX/H₂ compatibility & fracture toughness profiles (`materials_reliability_props.json`), and 7 NASA/SMC qualification standards (`qual_standards.json`).
- **`/lab/graph` (Reliability Graph)**: 5,548-entity / 17,843-relationship Launch Reliability Graph (`rpl_full.json`) rendered with Sigma + Graphology (ForceAtlas2 + community clustering), live search injection, shortest-path tracing, and floating inspector drawer.

Analytical Lab datasets are served through `GET /api/lab/datasets/:name` from R2 (`datasets/*`) with `ETag`/`304` revalidation and Cloudflare Access JWT gating on private rows and datasets.

## Run, Test & Deploy

```bash
cd sim
npm run dev          # local Vite + Cloudflare Worker at http://127.0.0.1:5174/
npm run test         # 190 unit & Worker API tests
npx tsc --noEmit     # strict TypeScript check
npm run build        # production client + Worker bundle
npm run build:rpl    # rebuild Launch Reliability Graph from local .cache/ extracts
```

Copy `.dev.vars.example` to `.dev.vars` and fill in `GROK_API_KEY`, `ICARUS_SESSION_SECRET`, `FLIGHT_TOKEN`, Turnstile keys, and Supabase keys for local chat, Q&A, feedback, and live landings. Set `LAB_DEV_BYPASS_AUTH=1` in `.dev.vars` only on local development machines to browse private D1/R2 Lab rows without an Access JWT.

To re-seed local D1 + R2 from `.cache/` exports: `python3 ../.cache/export_lab_fleet.py && node scripts/seed_lab_local.mjs --all`. `node scripts/smoke_dynamics.mjs --mobile-all` sweeps desktop and `390×844` mobile routes. Every push to `main` runs tests, typecheck, build, and Cloudflare Worker deployment via `.github/workflows/deploy.yml`.
