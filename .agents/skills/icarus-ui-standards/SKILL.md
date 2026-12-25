---
name: icarus-ui-standards
description: Authoritative frontend design system, visual hierarchy, visualization stack, and UX conventions for all Icarus-S UI work (both Antigravity and Grok worker agents).
---

# Icarus-S Frontend Design & Visualization Standards

Read this skill before designing, refactoring, or adding any UI surface under `sim/`. Every page in Icarus-S must feel like one cohesive, modern aerospace mission-control & reliability workbench — never hand-rolled 90s HTML, never prose-heavy documentation pages.

---

## 1. Core UX Principles (Non-Negotiable)

1. **Show visually first — zero prose walls**:
   - Lead immediately with the interactive visualization, 3D stage, or cockpit telemetry workspace **above the fold**.
   - Keep page headers to **one crisp `<h1>` + at most one concise subtitle line**.
   - Move methodology, formulas, data caveats, and citations into **`<InfoTip>` `(i)` Radix popovers** (`sim/src/lab/ui/LabPrimitives.tsx`) so users get rich information-on-demand without screen clutter.
2. **Peel the onion (layered progressive disclosure)**:
   - Layer 1: Inviting, high-signal full-bleed visual (WebGL graph, D3 fault tree, D3 zoomable sunburst, D3 thermal envelope, or cockpit telemetry stage).
   - Layer 2: Instant hover tooltips / spotlighting (dimming unrelated elements, revealing exact numbers).
   - Layer 3: Click-to-inspect **floating overlay drawer** on the right edge with deep metrics, source citations, and cross-module links.
3. **Zero layout shifts on interaction**:
   - Clicking a node, table row, filter popover, or info icon MUST **never** resize, reflow, or jump the main visualization canvas or surrounding grid.
   - Detail inspectors for full-bleed visuals and tables MUST be **floating right-hand overlay drawers** (`position: absolute` / `fixed` over the right edge with backdrop blur, `overscroll-behavior: contain`, and an explicit close `×` button + `Escape` key handler) so tables span 100% width with zero dead vertical black void.
   - **Zero dead vertical space / balanced pane heights**: Never cap a sidebar list (`max-h-[460px]`) or chart (`16.5rem`) beside a taller column so it leaves an empty black void underneath. Make side-by-side panes stretch to match (`flex-1` charts, `lg:max-h-[calc(100dvh-5rem)]` sticky rails).
4. **Full-interconnection graph UX (`/lab/graph` — Launch Reliability Graph)**:
   - Never use `"Reliability Physics Library"`, `"RPL"`, or `"ART"` in user-facing UI or chat text — use `"Launch Reliability Graph"` (nav tab: `"Reliability Graph"`).
   - Render a fast connected top-hub neighborhood (`sigma` + `graphology`) with real-time live search injection and an optional full-network toggle.
   - Clicking a node highlights its connections and opens the floating right-hand inspector drawer without changing the graph layout.
   - Dragging a single node moves **only that node** — neighboring nodes stay still.
   - Provide a **Color Scheme toggle** (`Clusters` vs. `Categories`) paired with a live bottom legend bar (showing top named clusters or active categories) and an info tooltip.
5. **Engineering-first language (zero software/algorithm jargon)**:
   - Never expose implementation or graph-algorithm jargon to aerospace engineers: no `"WebGL"`, `"Louvain"`, `"Graphology"`, `"ForceAtlas2"`, `"D3"`, `"React Query"`, `"Brandes"`, `"BFS"`, or internal design slogans like `"Peel the onion"` in visible UI text.
   - Use clear engineering nouns: `"Rocket Family"` (not `"Family"`), `"Launch Site"` (not `"Site"`), `"Vehicle Variant"` (not `"Vehicle"`), `"Telemetry Flight"`, `"Booster Serial"`, `"Clusters"`, `"Categories"`, and normalized `"Bridge Score (0–100)"` (not raw unbounded `"Betweenness"`).
   - Every table cell, badge, and legend MUST pass raw tokens through `humanizeToken()` (from `sim/src/lab/ui`). Never render literal `"null"`, `"U"`, or raw `snake_case` identifiers (`fault_event`, `S1_TRACKED_TO_TOUCHDOWN`) in user-facing UI. Use `—` for honest missing values.
6. **Zero clipped columns or overlapping chart labels**:
   - Every ECharts plot must set `axisLabel: { hideOverlap: true }`, generous `grid` margins, and non-overlapping legend placement (`bottom: 0` or dedicated header).
   - Every table must sit inside `.ls-table-wrap` (`overflow-x: auto`) with clean column widths so no column clips mid-word on desktop (`1440×900`) or mobile (`390×844`).

---

## 2. Approved Tech Stack

- **Framework & Data**: React 19, TypeScript, **Tailwind CSS v4** (`@tailwindcss/vite`), **`@tanstack/react-query`** for all async `/api/lab/*` and `/lab-data/*` fetches (with caching & zero flicker), **Radix UI** (`@radix-ui/react-popover`, `@radix-ui/react-tooltip`, `@radix-ui/react-tabs`), **Lucide React** icons.
- **Large Network / Knowledge Graphs**: **`sigma`** (WebGL rendering + Canvas2D hover labels) + **`graphology`** + **`graphology-layout-forceatlas2`** + **`graphology-communities-louvain`** + **`d3`** (`hsl`, `randomLcg` for seeded cluster palettes).
- **Bespoke Hierarchical / Interactive Visuals**: **`d3` v7** (`d3-hierarchy`, `d3-tree`, `d3-partition`, `d3-arc`, `d3-zoom`, `d3-transition`, `d3-scale`) for interactive Fault Trees, Zoomable Sunbursts, Fleet Reuse Matrices, and Thermal Operating Envelopes.
- **Data Tables**: **`ag-grid-react` + `ag-grid-community`** (MIT free tier) via the shared dark-themed `<LabDataGrid>` wrapper (`sim/src/lab/ui/LabDataGrid.tsx`). Never write new raw HTML `<table>` elements for multi-column Lab datasets.
- **Standard Quantitative Plots**: **`echarts` v6** (`ChartView`) for time-series telemetry, multi-flight overlays, scatter clouds, Bayesian PDFs, Crow-AMSAA growth curves, and strength-vs-temperature curves.
- **3D Stages (Frozen Aesthetics)**: Three.js / React Three Fiber (`Dynamics`, `Simulator`, `Landing`) — never alter frozen 3D visual aesthetics or C++ solver tolerances.

---

## 3. Unified Icarus Theme & Visual Tokens

All Lab pages MUST use the shared `<LabShell>` and primitives from `sim/src/lab/ui/` and adhere to the unified matte-aerospace dark palette:

- **Surfaces**:
  - Canvas / App Background: `#080a0e` (`--lab-bg`)
  - Primary Surface / Card: `#10141b` (`--lab-surface`)
  - Elevated / Active Control: `#161b24` (`--lab-surface-raised`)
  - Floating Glass HUD / Drawer: `rgba(16, 20, 27, 0.88)` + `backdrop-filter: blur(14px)`
- **Borders**: Subtle `1px solid rgba(245, 245, 245, 0.11)` (`--lab-border`), elevated `rgba(245, 245, 245, 0.22)` (`--lab-border-strong`).
- **Semantic Accents** (one color = one meaning):
  - Accent / Telemetry / Active: `#5cb8e4` (`--accent`)
  - Warning / Path Highlight / Plume: `#e2a43a` (`--lab-warn`)
  - Nominal / Ready / Success: `#34d399` (`--lab-nominal`)
  - Critical / Fault / Failure: `#f87171` (`--lab-critical`)
- **Typography**:
  - UI & Headings: `Barlow` (`--sans`), crisp weight hierarchy (`600` headings, `400–500` body).
  - Numbers, KPIs, Axes, Coordinates, Badges: `Fragment Mono` (`--mono`) with **`font-variant-numeric: tabular-nums`** on every numeric readout and table column.
- **Controls & Accessibility**:
  - Never use unstyled native blue `<input type="range">` or native blue checkboxes — use `<LabSlider>`, `<SegmentedControl>`, and styled dark toggles/selects.
  - Wrap hover effects in `@media (hover: hover)` and press scale (`0.96`) in `@media (prefers-reduced-motion: no-preference)`.
  - Every icon-only button needs `aria-label` and visible `:focus-visible` ring. Mobile inputs use `font-size: 16px` to prevent iOS zoom.

---

## 4. Mandatory Verification Gate (Before Marking Any UI Task Done)

1. `cd sim && npm run test` (all unit tests pass, 0 failed)
2. `cd sim && npx tsc --noEmit` (0 TypeScript errors)
3. `cd sim && npm run build` (verify lazy chunk sizes; `vendor-d3`, `vendor-sigma`, `vendor-echarts`, `vendor-three` stay isolated from main index & Worker)
4. **Live Visual Verification**: Inspect the rendered page at desktop (`1440×900`) and mobile (`390×844`) — confirm zero layout shift on click, zero overlapping labels, zero clipped tables, zero horizontal overflow, and genuine "mission-control" first impression.
