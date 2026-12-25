# Icarus

Icarus is my study of rockets and launch-vehicle reliability: an interactive web workbench with a 6-DOF C++ landing engine, 53 interactive lessons on dynamics and reliability, a multi-module flight & reliability Lab, and physical high-power rocket flights.

## Icarus-I
**Icarus-I** ([rockets/](rockets/)) is the first physical airframe, a LOC IV flown for Level 1 at Snow Ranch on 12 December 2026 on an H100W. High-Power Rocketry Level 1 certification was successfully completed.

<table>
  <tr>
    <td align="center" width="50%">
      <img src="rockets/icarus-i/photos/02-l1-flight/01-icarus-i-snow-ranch.jpg" alt="Icarus-I at Snow Ranch before its Level 1 certification flight" width="420"/>
    </td>
    <td align="center" width="50%">
      <video src="https://github.com/user-attachments/assets/cd47d929-1031-4205-9d0b-78c7b2cc7b7b" width="420" controls></video>
    </td>
  </tr>
</table>

Flight 1 at Snow Ranch on an H100W-14A (8 s delay), 1617 g at liftoff, recovered intact. Flight 2 adds a LOC `EB-390` electronics bay and passive Blue Raven 2 flight computer for hardware-to-simulation trajectory correlation.

## Icarus-S
**Icarus-S** ([sim/](sim/)) is the web workbench at [icarus-arc.com](https://icarus-arc.com). It has three parts:

- **Rocket Dynamics** (`/dynamics`): 12 chapters (53 interactive scenes) covering dynamics, guidance, control, propellant mechanics, structural loads, fatigue, Weibull analysis, fault-tree systems, and diagnostics — paired with an interactive Q&A and Ask assistant.
- **Simulator** (`/simulator`, `/simulator/faults`, `/simulator/reuse`): Live 6-DOF powered descent and landing console (`PID`, `LTV-MPC`, `SCvx`) with Earth hop, Moon divert, orbital climb and hot return, mid-burn hardware fault injection, 15-state MEKF navigation residuals, a 207-run survival matrix, and a 30-flight booster reuse & turnaround policy explorer.
- **Lab** (`/lab/*`): Seven interconnected launch-vehicle reliability modules backed by Cloudflare D1/R2 and a cross-domain **Ask Icarus** assistant:
  - **Flight Records** (`/lab`): 1 Hz webcast telemetry across 620 Falcon 9 booster returns, 16 Starship flights (`IFT-1`–`Flight 16`), New Shepard, Electron, New Glenn, and Firefly Alpha, plus a 549-booster Falcon landing cloud.
  - **Fleet Health** (`/lab/fleet`): Booster reuse fatigue matrix, entry peak-q and Sutton-Graves thermal load proxies, ASDS vs. RTLS entry severity, and an empirical Falcon 9 Block 5 right-censored Kaplan-Meier / Weibull survival and turnaround cadence study (2018–2026).
  - **Failure Atlas** (`/lab/failures`): 2,853 historical launch, pad, and recovery losses from GCAT and Launch Library 2 with a zoomable sunburst breakdown and 97 verified primary-source forensic mishap dossiers (root-cause chains, corrective actions, and fault-tree links).
  - **Fault Tree & DFMEA** (`/lab/systems`): Collapsible 32-event reusable methalox booster and engine fault tree (exact minimal cut sets, Birnbaum / Fussell-Vesely / RAW importance, common-cause β, fault injection) linked 1:1 with a 32-row Aerospace DFMEA.
  - **DemRel** (`/lab/demrel`): Clopper-Pearson zero-failure test sizing, Beta-Binomial updating, Crow-AMSAA reliability growth on Falcon 9, Starship, and Electron, and a qualification readiness matrix.
  - **Rocket Materials** (`/lab/materials`): 24 cited aerospace alloys and composites across 4 K–1,200 K with LOX impact compatibility, hydrogen embrittlement susceptibility, fracture toughness, and 7 NASA/SMC qualification standards.
  - **Launch Reliability Graph** (`/lab/graph`): Interactive 5,548-entity engineering network linking launches, vehicles, launch sites, boosters, telemetry flights, subsystems, fault events, materials, mishaps, and qualification standards with live search and shortest-path tracing.

<p align="center">
  <img src="sim/images/simulator-moon-divert.jpg" alt="Icarus-S Simulator running a lunar MPC divert from 280 m altitude onto the landing pad" width="900"/>
</p>

Moon divert in Simulator using MPC from 280 m.

**The engine** ([engine/](engine/)) is a C++ simulation of powered descent. The default plant is six degrees of freedom: position, velocity, a quaternion, body rates, and fuel, with thrust through a gimbal, mid-burn fault injection, and a 15-state MEKF navigation filter. PID, MPC, and SCvx fly the landing, and `IcarusStream` writes each sample as the flight runs. Landing is the hardest part because the rocket is lightest right at touchdown, and the hover loop goes unstable if you stay in it too long.

<p align="center">
  <img src="engine/images/trajectory_pid_3dof.png" alt="3-DOF powered descent from 300 m onto a drifting pad" width="900"/>
</p>

The picture is the earlier three-degree-of-freedom cascade PID landing from 300 m with wind and a drifting pad. As the tank burns down, the same thrust produces more acceleration near the ground.

<p align="center">
  <img src="engine/images/icarus-architecture.png" alt="Guidance, control, and dynamics for the 3-DOF landing" width="900"/>
</p>

Guidance turns position error into a target velocity, control turns velocity error into thrust, and dynamics integrates gravity, drag, and changing mass.
