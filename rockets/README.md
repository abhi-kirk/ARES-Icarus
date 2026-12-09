# Rockets

Icarus-I is a LOC IV, flown as a Level 1 cert at Snow Ranch on 12 December 2026. Drill the H100W from 14 s to 8 s.

The packed rocket is 1344 g with the center of gravity 29.2 inches from the nose. The charts are a Monte Carlo of 160 flights: each one draws mass, center of gravity, rail angle, wind, and Saturday morning weather inside the stated tolerances, once on a 6 ft rail and once on an 8 ft rail. The bench record is [icarus-i/](icarus-i/). The run is [sim/](sim/). The full pack is [preflight/2026-12-12/](icarus-i/preflight/2026-12-12/).

## What moves the flight

Rail length sets the exit speed. Center of gravity sets the stability. Rail angle and wind set the apogee, the drift, and the tenths of a second on the delay. Wind direction and pressure do not show up. Landing speed only spans 18.7 to 19.0 ft/s.

![Spearman correlation of each Monte Carlo input with each flight result](icarus-i/preflight/2026-12-12/sensitivity.png)

## Delay

Every flight wants 7.8 to 8.3 s. That is the 8 s notch. A 10 s delay opens near 60 ft/s vertical. The motor as shipped, 14 s, opens near 168 ft/s vertical.

![Optimum delay for the 6 ft and 8 ft rails](icarus-i/preflight/2026-12-12/optimum-delay.png)

![Vertical speed at chute opening with an 8 s delay](icarus-i/preflight/2026-12-12/opening.png)

## Off the rail

On the 6 ft rail the exit speed is 49.6 to 51.8 ft/s. Stability, once the rocket is past about 100 ft/s, is 1.15 to 1.43 calibers. Apogee is about 1750 ft. An 8 ft rail leaves faster and does not move the delay.

![Rail-exit speed against the 45 ft/s line](icarus-i/preflight/2026-12-12/rail-exit.png)

![Stability during the burn](icarus-i/preflight/2026-12-12/stability.png)

![Apogee](icarus-i/preflight/2026-12-12/apogee.png)

The same flights as one line each, for brushing a single axis, are in [charts.html](icarus-i/preflight/2026-12-12/charts.html).
