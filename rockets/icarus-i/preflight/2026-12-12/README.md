# Preflight, 12 December 2026

Snow Ranch, 9:00 to 16:00. The LUNAR calendar still lists this as a confirmed high-power launch, checked 2026-12-08.

Drill the H100W from 14 s to **8 s**. That is three steps on the UDDT, 6 seconds removed. The cloud sits between 7.8 and 8.3 s, which is the 8 s notch. The motor is bought at the field, and the UDDT ordered for the bench is late, so borrow a tool there and drill the motor once before the flight.

## What the cloud says

80 flights on a 6 ft rail and 80 on an 8 ft rail. Each flight draws the empty mass, the center of gravity, the rail angle, and the Saturday morning weather from the distributions in `case.json`. A draw outside the tolerance is thrown out. The motor on every one of these flights is drilled to 8 s.

| | 6 ft rail | 8 ft rail |
|---|---|---|
| Rail exit | 49.6 to 51.8 ft/s | 57.5 to 59.7 ft/s |
| Stability, once past about 100 ft/s | 1.15 to 1.43 cal | 1.15 to 1.41 cal |
| Optimum delay | 7.8 to 8.3 s | 7.9 to 8.3 s |
| Vertical speed at opening, 8 s delay | under 11 ft/s | under 11 ft/s |
| Vertical landing speed | 18.7 to 19.0 ft/s | 18.7 to 19.0 ft/s |
| Apogee | 1650 to 1820 ft | 1680 to 1820 ft |
| Drift | typically a few hundred feet, up to about 800 ft | similar |

All 160 flights clear the gates in `case.json`: rail exit above 45 ft/s, stability between 1 and 2 calibers, vertical landing under 20 ft/s, vertical opening under 30 ft/s.

The mean flight, 6 ft rail and the forecast means, opens at 4 ft/s vertical on an 8 s delay, at 60 ft/s vertical on a 10 s delay, and at 168 ft/s vertical if the 14 s delay is left alone. Apogee on that flight is 1753 ft.

## Weather used

Checked 2026-12-08 for 09:00 to 13:00 local.

Open-Meteo at the field (37.94828, -120.79439, elevation 93 m) has 43 F at 09:00 rising to 52 F at 13:00, wind 4.7 to 8.7 mph from about 310 degrees, surface pressure near 1009 hPa. Gusts are near 10 mph by 13:00. The NWS grid for that point (STO/60,36) calls the day sunny, a high near 50 F, and wind 2 to 6 mph from the northwest. The case uses the hourly window as the mean and leaves the tolerance wide enough to cover both.

The rail angle is not a forecast. It is 5 degrees off vertical, into the wind, plus or minus 5 degrees.

## How to read the charts

Open `charts.html`. The page loads Plotly from the network. The PNGs open offline.

`sensitivity.png` is the joint summary. Each cell is the Spearman rank correlation of one input with one result across all 160 flights. Rail length moves the exit speed. Center of gravity moves the stability. Rail angle and wind move the apogee, the drift, and the tenths of a second on the delay. Wind direction and pressure stay near zero. The landing column looks strong and the landing speed only spans about 18.7 to 19.0 ft/s, so that correlation does not change a call.

`factors.png` is the same sample as one line per flight, inputs on the left and results on the right. Brush it in `charts.html`. The static image crowds the labels.

The remaining panels are the gate margins, one box per rail, with every flight drawn next to the box. The 6 ft rail is the top row.

`optimum-delay.png` is the delay decision. The flights sit on the 8 s mark. Nothing in the cloud approaches 10 s.

`opening.png` is the vertical speed when the 8 s charge fires. The sideways speed at apogee is larger than this, because the rocket has arced. The vertical number is the one that zippers a tube.

`rail-exit.png` is why the heavier-than-catalog rocket still flies off a 6 ft rail. The dashed line is 45 ft/s.

`stability.png` is the margin after the rocket is past about 100 ft/s. The first fraction of a second, while it is still turning off the tilted rail, is not this number.

`apogee.png` is the altitude spread. `samples.csv` is every flight. `summary.json` is the same numbers in a table.

## Run it again

From `rockets/sim`, with OpenRocket installed:

```bash
.venv/bin/python -m hprsim ../icarus-i/preflight/2026-12-12/case.json
```

Change a mean, a standard deviation, or a tolerance in `case.json` and run that again. `rail_length.values` is the list of rails. Each one gets a full cloud.
