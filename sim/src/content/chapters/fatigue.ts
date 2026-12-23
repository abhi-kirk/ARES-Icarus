import { plain } from "../helpers";
import type { Reading } from "../types";

export const FATIGUE_READING = {
  fatSN: {
    threads: [
      plain(
        "Each flight spends a share of life",
        ["A higher cyclic stress shortens the life", "Life consumed is flights flown divided by flights to failure"],
        [
          "A tank, a bracket, or a weld can survive one hard flight and still fail after many flights, because each cycle opens a little more damage. [The S-N curve is the plot of stress against cycles to failure](https://en.wikipedia.org/wiki/Fatigue_(material)).",
          "The cyclic stress on a booster is set by the peaks of streamed $q\\alpha$ and $g_{\\mathrm{axial}}$ on that flight. Drag the specimen to change the flight peak stress, and watch how much faster the life is used.",
        ],
      ),
      {
        id: "basquin",
        title: "Life falls as a power of stress",
        focus: ["N = 1000 (140/S)^b", "At 140 MPa and b = 4 the life is 1000 flights", "A 29% stress rise uses life about 2.7 times faster"],
        segments: [
          {
            kind: "look",
            text: "The dogbone coupon sits in the jaws and stretches in tension. At 140 MPa and slope 4 the life is 1000 flights, so 100 flights use 10% of that life. The pale dashed line is that 140 MPa baseline. Raise the stress to 180 MPa and the sky-blue damage climbs about 2.7 times faster.",
          },
          {
            kind: "relation",
            tex: String.raw`N(S) = 1000 \left(\frac{140}{S}\right)^{b}`,
            stake: "Basquin's law says the flights to failure $N$ fall as a power of the cyclic stress $S$. At 140 MPa the life is 1000 flights for any slope. The Slope knob is the exponent $b$: a larger $b$ makes the same stress rise more expensive.",
            gloss: String.raw`$S$ is the Stress knob, 80 to 220 MPa.
$b$ is the Slope knob, 2.5 to 6.0, default 4.
$N$ is flights to 100% life consumed.
The pale line at 100% is failure.`,
          },
          {
            kind: "contrast",
            tex: String.raw`\frac{N(140)}{N(180)} = \left(\frac{180}{140}\right)^{4} \approx 2.73`,
            stake: "With $b = 4$, raising stress from 140 MPa to 180 MPa is a 29% rise, and the damage rate grows by $(180/140)^4 \\approx 2.73$. At 200 MPa the life is 240 flights, because $(140/200)^4 \\times 1000 = 240$.",
          },
          {
            kind: "trace",
            text: "Set Stress to 200 MPa and Slope to 4. Life N reads 240 flights, and after 100 flights the Used readout is 41.7%. The Ratio readout is $(200/140)^4 = 4.16$, which is how many times faster this flight spends life than the 140 MPa baseline.",
          },
        ],
      },
    ],
  },
  fatMiner: {
    threads: [
      plain(
        "Hard flights spend more life",
        ["Miner adds each flight as a fraction of the life at that stress", "Failure is when the sum reaches 1"],
        [
          "A fleet history is not one stress. Some flights are gentle and some are gusty, and each one spends a different share of life. [Miner's rule adds those shares](https://en.wikipedia.org/wiki/Palmgren%E2%80%93Miner_rule) and calls the part failed when the sum reaches 1.",
          "A hard landing is a flight whose streamed $q\\alpha$ and gimbal travel both ran high. Drag the specimen to change how many of those hard flights sit in the 20-flight history.",
        ],
      ),
      {
        id: "miner",
        title: "Each flight is one over N",
        focus: ["D = Σ n_i / N_i", "A hard flight at 160 MPa equals 6.55 nominal flights", "D = 1 is failure"],
        segments: [
          {
            kind: "look",
            text: "The sky-blue staircase steps up once per flight. With no hard flights, 20 nominal flights leave D at 0.20. The default history has 2 hard landings at 160 MPa, and D after 20 flights is 0.311. The pale dashed line is the all-nominal baseline t/100.",
          },
          {
            kind: "relation",
            tex: String.raw`D = \sum_i \frac{n_i}{N_i},\qquad N(S) = 100 \left(\frac{100}{S}\right)^{4}`,
            stake: "Miner counts a flight at stress $S$ as $1/N(S)$ of life. Nominal flights at 100 MPa have $N = 100$, so each one adds 0.01. A hard flight at 160 MPa has $N \\approx 15.26$, so it adds about 0.0655, which is 6.55 nominal flights of damage in one step.",
            gloss: String.raw`$D$ is cumulative damage, and failure is $D = 1$.
The Hard knob is how many of the 20 flights are hard landings.
The Hard S knob is the peak stress on those hard flights.
The pale horizontal line is $D = 1$.`,
          },
          {
            kind: "trace",
            text: "Set Hard to 10 and Hard S to 200 MPa. Each hard flight now spends $1/6.25 = 0.16$ of life, ten of them plus ten nominal flights push D to 1.70, and the Status readout says Failed. Two hard flights at 160 MPa stay well under 1, which is why a mixed history can still be flyable.",
          },
        ],
      },
    ],
  },
  fatMargin: {
    threads: [
      plain(
        "Scatter eats a safety factor",
        ["Load and strength are both spreads, not single numbers", "Failure lives in the overlap of those two spreads"],
        [
          "A factor of safety of 1.4 means the average strength is 1.4 times the average load. Real parts and real flights still scatter around those averages, so a high load can meet a weak part even when the averages look safe.",
          "The streamed peaks of $q\\alpha$ and $g_{\\mathrm{axial}}$ are the load on a flight, and the structure and the shield set the strength. Drag the rack to widen the load scatter, and watch the failure probability grow.",
        ],
      ),
      {
        id: "interfere",
        title: "The overlap is the failure probability",
        focus: ["Load is centered at 100 MPa", "Strength is centered at 100 times FS", "Z counts how many combined sigmas separate the means"],
        segments: [
          {
            kind: "look",
            text: "Both bells stay on screen from 50 MPa to 250 MPa. The sky-blue load sits at 100 MPa. The amber strength sits at 140 MPa when FS is 1.4. At the default load scatter of 12 MPa the margin Z is 2.36 and P(fail) is 0.92%.",
          },
          {
            kind: "relation",
            tex: String.raw`Z = \frac{\mu_R - \mu_L}{\sqrt{\sigma_R^2 + \sigma_L^2}},\qquad P_f = \tfrac12 \mathrm{erfc}\!\left(\frac{Z}{\sqrt{2}}\right)`,
            stake: "The margin $Z$ is the gap between mean strength $\\mu_R$ and mean load $\\mu_L$, counted in combined standard deviations. A larger $Z$ means the bells overlap less. The failure probability $P_f$ is the tail of a normal curve beyond that $Z$.",
            gloss: String.raw`$\mu_L = 100$ MPa is the fixed mean load.
$\sigma_L$ is the Scatter knob, 5 to 35 MPa.
$\mu_R = 100 \times FS$ MPa, and $\sigma_R = 12$ MPa.
$FS$ is the FS knob, 1.1 to 2.0.`,
          },
          {
            kind: "contrast",
            tex: String.raw`Z(12) = \frac{40}{\sqrt{288}} \approx 2.36,\qquad Z(30) = \frac{40}{\sqrt{1044}} \approx 1.24`,
            stake: "Keep FS at 1.4 and widen the load scatter from 12 MPa to 30 MPa. The means stay 40 MPa apart, but the combined sigma grows, so $Z$ falls from 2.36 to 1.24 and $P_f$ rises from 0.92% to 10.79%. The factor of safety did not change. The scatter did.",
          },
          {
            kind: "trace",
            text: "Raise FS toward 2.0 and the amber bell slides right, Z grows, and P(fail) falls. Lower FS toward 1.1 and the bells sit almost on top of each other. A factor of safety is a statement about the means. The overlap is a statement about the scatter.",
          },
        ],
      },
    ],
  },
} satisfies Record<string, Reading>;
