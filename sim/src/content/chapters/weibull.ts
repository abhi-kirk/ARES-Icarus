import { plain } from "../helpers";
import type { Reading } from "../types";

export const WEIBULL_READING = {
  weibHazard: {
    threads: [
      plain(
        "The next-flight failure chance",
        ["Hazard is the chance a still-flying booster fails on the next flight", "Shape β decides whether that chance falls, stays flat, or climbs"],
        [
          "A booster that has already flown several times can be safer, equally risky, or closer to wear-out than a new one. [The hazard rate is that next-flight failure chance among the units still flying](https://en.wikipedia.org/wiki/Failure_rate).",
          "The streamed flight count is the age on this chart. Drag the rack to change the Weibull shape β, and watch whether early failures or late failures dominate the 20-unit fleet.",
        ],
      ),
      {
        id: "shape",
        title: "Shape β sets the slope of h(t)",
        focus: ["h(t) = (β/η) (t/η)^{β−1}", "β < 1 is infant mortality", "β > 1 is wear-out"],
        segments: [
          {
            kind: "look",
            text: "At the default β = 1.8 and η = 18 flights the hazard climbs with age. At t = 18 flights, h(t) reads 0.100 per flight. The pale dashed line is the memoryless β = 1 baseline 1/η = 0.056 per flight.",
          },
          {
            kind: "relation",
            tex: String.raw`h(t) = \frac{\beta}{\eta}\left(\frac{t}{\eta}\right)^{\beta-1}`,
            stake: "The hazard $h(t)$ is the Weibull failure rate at flight $t$. The shape $\\beta$ sits in the exponent: when $\\beta < 1$ the power is negative and $h$ falls, when $\\beta = 1$ the power is zero and $h$ stays at $1/\\eta$, and when $\\beta > 1$ the hazard climbs.",
            gloss: String.raw`$t$ is flights, starting at 0.5 so the $\beta < 1$ curve stays finite.
$\beta$ is the Shape knob, 0.6 to 3.5, default 1.8.
$\eta$ is the Scale knob, 8 to 30 flights, default 18.
The Regime readout is Infant below 0.9, Random from 0.9 to 1.1, and Wear-out above 1.1.`,
          },
          {
            kind: "contrast",
            tex: String.raw`h(\eta) = \frac{\beta}{\eta}`,
            stake: "At $t = \\eta$ the power term is 1, so $h(\\eta) = \\beta/\\eta$. With $\\beta = 1.8$ and $\\eta = 18$ that is $1.8/18 = 0.10$ per flight. Lower $\\beta$ to 0.7 and the same fleet fails early, which is infant mortality on a wear-out chart.",
          },
          {
            kind: "trace",
            text: "Set Shape β to 1.0. The sky-blue hazard sits on the pale baseline for every flight, and the Regime readout says Random. Raise β toward 3.5 and the late hazard climbs steeply, so the rack stays sky-blue early and then turns red in a bunch.",
          },
        ],
      },
    ],
  },
  weibSurvival: {
    threads: [
      plain(
        "How many are still flying",
        ["Survival R(t) is the share of the fleet still flying", "B10 is the flight count where 10% have already failed"],
        [
          "A fleet does not fail all at once. After a few flights some boosters are gone and the rest are still flying, and [the survival curve is that remaining share](https://en.wikipedia.org/wiki/Survival_function).",
          "B10 is a life number operators actually use: the flight count at which 90% of the fleet still survives. Drag the rack to change β, and watch B10 move.",
        ],
      ),
      {
        id: "b10",
        title: "B10 is where R falls to 90%",
        focus: ["R(t) = 100 exp(−(t/η)^β)", "B10 = η (−ln 0.9)^{1/β}", "Default B10 is 5.16 flights"],
        segments: [
          {
            kind: "look",
            text: "The sky-blue survival starts at 100% and falls. The pale horizontal line sits at 90%. At the default β = 1.8 and η = 18, that line is crossed at B10 = 5.16 flights. The amber failed curve is 100% minus survival.",
          },
          {
            kind: "relation",
            tex: String.raw`R(t) = 100\, e^{-(t/\eta)^{\beta}},\qquad B_{10} = \eta \left(-\ln 0.9\right)^{1/\beta}`,
            stake: "Survival $R(t)$ is the Weibull reliability in percent. Setting $R = 90$ and solving for $t$ gives B10. A larger $\\beta$ with the same $\\eta$ holds survival high for longer and then drops it faster, so B10 moves.",
            gloss: String.raw`$R$ is the Survive readout, in percent.
$F = 100 - R$ is the Failed readout.
$B_{10}$ is the flight count where 90% still survive.
The 20-unit rack lights surviving tubes sky-blue and failed tubes red.`,
          },
          {
            kind: "trace",
            text: "Leave β at 1.8 and raise η from 18 to 30. B10 grows in proportion to η, from 5.16 flights to 8.59 flights. Lower β toward 0.6 and B10 shrinks, because infant failures eat the first 10% of the fleet sooner.",
          },
        ],
      },
    ],
  },
  weibCensor: {
    threads: [
      plain(
        "Still-flying boosters still count",
        ["A cutoff leaves some units still flying", "Those survivors are right-censored, and they still carry life information"],
        [
          "A fleet review rarely waits until every booster has failed. Some units are still flying at the cutoff, and [those unfinished lives are right-censored](https://en.wikipedia.org/wiki/Censoring_(statistics)).",
          "A failed-only average uses only the units that already died, so it sits too low. Drag the red cutoff wall, and watch the MLE η̂ stay near the true scale while the naive mean stays under the cutoff.",
        ],
      ),
      {
        id: "mle",
        title: "The MLE keeps the survivors",
        focus: ["True lives come from Weibull η = 22, β = 2", "η̂ = sqrt(sum min(T_i, c)^2 / r)", "Failed-only mean uses only T_i ≤ c"],
        segments: [
          {
            kind: "look",
            text: "Twenty lifetime bars run toward the red wall. At the default cutoff of 14 flights, 7 units have failed and 13 are still flying. The MLE η̂ reads 21.46 flights, close to the true η = 22. The failed-only mean reads 9.24 flights.",
          },
          {
            kind: "relation",
            tex: String.raw`\hat\eta(c) = \sqrt{\frac{1}{r}\sum_{i=1}^{20} \min(T_i, c)^2}`,
            stake: "With known shape $\\beta = 2$, the Weibull scale MLE is the root-mean-square of the observed lives, using the cutoff $c$ for every survivor. The failed count $r$ is how many true lives $T_i$ sit at or left of the wall. A survivor contributes $c^2$, which is less than its unknown $T_i^2$ and still more than leaving that unit out.",
            gloss: String.raw`$T_i$ is the true life of unit $i$, drawn from Weibull $\eta = 22$, $\beta = 2$.
$c$ is the Cutoff knob, 6 to 28 flights, default 14.
$r$ is the Failed readout, as a count out of 20.
The pale horizontal line is the true $\eta = 22$.`,
          },
          {
            kind: "contrast",
            tex: String.raw`\bar T_{\mathrm{fail}}(c) = \frac{1}{r}\sum_{T_i \le c} T_i`,
            stake: "The naive mean averages only the failed lives, so every term is at most $c$. At $c = 14$ that mean is 9.24 flights, well below 22. The MLE stays near 22 because the 13 survivors still pull the estimate up through $\\min(T_i, c) = c$.",
          },
          {
            kind: "trace",
            text: "Drag the cutoff from 14 toward 28. More bars pick up red failure dots, the failed-only mean climbs, and the MLE stays near 22. Drop the cutoff toward 6 and most bars stay open-ended sky-blue past the wall, which is the right-censored fleet.",
          },
        ],
      },
    ],
  },
} satisfies Record<string, Reading>;
