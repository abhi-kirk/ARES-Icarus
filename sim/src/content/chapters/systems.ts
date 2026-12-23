import { plain } from "../helpers";
import type { Reading } from "../types";

export const SYSTEMS_READING = {
  sysSeries: {
    threads: [
      plain(
        "Every part has to work",
        ["A series chain works only while every part works", "One weak part sets the chain"],
        [
          "A flight computer, a valve, and a gimbal in one path form a series chain: the path is up only while every part is up. [Reliability block diagrams draw that as parts in a line](https://en.wikipedia.org/wiki/Reliability_block_diagram).",
          "If each part is 97% reliable, six of them in a line are already down near 83%. Drag the chain to change the part reliability, and add parts with the n knob.",
        ],
      ),
      {
        id: "product",
        title: "Chain R is p to the n",
        focus: ["R = p^n", "At p = 0.97 and n = 6, R = 83.30%", "At n = 20, R = 54.38%"],
        segments: [
          {
            kind: "look",
            text: "The sky-blue chain reliability falls as n grows. The pale dashed line is the single-part reliability. At the default p = 0.97 and n = 6, Chain R reads 83.30%. One pulsing block is the weakest link, and the downstream bus goes dim.",
          },
          {
            kind: "relation",
            tex: String.raw`R_{\mathrm{series}} = p^{n}`,
            stake: "Independent parts in series multiply. Each extra part multiplies by another $p < 1$, so the chain can only lose reliability as $n$ grows. The Drop readout is $(p - p^n) \\times 100$, the percentage-point gap from one part to the chain.",
            gloss: String.raw`$p$ is the Part p knob, 0.85 to 0.995, default 0.97.
$n$ is the Parts n knob, 1 to 20, default 6.
The pale dashed line is $100p$, the single-part reliability.`,
          },
          {
            kind: "trace",
            text: "Keep p at 0.97 and raise n to 20. Chain R falls to 54.38%. Raise p to 0.995 with n = 6 and the chain recovers toward 97%. A long chain of merely good parts is weaker than one excellent part.",
          },
        ],
      },
    ],
  },
  sysParallel: {
    threads: [
      plain(
        "A spare lane can save the path",
        ["Parallel branches fail only when every lane fails", "A shared common-cause path can still take the group down together"],
        [
          "Two valves in parallel keep flow if either valve stays open. [That is parallel redundancy](https://en.wikipedia.org/wiki/Redundancy_(engineering)): the group fails only when every branch fails.",
          "A shared power bus, a shared tank, or a shared sensor can still kill every lane at once. That shared path is common cause. Drag a lane to change the branch count, and raise the CCF β to brighten the amber trunk.",
        ],
      ),
      {
        id: "ccf",
        title: "Common cause cuts the parallel gain",
        focus: ["Lane p is fixed at 0.90", "Ideal R = 1 − (1 − p)^m", "CCF multiplies by 1 − β(1 − p)"],
        segments: [
          {
            kind: "look",
            text: "Each lane is 90% reliable. Two independent lanes give Ideal R = 99.00%. At the default common-cause β = 0.08, With CCF reads 98.21%. The amber trunk along the top is that shared path.",
          },
          {
            kind: "relation",
            tex: String.raw`R_{\mathrm{ideal}} = 1 - (1-p)^{m},\qquad R_{\mathrm{CCF}} = \bigl(1 - \beta(1-p)\bigr)\, R_{\mathrm{ideal}}`,
            stake: "The ideal parallel reliability is 1 minus the chance that every lane fails. The beta-factor model then multiplies by $1 - \\beta(1-p)$, so a larger common-cause $\\beta$ pulls the group reliability down toward a single shared failure.",
            gloss: String.raw`$p = 0.90$ is the fixed lane reliability.
$m$ is the Branches knob, 1 to 5, default 2.
$\beta$ is the CCF β knob, 0 to 0.25, default 0.08.
The pale dashed line is the independent ideal.`,
          },
          {
            kind: "contrast",
            tex: String.raw`R(m=2,\beta=0) = 99.00\%,\qquad R(m=2,\beta=0.10) = 98.01\%`,
            stake: "With $\\beta = 0$ the two lanes are independent and $R = 99.00\\%$. Raise $\\beta$ to 0.10 and $R$ falls to 98.01%. Extra lanes still help, and the shared trunk still taxes every extra lane.",
          },
          {
            kind: "trace",
            text: "Set Branches to 5 and CCF β to 0. Ideal R is 99.999%, and the CCF factor still multiplies that ideal down. Set CCF β to 0.25 and the amber trunk is brightest, which is the picture of a shared path that can take every lane.",
          },
        ],
      },
    ],
  },
  sysKofN: {
    threads: [
      plain(
        "The cluster can lose an engine",
        ["A k-of-n cluster flies when at least k of n engines run", "Requiring fewer than all nine engines raises mission reliability"],
        [
          "An octaweb with nine engines does not have to lose the mission when one engine goes out, as long as the remaining thrust still flies the profile. [That vote is a k-out-of-n system](https://en.wikipedia.org/wiki/K-out-of-n_system).",
          "Requiring all nine engines is the harsh vote. Requiring eight of nine lets one engine-out still count as a success. Drag the octaweb to change k.",
        ],
      ),
      {
        id: "vote",
        title: "Sum the ways at least k engines run",
        focus: ["n = 9 engines", "R = sum_{j=k}^{9} C(9,j) p^j (1−p)^{9−j}", "At p = 0.97 and k = 8, R = 97.18% versus 76.02% for all nine"],
        segments: [
          {
            kind: "look",
            text: "Nine Rao bells face the viewer. At the default k = 8, one outer bell glows amber as a tolerated failure and eight bells stay sky-blue. Mission R reads 97.18% at p = 0.97, while All 9 req. reads 76.02%.",
          },
          {
            kind: "relation",
            tex: String.raw`R(k,9,p) = \sum_{j=k}^{9} \binom{9}{j} p^{j} (1-p)^{9-j}`,
            stake: "Each term is the chance that exactly $j$ engines run. The mission succeeds when $j$ is at least $k$, so the sum starts at $k$ and ends at 9. Lowering $k$ adds more successful engine-out patterns, which raises $R$.",
            gloss: String.raw`$p$ is the Engine p knob, 0.85 to 0.995, default 0.97.
$k$ is the Require k knob, 6 to 9, default 8.
The pale dashed line is $p^9$, the all-nine requirement.
Engines out is $9 - k$.`,
          },
          {
            kind: "trace",
            text: "Set Require k to 9. The sky-blue curve sits on the pale all-nine line, and Mission R falls to 76.02% at p = 0.97. Set k to 6 and three outer bells glow as tolerated failures, and mission reliability climbs because more engine-out patterns still fly.",
          },
        ],
      },
    ],
  },
} satisfies Record<string, Reading>;
