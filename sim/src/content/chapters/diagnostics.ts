import { plain } from "../helpers";
import type { Reading } from "../types";

export const DIAGNOSTICS_READING = {
  diagRes: {
    threads: [
      plain(
        "The leftover after the estimate",
        ["An innovation residual is the sensor minus the estimate", "A gate trips when that leftover grows past the expected noise"],
        [
          "A filter predicts the next sensor reading and then looks at the leftover. [That leftover is the innovation residual](https://en.wikipedia.org/wiki/Kalman_filter). Small ripple is normal. A sudden step is a fault.",
          "On this rocket the residual is a vertical acceleration leftover in m/s². Drag the engine to change the thrust-drop fraction, and watch the residual jump at 4 s.",
        ],
      ),
      {
        id: "gate",
        title: "Trip when |residual| exceeds the gate",
        focus: ["Noise is 0.14 sin(17.3 t) + 0.08 sin(41.7 t)", "At t ≥ 4 s the drop adds 16 × diagDrop", "Alarm when |residual| > gate"],
        segments: [
          {
            kind: "look",
            text: "Before 4 s the sky-blue |residual| stays inside a few tenths of a m/s². At 4 s a thrust drop steps the residual up. At the default drop 0.35 the step is 5.6 m/s², and the default gate is 1.2 m/s², so the Alarm readout says Tripped and the engine node flashes red.",
          },
          {
            kind: "relation",
            tex: String.raw`r(t) = n(t) - d(t),\qquad n(t) = 0.14\sin(17.3 t) + 0.08\sin(41.7 t)`,
            stake: "The residual $r$ is the deterministic sensor ripple $n$ minus the thrust-drop step $d$. The drop is zero before 4 s and $16 \\times$ the Drop knob after 4 s. The chart draws $|r|$. A $\\chi^2$ gate is a threshold on that leftover: here the gate is a level in m/s².",
            gloss: String.raw`$n(t)$ is the small sensor ripple.
$d(t) = 16 \times$ Drop after 4 s, and 0 before.
The Drop knob runs 0 to 0.5, default 0.35.
The Gate knob runs 0.2 to 6.0 m/s², default 1.2.
At Drop 0.40 the step is 6.4 m/s², matching a $-6.5$ m/s² residual on a real thrust-drop channel.`,
          },
          {
            kind: "trace",
            text: "Set Drop to 0. The residual stays on the ripple and the Alarm readout stays Nominal. Set Drop to 0.40 and the step is 6.4 m/s². Raise the Gate above that step and the alarm clears, which is the trade of a quieter detector against a missed thrust loss.",
          },
        ],
      },
    ],
  },
  diagRoc: {
    threads: [
      plain(
        "Catching faults versus crying wolf",
        ["A lower gate catches more real faults", "The same lower gate also fires more false alarms"],
        [
          "A detector has to choose a threshold. Drop the threshold and more true faults cross it, and more healthy noise crosses it too. [That trade is the ROC curve](https://en.wikipedia.org/wiki/Receiver_operating_characteristic).",
          "Here the healthy leftover and the fault leftover are two normal hills separated by the Separation knob. Drag the board to change that separation, and move the active gate τ.",
        ],
      ),
      {
        id: "trade",
        title: "TPR and FPR both fall as τ rises",
        focus: ["FPR = 100 (1 − Φ(τ))", "TPR = 100 (1 − Φ(τ − separation))", "Default TPR 81.59% and FPR 6.68%"],
        segments: [
          {
            kind: "look",
            text: "The sky-blue detection curve and the amber false-alarm curve both fall as the gate τ rises. At the default separation 2.4 σ and gate 1.5 σ, Detect reads 81.59% and False reads 6.68%. The pale vertical line is the active gate.",
          },
          {
            kind: "relation",
            tex: String.raw`\mathrm{FPR}(\tau) = 100\bigl(1-\Phi(\tau)\bigr),\qquad \mathrm{TPR}(\tau) = 100\bigl(1-\Phi(\tau - s)\bigr)`,
            stake: "False-alarm rate is the healthy tail beyond $\\tau$. Detection rate is the fault tail beyond $\\tau$, and the fault hill sits $s$ standard deviations to the right of the healthy hill. Raising $\\tau$ shrinks both tails. Widening $s$ lifts detection without lifting false alarms.",
            gloss: String.raw`$\Phi$ is the standard normal CDF.
$\tau$ is the Gate τ knob, 0.2 to 4.0 σ, default 1.5.
$s$ is the Separation knob, 0.8 to 4.0, default 2.4.
Miss FNR is $100 - \mathrm{TPR}$.
The 2×2 board tiles are TP, FP, FN, and TN.`,
          },
          {
            kind: "trace",
            text: "Raise Gate τ toward 3.0. False alarms fall, and detection falls with them, so Miss grows. Raise Separation toward 4.0 and the sky-blue detection curve stays high even at a quieter gate, because the fault hill has moved farther from the healthy hill.",
          },
        ],
      },
    ],
  },
  diagDelay: {
    threads: [
      plain(
        "Wait for the fault to stay",
        ["A persistence window counts consecutive samples above the gate", "A short glitch can be ignored while a real fault still confirms"],
        [
          "One noisy sample above the gate is a poor reason to abort. [A persistence window waits for N samples in a row](https://en.wikipedia.org/wiki/Outlier) before it trips, so a two-sample spike can be filtered.",
          "This scene plants a 2.8 glitch at 2.0 s that lasts two samples, then a 3.2 fault that starts at 5.0 s and stays. Drag the LED strip to change N.",
        ],
      ),
      {
        id: "persist",
        title: "N samples in a row, then the alarm",
        focus: ["Count increments while |residual| > gate and resets below", "N = 3 filters the 2.0 s glitch", "N = 3 trips at 5.2 s, a 0.2 s delay"],
        segments: [
          {
            kind: "look",
            text: "The sky-blue |residual| sits near 0.3, spikes to 2.8 from 2.0 s to 2.2 s, then steps to 3.2 at 5.0 s. The amber count climbs while the residual is above the gate and drops to 0 when it falls back. At the default N = 3 the glitch never fills the strip, and the alarm trips at 5.2 s.",
          },
          {
            kind: "relation",
            tex: String.raw`c(t) = \begin{cases} c(t-\Delta t)+1 & |r| > g \\ 0 & |r| \le g \end{cases},\qquad \mathrm{trip\ when\ } c \ge N`,
            stake: "The count $c$ is consecutive samples above the gate $g$. A sample at or below the gate resets $c$ to 0. The alarm trips when $c$ reaches $N$. The Delay readout is $(N-1)\\times 0.1$ s, the wait after the first fault sample.",
            gloss: String.raw`$N$ is the Persist N knob, 1 to 8 samples, default 3.
$g$ is the Gate knob.
$\Delta t = 0.1$ s, and the chart holds 101 samples from 0 to 10 s.
Glitch trip is Yes when $N \le 2$, and Filtered when $N \ge 3$.`,
          },
          {
            kind: "contrast",
            tex: String.raw`N = 2 \Rightarrow \mathrm{glitch\ trip},\qquad N = 3 \Rightarrow \mathrm{trip\ at\ } 5.2\,\mathrm{s}`,
            stake: "The glitch occupies two samples, at 2.0 s and 2.1 s. With $N = 2$ those two samples fill the window and the alarm trips on a spike. With $N = 3$ the count reaches 2 and then resets, and the real fault needs samples at 5.0, 5.1, and 5.2 s.",
          },
          {
            kind: "trace",
            text: "Set Persist N to 2. The Glitch trip readout says Yes, and the LED strip fills red on the 2.0 s spike. Set N back to 3. The glitch lights two amber LEDs and then clears, and the strip fills red only after 5.2 s, which is the 0.2 s confirmation delay.",
          },
        ],
      },
    ],
  },
} satisfies Record<string, Reading>;
