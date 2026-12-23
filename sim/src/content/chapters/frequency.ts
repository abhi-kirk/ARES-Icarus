import { plain } from "../helpers";
import type { Reading } from "../types";

export const FREQUENCY_READING = {
  freqMargin: {
    threads: [
      plain(
        "Phase margin and gain margin",
        ["Phase margin is extra lag at the gain crossover", "Gain margin is how far Kp sits above the gain that just holds"],
        [
          "The gain crossover is the frequency where the open-loop magnitude crosses 0 dB, and the phase margin is counted there. Gain margin on this plant is a lower margin, because the hover is unstable, so lowering $K_p$ through the floor lets it run away and raising $K_p$ adds margin. [A Bode plot](https://en.wikipedia.org/wiki/Bode_plot) draws both at once, magnitude in decibels and phase in degrees, and dragging the rocket to add delay moves the hover and the plot together.",
          "Take the phase margin away, with the delay or by setting $K_d$ to 0, and the hover rings. Lower $K_p$ through the floor and the height runs away without that ring.",
        ],
      ),
      {
        id: "margins",
        title: "Where the loop crosses 0 dB",
        focus: ["Phase margin is extra lag at the gain crossover", "Gain margin is how far Kp sits above mμ²", "Kd at 0 rings, and Kp under the floor runs away"],
        segments: [
          {
            kind: "look",
            text: "The blue curve is magnitude in decibels and the amber curve is phase in degrees, with a mark at the gain crossover, and the clock keeps playing the hover because a click on this plot does not set the time.",
          },
          {
            kind: "relation",
            tex: String.raw`L(s)=\frac{K_p+K_d s}{m(s^2-\mu^2)}`,
            stake: "This is the open-loop gain of the same hover as The loop. $m$ is 2.5 kg and $\\mu$ is 1.5 per second, so $m\\mu^2$ is 5.625 N/m. The controller is $K_p$ plus $K_d$ times $s$. At the default, $K_p$ is 11.2 and $K_d$ is 5.5.",
            gloss: String.raw`Phase margin is $\arctan(\omega_c K_d/K_p)$, in degrees, then minus the delay $\omega_c\tau$.
Gain margin is $20\log_{10}(K_p/(m\mu^2))$, which is how far $K_p$ sits above 5.625 N/m. Raising $K_p$ adds margin, and lowering it through 5.625 lets the hover run away.`,
          },
          {
            kind: "trace",
            text: "At $K_p$ 11.2 and $K_d$ 5.5 the crossover is 2.01 rad/s, so the phase margin is 45° and the gain margin is 6.0 dB. A delay of 0.39 s spends that phase margin, and $K_d$ at 0 leaves the phase on −180°, so the hover rings without settling. $K_p$ at 4 sits 3.0 dB under the floor, there is no crossover, and the height runs away. The hover scene in The loop uses $K_p$ 22 and $K_d$ 15 on this same rocket, which is 11.8 dB and about 76°.",
          },
        ],
      },
    ],
  },
  freqDelay: {
    threads: [
      plain(
        "Delay and the sample-and-hold",
        ["A delay subtracts phase equal to frequency times the delay", "A sample-and-hold subtracts about half of that"],
        [
          "A height reading that arrives $\\tau$ seconds late is answering a rocket that has already moved, so [the phase lag is $\\omega\\tau$](https://en.wikipedia.org/wiki/Time_delay), and at the gain crossover that subtraction comes straight off the phase margin.",
          "A sample-and-hold is the other lag, because the loop waits for the next sample and then holds the thrust, and [that hold costs about half the phase of a pure delay of the same length](https://en.wikipedia.org/wiki/Zero-order_hold) while also trimming the magnitude. Drag the rocket to change the sample time, and the delay knob is the pure lag.",
        ],
      ),
      {
        id: "lag",
        title: "Two different lags",
        focus: ["Delay keeps the magnitude and spends ωτ", "The hold spends about ωT/2 and trims the magnitude", "Together they spend the phase margin"],
        segments: [
          {
            kind: "look",
            text: "The gains stay the ones from The margins, so the delay knob moves only the phase, while the sample knob moves the phase by about half as much and also trims the magnitude.",
          },
          {
            kind: "relation",
            tex: String.raw`e^{-s\tau},\qquad \frac{1-e^{-sT}}{sT}`,
            stake: "The first factor is a pure delay of $\\tau$ seconds, so its magnitude stays 1 and its phase is $-\\omega\\tau$ radians. The second is a zero-order hold of $T$ seconds, so its phase is about $-\\omega T/2$ and its magnitude is $\\mathrm{sinc}(\\omega T/2)$.",
            gloss: String.raw`$\omega$ is the frequency in rad/s.
At the gain crossover those two phases come straight off the phase margin.
Equal times do not cost equal phase, because the hold is about half the delay.`,
          },
          {
            kind: "trace",
            text: "Set the delay and the sample time both to 0.2 s and, at the crossover near 2.0 rad/s, the delay takes 23° while the hold takes 11°, so the phase margin falls to 10°. Raise the delay toward 0.39 s with the sample time kept small and the margin reaches 0°, which is where the hover starts to grow.",
          },
        ],
      },
    ],
  },
  freqNotch: {
    threads: [
      plain(
        "A bend, and the notch that removes it",
        ["A bend rings at one frequency and shows up as a peak", "A notch tuned to that frequency removes the peak"],
        [
          "A bend in the airframe rings at one frequency, so on the Bode plot that ring is a peak, and the hidden mode in The loop grew on its own with no frequency to point at.",
          "[A notch is a filter tuned to one frequency](https://en.wikipedia.org/wiki/Band-stop_filter). Turn it on and the peak at 8 rad/s leaves, so the ring that was growing in the height settles, and dragging the bend off that frequency brings the peak back.",
        ],
      ),
      {
        id: "peak",
        title: "The peak and the notch",
        focus: ["The bend is a light resonance on the thrust", "The notch cancels that resonance only at 8 rad/s", "Off the notch, the peak and the runaway come back"],
        segments: [
          {
            kind: "look",
            text: "With the notch off the blue curve has a spike and the height grows, and with the notch on at a bend of 8 rad/s the spike is gone and the hover settles, until the bend is dragged off 8 and the spike returns.",
          },
          {
            kind: "relation",
            tex: String.raw`\frac{\omega_b^2}{s^2+2\zeta\omega_b s+\omega_b^2}`,
            stake: "The bend multiplies the hover plant, where $\\omega_b$ is the bend frequency and $\\zeta$ is 0.045, light enough that the spike is tall. The notch is tuned to 8 rad/s, so it cancels that spike and leaves a wider pair of poles, and it does not cancel a bend that has moved off 8.",
            gloss: String.raw`The notch zeros use the same light damping, at 8 rad/s.
Its poles use damping 0.55, so the spike is replaced by a low hump.
This is not $\ddot q=\lambda^2 q$ from The loop. That mode grew on its own, with no frequency to point at. This one rings at one frequency.`,
          },
          {
            kind: "trace",
            text: "Notch off, bend at 8 rad/s: the magnitude there is +10 dB, the phase margin is −78°, and the height grows until it hits the stop. Notch on at that same bend: the peak is gone, the phase margin is 29°, and the hover settles at 1.2 m. Move the bend to 5 rad/s with the notch still on and the peak is back near +10 dB, and the hover runs away again.",
          },
        ],
      },
    ],
  },
} satisfies Record<string, Reading>;
