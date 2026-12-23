import { plain } from "../helpers";
import type { Reading } from "../types";

export const LOOP_READING = {
  loopOpen: {
    threads: [
      plain(
        "A plan that keeps going",
        ["Open loop flies a thrust chosen ahead of time", "A leftover push becomes a growing height error"],
        [
          "[Open loop is a thrust chosen ahead of time](https://en.wikipedia.org/wiki/Open-loop_controller). The rocket flies that plan from the thrust alone, at whatever height it has reached.",
          "A little extra push, held for the rest of the run, keeps adding speed. Speed kept for longer becomes a taller miss. The extra-thrust knob is how large that leftover push is.",
        ],
      ),
      {
        id: "open",
        title: "A plan with a fixed thrust",
        focus: ["Open loop ignores measured state", "A disturbance becomes drift"],
        segments: [
          {
            kind: "look",
            text: "Open loop is a command that keeps going on the plan, whatever height the vehicle has reached.",
          },
          {
            kind: "look",
            text: "The plan holds while the world matches it. A disturbance, a modeling error, or a changing vehicle makes that same thrust a poor match for the height.",
          },
          {
            kind: "relation",
            tex: String.raw`F = F_0 + \Delta F`,
            stake: "After one second, the extra thrust is held for the rest of the run.",
            gloss: String.raw`$F_0$ is hover thrust.
$\Delta F$ is the extra thrust knob.`,
          },
          {
            kind: "relation",
            tex: String.raw`\dot v = F/m - g \qquad \dot x = v`,
            stake: "A small extra acceleration first becomes rate, then the rate becomes height error. That is why the drift keeps growing.",
            gloss: String.raw`$v$ is vertical rate.
$x$ is height.
$m$ is mass, $g$ is gravity.`,
          },
          {
            kind: "trace",
            text: "The reference stays flat while the height walks away, and that growing gap is what a thrust held on the plan produces.",
          },
          {
            kind: "trace",
            text: "The drift grows because the law holds the extra thrust and leaves it there.",
          },
        ],
      },
    ],
  },
  loopError: {
    threads: [
      plain(
        "Three ways to answer a miss",
        ["Error is the gap from the target height", "Each term listens to a different part of that gap"],
        [
          "Error is how far the height sits from the target, and which way. Three controllers see that same miss and answer it from three different facts.",
          "[One pushes in proportion to the gap right now. One pushes for the gap that has been sitting there, so a small miss that lasts can still grow into a real push. One pushes against the speed, so it can start easing off while the height is still on the way](https://en.wikipedia.org/wiki/PID_controller). Kp, Ki, and Kd each have a slider. PID on the chart is all three together.",
        ],
      ),
      {
        id: "pid",
        title: "Three ways to answer an error",
        focus: ["Error is reference minus measured height", "P, I, and D react to different signals"],
        segments: [
          {
            kind: "look",
            text: "P, D, and PID share the left axis, I alone sits on the right because it can run far from the target, and raising Kp moves the P and PID traces because each term listens to a different part of the error while PID uses all three gains at once.",
          },
          {
            kind: "relation",
            tex: String.raw`e = x_{\mathrm{ref}} - x`,
            stake: "Error is signed. It gives the distance to the target and the direction the correction needs to push.",
            gloss: String.raw`$e$ is the error.
$x_{\mathrm{ref}}$ is the target height.
$x$ is the measured height.`,
          },
          {
            kind: "contrast",
            tex: String.raw`F_0 + K_p e \qquad F_0 + K_i\!\int e\,dt \qquad F_0 - K_d v`,
            stake: "Proportional reacts to the gap now, integral reacts to error that has lingered, and derivative pushes against the rate so the thrust can ease off while the height is still on the way.",
            gloss: String.raw`$F_0$ is hover thrust, $mg$.
$K_p$, $K_i$, $K_d$ are the three gains.
$v$ is vertical rate.`,
          },
          {
            kind: "trace",
            text: "When a trace races past the target, the term that kept pushing is the one to look at, and when it stays short of the target, the term that was too weak is the one to look at.",
          },
        ],
      },
    ],
  },
  loopEquil: {
    threads: [
      plain(
        "A straight law, close to balance",
        ["Hover balances thrust and weight", "The straight stand-in agrees only near that balance"],
        [
          "[Hover is a balance: thrust equal to weight, height holding still](https://en.wikipedia.org/wiki/Equilibrium_point). Close to that balance, [the way the height springs back looks like a straight law](https://en.wikipedia.org/wiki/Linearization), the same shape as a spring pulling toward one point.",
          "Far from the balance the real thrust law bends, and it can run into a limit. The straight stand-in keeps the slope from the balance point. The offset knob is how far from hover you ask the two to start.",
        ],
      ),
      {
        id: "lin",
        title: "Near hover, the curve looks straight",
        focus: ["Linearization is local", "Nonlinear and linear traces agree only near equilibrium"],
        segments: [
          {
            kind: "look",
            text: "Close to hover, the full vehicle and the simpler model can look almost identical. That agreement is local.",
          },
          {
            kind: "look",
            text: "Near this operating point, linearization keeps the part of the model that changes first. It is a local promise.",
          },
          {
            kind: "relation",
            tex: String.raw`\ddot x \approx -\frac{K_p}{m}(x - x_{\mathrm{eq}})`,
            stake: "The local model says the controller behaves like a spring pulling height back toward equilibrium.",
            gloss: String.raw`$x_{\mathrm{eq}}$ is the hover height.
$K_p$ is the local gain.
$m$ is mass.`,
          },
          {
            kind: "contrast",
            tex: String.raw`\ddot x = F(x)/m - g`,
            stake: "The nonlinear trace keeps the full thrust law and its limits. Move too far from hover and the shortcut starts to show.",
            gloss: String.raw`$F(x)$ is the full thrust law.
$g$ is gravity.`,
          },
          {
            kind: "trace",
            text: "When the two traces lie on top of each other, the straight law still matches the full thrust law, and when they separate, the offset has left the neighborhood where that slope was taken.",
          },
        ],
      },
    ],
  },
  loopHover: {
    threads: [
      plain(
        "Balanced, and still unstable",
        ["A hover can accelerate away from itself", "Feedback can hold that plant onto a landing"],
        [
          "A hover can be perfectly balanced and still be unsafe. Balance means the forces cancel at that one height. [Stability means a small mistake brings the vehicle back](https://en.wikipedia.org/wiki/Stability_theory). Here a small rise makes the acceleration point farther up, so waiting makes the miss larger.",
          "[Feedback watches the gap to a reference and pushes back](https://en.wikipedia.org/wiki/Feedback), so the reference can walk down toward the pad while that push keeps collecting the vehicle. The $\\mu$ knob sets the open-loop growth rate, which is how hard the plant runs away on its own.",
        ],
      ),
      {
        id: "unstable",
        title: "An equilibrium that runs away",
        focus: ["Wrong-sign acceleration makes hover unstable", "Feedback can stabilize and land"],
        segments: [
          {
            kind: "look",
            text: "Hover can be a real equilibrium and still be unsafe. If a small offset accelerates away from the hover point, waiting makes it worse.",
          },
          {
            kind: "look",
            text: "Balance and stability are different. [A pencil can balance on its tip](https://en.wikipedia.org/wiki/Inverted_pendulum), and a small mistake sends it off.",
          },
          {
            kind: "relation",
            tex: String.raw`\ddot x = \mu^2 x`,
            stake: "The sign is the danger. Positive height creates positive acceleration, so the open-loop trace runs from the point it was supposed to hold.",
            gloss: String.raw`$\mu$ is the open-loop growth rate, in 1/s.
$x$ is height from the hover point.`,
          },
          {
            kind: "contrast",
            tex: String.raw`\ddot x = \mu^2 x + \frac{K_p}{m}(x_{\mathrm{ref}} - x) - \frac{K_d}{m}\dot x`,
            stake: "Feedback adds a term that watches the gap to the reference, and a rate term that damps the landing. The loop can hold only while Kp/m is larger than μ².",
            gloss: String.raw`$x_{\mathrm{ref}}$ is the moving landing reference.
$K_p$ and $K_d$ are the feedback gains.
$m$ is mass.`,
          },
          {
            kind: "trace",
            text: "The open-loop trace is the path the plant takes on its own. The closed-loop trace is the path the controller holds.",
          },
          {
            kind: "trace",
            text: "Landing here is a moving reference plus feedback that keeps correcting a plant that wants to leave.",
          },
        ],
      },
    ],
  },
  loopMode: {
    threads: [
      plain(
        "A motion the height sensor skips",
        ["Measured height is one part of the vehicle", "A hidden motion can still shove that height"],
        [
          "A height sensor reports one number, and [the controller reacts to that number, or to an estimate built from it](https://en.wikipedia.org/wiki/Observability). The vehicle can also be bending or ringing in a motion of its own.",
          "That hidden motion has its own growth. Coupling is the path by which it shoves the height anyway, so a calm sensor can sit on a vehicle that is already being pushed. The coupling knob sets how strong that shove is.",
        ],
      ),
      {
        id: "hidden",
        title: "The motion beside the height sensor",
        focus: ["Measured height is one part of the vehicle", "Hidden modes can couple back into motion"],
        segments: [
          {
            kind: "look",
            text: "The measured height can look reasonable while another motion grows inside the vehicle. A sensor is a choice about what counts as visible.",
          },
          {
            kind: "look",
            text: "A calm height trace can sit on a vehicle that is still in trouble. The controller reacts to the state it can see or estimate.",
          },
          {
            kind: "relation",
            tex: String.raw`\ddot q = \lambda^2 q`,
            stake: "The internal coordinate $q$ has its own dynamics. The controller reacts to $q$ once something measures it.",
            gloss: String.raw`$q$ is the hidden mode.
$\lambda$ is its growth rate.`,
          },
          {
            kind: "contrast",
            tex: String.raw`\ddot x = F/m - g + \epsilon q`,
            stake: "Coupling lets the hidden motion push on height anyway. The unseen state can return through the plant.",
            gloss: String.raw`$x$ is measured height.
$\epsilon$ is the coupling knob.
$F$ is thrust.`,
          },
          {
            kind: "trace",
            text: "The hidden-mode trace draws that internal motion beside the measured height, and once the hidden motion pushes on the height the height trace bends with it.",
          },
        ],
      },
    ],
  },
  loopSample: {
    threads: [
      plain(
        "A sample, then a hold",
        ["A digital controller holds its thrust between samples", "A delayed sample decides about a vehicle that has moved"],
        [
          "A controller that updates all the time changes the thrust as the error changes. A digital one [looks, decides, and holds that decision until the next look](https://en.wikipedia.org/wiki/Zero-order_hold). Between looks the vehicle keeps moving under a thrust that has stopped listening.",
          "[If the look itself is old, the decision is about a height the vehicle has already left](https://en.wikipedia.org/wiki/Digital_control). A short sample and a short delay stay close to the always-updating loop. A long one spends more of the flight acting on a stale fact. The Delay knob sets how old that reading is. The Sample knob sets how long each hold lasts.",
        ],
      ),
      {
        id: "digital",
        title: "The correction arrives in pieces",
        focus: ["Discrete control holds thrust between samples", "Delay uses old state information"],
        segments: [
          {
            kind: "look",
            text: "The continuous trace is the controller you would like to have. The discrete trace is the one that samples, waits, and holds.",
          },
          {
            kind: "look",
            text: "Digital control puts gates in time: measure, compute, hold, and measure again.",
          },
          {
            kind: "relation",
            tex: String.raw`F = F_0 + K_p e + K_i\!\int e\,dt - K_d \dot x`,
            stake: "Continuous feedback updates as the error changes. The rate term keeps the always-updating loop from ringing away.",
            gloss: String.raw`$F_0$ is hover thrust.
$K_p$, $K_i$, $K_d$ are the PID gains.
$e$ is the height error.`,
          },
          {
            kind: "contrast",
            tex: String.raw`e_k = x_{\mathrm{ref}}(t) - x(t-\tau)`,
            stake: "The sampled controller can act on old height. A correction sized for the height now meets a vehicle that has already moved.",
            gloss: String.raw`$e_k$ is the sampled error.
$\tau$ is the measurement delay.
$x_{\mathrm{ref}}$ is the target height.`,
          },
          {
            kind: "trace",
            text: "Held thrust gives the discrete trace its shape. Delay makes that shape feel like the loop is reacting to a vehicle that has already moved on.",
          },
          {
            kind: "trace",
            text: "A small sample time can look almost continuous. A longer one turns the same gains into a different behavior, because the controller spends more time acting on stale information.",
          },
        ],
      },
    ],
  },
} satisfies Record<string, Reading>;
