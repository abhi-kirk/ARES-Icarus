import { plain } from "../helpers";
import type { Reading } from "../types";

export const VEHICLE_READING = {
  vehAscent: {
    threads: [
      plain(
        "Push against weight",
        ["Thrust above weight speeds the vehicle upward", "T/W below 1 stays on the pad"],
        [
          "Thrust is a push along the climb. Weight is $mg$: here $m=2\\,\\mathrm{kg}$ and $g=9.81\\,\\mathrm{m/s^2}$, so weight is $19.6\\,\\mathrm{N}$. [When the push per kilogram is stronger than gravity, the vehicle speeds upward](https://en.wikipedia.org/wiki/Newton%27s_laws_of_motion). The readout $T/W$ is thrust over that weight.",
          "The mass stays fixed in this climb, so a steady thrust makes a steady acceleration. Speed then climbs in a straight line, and [height is that speed added up](https://en.wikipedia.org/wiki/Equations_of_motion). Drop thrust to or below weight and the vehicle never leaves the pad.",
        ],
      ),
      {
        id: "ascent",
        title: "Off the pad",
        focus: ["Thrust per mass minus gravity is the acceleration", "T/W = 1 is the break-even"],
        segments: [
          { kind: "look", text: "The flame stays on and the mass is 2 kg, so the thrust knob alone sets the acceleration, and the Thrust aside shows T/W against the 19.6 N weight." },
          {
            kind: "relation",
            tex: String.raw`a = T/m - g`,
            stake: "$T/m$ is the push per kilogram and subtracting $g$ takes the weight off that push, with upward positive, so when $T \\le mg$ the acceleration is at or below zero and the pad hold keeps height and rate at zero.",
            gloss: String.raw`$T$ is thrust.
$m$ is $2\,\mathrm{kg}$.
$g$ is $9.81\,\mathrm{m/s^2}$.
Weight is $mg = 19.6\,\mathrm{N}$.`,
          },
          {
            kind: "contrast",
            tex: String.raw`v = at \qquad h = \tfrac{1}{2}at^{2}`,
            stake: "When $a>0$, speed is that acceleration times time, so the rate trace is a straight line whose slope is $a$. Height adds the speed up, which for a constant acceleration is half of $a$ times time squared.",
            gloss: String.raw`$v$ is the climb rate.
$h$ is height.
$t$ is the clock.`,
          },
          {
            kind: "relation",
            tex: String.raw`T/W = T/(mg)`,
            stake: "Thrust-to-weight above 1 climbs, equal to 1 holds, and below 1 never leaves the pad from rest.",
            gloss: String.raw`$W$ is weight $mg$.
$T/W$ is the live readout.`,
          },
          {
            kind: "trace",
            text: "Raise thrust and the rate slope steepens. Lower it through 19.6 N and the climb flattens to a sit on the pad.",
          },
        ],
      },
    ],
  },
  vehNose: {
    threads: [
      plain(
        "The push follows the nose",
        ["Thrust points along the body", "Past ~66.9° the climb accel hits zero"],
        [
          "A rocket pushes along its nose. Point the nose straight up and the whole push fights weight. Lean the nose and [the push splits: the part along the vertical still fights weight, and the part across the vertical starts the vehicle moving downrange](https://en.wikipedia.org/wiki/Vector_decomposition). The gold arrow is thrust; the pale arrows are those two shares.",
          "One angle sets both parts. Raise the tilt toward $\\theta^\\star=\\arccos(mg/T)\\approx 66.9^\\circ$ and the climb acceleration falls to zero. Past that break-even the vehicle stays on the pad.",
        ],
      ),
      {
        id: "nose",
        title: "Cosine lifts, sine goes downrange",
        focus: ["Thrust is along the body axis", "Break-even when a_y = 0"],
        segments: [
          { kind: "look", text: "The rocket leans and the flame leans with it, thrust is 50 N on 2 kg so T/m is 25 m/s², and the Tilt aside shows a_y, a_x, and θ*." },
          {
            kind: "relation",
            tex: String.raw`a_y = (T/m)\cos\theta - g`,
            stake: "Tilt $\\theta$ is from vertical and cosine is the share of the nose that still points up, so climb acceleration is zero when $(T/m)\\cos\\theta = g$.",
            gloss: String.raw`$T$ is $50\,\mathrm{N}$.
$m$ is $2\,\mathrm{kg}$.
$\theta$ is the tilt from vertical.
$g$ is $9.81\,\mathrm{m/s^2}$.`,
          },
          {
            kind: "contrast",
            tex: String.raw`a_x = (T/m)\sin\theta`,
            stake: "Sine is the share that points sideways. It grows as the nose leans, so downrange acceleration appears as climb acceleration gives way.",
          },
          {
            kind: "relation",
            tex: String.raw`\theta^\star = \arccos\!\left(\frac{mg}{T}\right)`,
            stake: "That is the break-even tilt, about $66.9^\\circ$ here. Beyond it $a_y \\le 0$ and the pad hold keeps height and downrange at zero from rest.",
            gloss: String.raw`$\theta^\star$ is the break-even tilt.
$mg/T$ is weight over thrust.`,
          },
          {
            kind: "trace",
            text: "While $a_y>0$, height and downrange both grow as the square of time. Scrub tilt through θ* and watch a_y cross zero on the readout.",
          },
        ],
      },
    ],
  },
  vehWind: {
    threads: [
      plain(
        "The angle the air arrives at",
        ["Attack starts at 90° when climb speed is zero", "A teaching side load drifts the vehicle downrange"],
        [
          "[Angle of attack is the angle between where the nose points and where the air is coming from](https://en.wikipedia.org/wiki/Angle_of_attack). Here the nose stays vertical and the wind comes from the side, so at liftoff ($v=0$) the air is pure crosswind and $\\alpha=90^\\circ$.",
          "[The climb also makes its own wind along the path](https://en.wikipedia.org/wiki/Relative_wind). As $v$ grows, the same $W$ is a smaller share of the relative wind, so $\\alpha$ falls. A teaching side load $a_x \\propto W$ also pushes the vehicle downrange so the wind is not only an angle on a chart.",
        ],
      ),
      {
        id: "wind",
        title: "Air across the nose",
        focus: ["α = arctan(W/v) with no silent speed floor", "Drift grows with wind"],
        segments: [
          { kind: "look", text: "The pale arrow is the wind and the nose stays vertical, so at t = 0 the attack readout is 90° whenever W > 0." },
          {
            kind: "relation",
            tex: String.raw`\alpha = \arctan(W / v)`,
            stake: "The angle is $\\mathrm{atan2}(W,v)$, so when $v=0$ and $W>0$ the attack is $90^\\circ$, a larger $W$ raises the whole curve, and a larger $v$ lowers it.",
            gloss: String.raw`$W$ is the wind.
$v$ is the climb rate.
$\alpha$ is the angle of attack.`,
          },
          {
            kind: "relation",
            tex: String.raw`a_x = 0.1\,W`,
            stake: "Teaching side load only: enough that downrange grows with wind. Real weathercocking and aero loads are richer; this scene keeps the nose fixed and shows that a crosswind can move the vehicle.",
            gloss: String.raw`$a_x$ is sideways acceleration.
$W$ is wind in m/s.`,
          },
          {
            kind: "trace",
            text: "Attack starts near 90° and falls as rate climbs. Raise the wind and both the attack curve and the downrange drift grow.",
          },
        ],
      },
    ],
  },
  vehEstimate: {
    threads: [
      plain(
        "Predict, then pull toward the sensor",
        ["This is a fixed-gain filter, not a Kalman filter", "The chart shows errors from truth so the wave is visible"],
        [
          "A sensor reports a height with a wave on it. You can also predict the next height from the thrust, using the speed you already believe and the acceleration that thrust should produce.",
          "The estimate starts from that prediction and then moves partway toward the sensor, and [the gain is how hard that pull is: a fixed number you set, not a Kalman gain from variances](https://en.wikipedia.org/wiki/State_observer), so a high gain follows the wave and a low gain, or zero, stays with the prediction. The pale mark is the estimate and the rocket is the true height.",
        ],
      ),
      {
        id: "estimate",
        title: "Predict, then correct",
        focus: ["The predictor uses the thrust model", "The corrector pulls toward the sensor", "Noise sets the wave amplitude"],
        segments: [
          { kind: "look", text: "The chart plots sensor − truth and estimate − truth, so the wave is visible. Raise Noise to grow the wave. Raise Gain and the estimate error starts to track the sensor error." },
          {
            kind: "relation",
            tex: String.raw`z = h + A\sin(2.2\,t)`,
            stake: "The sensor reports the true height $h$ with a wave of amplitude $A$ (the Noise knob). The wave is what a hard correction will start to follow.",
            gloss: String.raw`$z$ is the sensor.
$h$ is the true height.
$A$ is the noise amplitude.
$t$ is the clock.`,
          },
          {
            kind: "contrast",
            tex: String.raw`\hat{x}^{-} = \hat{x} + \hat{v}\,\Delta t + \tfrac{1}{2}a\Delta t^{2}`,
            stake: "The prediction carries the last estimate forward by its believed speed, and adds the acceleration from the thrust model over the step. $a$ is that thrust per mass, with gravity taken off.",
            gloss: String.raw`$\hat{x}$ is the estimate.
$\hat{v}$ is the estimated rate.
$\Delta t$ is the step.`,
          },
          {
            kind: "relation",
            tex: String.raw`\hat{x} = \hat{x}^{-} + K(z-\hat{x}^{-})\Delta t`,
            stake: "The gap is the sensor minus the prediction. The fixed gain $K$ pulls the estimate across a fraction of that gap on this step. The rate is pulled by half of the same correction. This is not $K = P/(P+R)$ from a Kalman filter.",
          },
          {
            kind: "trace",
            text: "At Gain 0 the estimate error stays near zero while the sensor error is the full wave. Raise the gain and the estimate error starts to hug that wave. Raise Noise and both error traces grow.",
          },
        ],
      },
    ],
  },
  vehGuide: {
    threads: [
      plain(
        "Aim at a target from an estimate",
        ["Guidance commands a pitch from filtered downrange and height", "The body follows that live command"],
        [
          "[Guidance is the direction you want the nose to point](https://en.wikipedia.org/wiki/Guidance_system), built here from a filtered estimate of where the vehicle is. The target is a point on the ground a chosen downrange away.",
          "Each step, noisy measurements of downrange and height are filtered, then the command is the angle from that estimate toward the target. The body closes on the command with $\\tau = 0.7\\,\\mathrm{s}$. Thrust stays on the nose, so the path bends as the nose tips.",
        ],
      ),
      {
        id: "guide",
        title: "Closed-loop aim",
        focus: ["The command comes from the estimate and the target", "The body lags the command", "Downrange and height show the flown path"],
        segments: [
          { kind: "look", text: "Downrange and height are the flown path, the pale arrow is the live pitch command, and dragging Target moves the ground aim point." },
          {
            kind: "relation",
            tex: String.raw`\theta_{\mathrm{cmd}} = \mathrm{atan2}(x_t - \hat{x},\, \hat{z})`,
            stake: "The command is the pitch from vertical that points from the estimated position $(\\hat{x},\\hat{z})$ toward the ground target $x_t$. The estimate is a fixed-gain filter on noisy measurements, the same idea as the previous scene.",
            gloss: String.raw`$x_t$ is the target downrange.
$\hat{x}$ is the estimated downrange.
$\hat{z}$ is the estimated height.`,
          },
          {
            kind: "relation",
            tex: String.raw`\dot\theta = (\theta_{\mathrm{cmd}} - \theta)/\tau`,
            stake: "The rate of pitch is the miss divided by $\\tau = 0.7\\,\\mathrm{s}$. A larger miss turns the nose faster. The command itself moves every step as the estimate and geometry change.",
            gloss: String.raw`$\theta$ is the nose pitch.
$\theta_{\mathrm{cmd}}$ is the command.
$\tau$ is the follow time.`,
          },
          {
            kind: "contrast",
            tex: String.raw`a_x = (T/m)\sin\theta`,
            stake: "Thrust stays on the nose, so the sideways acceleration uses the body's pitch, which lags the command. A farther target asks for a larger tip and builds more downrange.",
          },
          {
            kind: "trace",
            text: "A farther target asks for a larger tip early, so the path builds more downrange by the end. The pitch follows the live aim as the estimate updates; there is no scripted step at two seconds.",
          },
        ],
      },
    ],
  },
  vehAuto: {
    threads: [
      plain(
        "Schedule the gain as the vehicle changes",
        ["Fixed K stays put while mass and air change", "Scheduled K scales with mass so the twist matches inertia"],
        [
          "The autopilot twists the nose toward a 12° command that arrives at 0.4 s. While that happens the vehicle burns fuel and speeds up, so inertia falls and [air loads grow with speed squared](https://en.wikipedia.org/wiki/Dynamic_pressure).",
          "[Gain scheduling changes K as the vehicle changes](https://en.wikipedia.org/wiki/Gain_scheduling), and here Schedule sets K proportional to mass so K/I stays nearer a constant, while Fixed holds one K for the whole burn. The air term is written κ and restores in this scene, a teaching choice, since many real rockets are aerodynamically unstable.",
        ],
      ),
      {
        id: "auto",
        title: "Fixed K or K(m)",
        focus: ["K twists the nose toward the command", "κ = c v² is air stiffness", "Schedule scales K with mass"],
        segments: [
          { kind: "look", text: "Pitch is the nose angle and gain used is the live K on the right axis, so switching Schedule between fixed and K proportional to mass changes that gain, and speed v or air stiffness κ can be asked for on the chart." },
          {
            kind: "relation",
            tex: String.raw`m = 3 - 1.6\,t/8`,
            stake: "Mass falls in a straight line over eight seconds. Inertia is I = m/4, so the vehicle gets easier to twist as it lightens.",
            gloss: String.raw`$m$ is mass in kilograms.
$t$ is the clock in seconds.
$I$ is inertia.`,
          },
          {
            kind: "contrast",
            tex: String.raw`I\dot\omega = K(\theta_{\mathrm{cmd}} - \theta) - b\omega - \kappa\theta`,
            stake: "K times the miss twists the nose toward the command, b damps the pitch rate, and κθ is the air stiffness, which restores here because a positive κ pulls toward straight up, and that sign is a teaching choice.",
            gloss: String.raw`$K$ is the gain used.
$\omega$ is pitch rate.
$b$ damps that rate.
$\kappa$ is air stiffness.`,
          },
          {
            kind: "relation",
            tex: String.raw`\kappa = c\,v^{2}`,
            stake: "Air stiffness grows with speed squared, so early on K sets the pitch, and later, with the vehicle fast, κ eases the nose back from the command.",
            gloss: String.raw`$v$ is speed.
$c$ is the coefficient on that speed squared.`,
          },
          {
            kind: "relation",
            tex: String.raw`K = K_0\,m/m_0`,
            stake: "With Schedule on, the live gain tracks mass, so K/I changes less as the tank empties. With Schedule off, K stays at the Gain knob the whole burn.",
            gloss: String.raw`$K_0$ is the Gain knob.
$m_0$ is the start mass, 3 kg.`,
          },
          {
            kind: "trace",
            text: "With Schedule on, the gain used falls with mass while the pitch still rises toward 12° and then sags a little as κ grows, and with Schedule off the right-axis gain stays flat.",
          },
        ],
      },
    ],
  },
} satisfies Record<string, Reading>;
