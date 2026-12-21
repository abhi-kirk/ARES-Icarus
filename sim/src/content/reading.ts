import type { SceneId } from "../scenes";
import type { ReadingMap, Thread } from "./types";

// Public left-side copy. Tutor-only focus strings travel with each thread.
// The first block of a scene is the plain fundamental. The blocks under it carry the equations.

function plain(title: string, focus: string[], paragraphs: string[]): Thread {
  return {
    id: "eli5",
    title,
    focus,
    levels: ["beginner"],
    segments: paragraphs.map((text) => ({ kind: "look", text })),
  };
}

export const READING: ReadingMap = {
  state: {
    threads: [
      plain(
        "A pull toward rest",
        ["The spring pulls back toward the hanging point", "Height and rate together tell the next moment"],
        [
          "A spring pulls a mass back toward the place it hangs at rest, and [the pull is stronger the farther the mass sits from that place](https://en.wikipedia.org/wiki/Hooke%27s_law). Let go from above, and the mass falls through the rest point and keeps going, because it still has speed at the moment the pull passes through zero.",
          "Height is where the mass is and rate is how fast that height is changing, and [those two numbers are enough to know what the mass does next](https://www.fbswiki.org/wiki/index.php/System_Modeling): the same height with an upward rate climbs, and the same height with a downward rate falls. Drag the mass to set the start height, and the Rate knob ($v_0$) sets the start rate, so you can hold one height and leave two ways.",
        ],
      ),
      {
        id: "force",
        title: "The spring pulls home",
        focus: ["The force has the opposite sign from displacement", "Acceleration points back toward the rest point"],
        segments: [
          {
            kind: "look",
            text: "Start above the rest point and the mass is high, so the acceleration points back down, because the spring pulls toward the place it hangs.",
          },
          {
            kind: "look",
            text: "Position is one number, and a rocket or a spring also carries a direction of change and a force, which is why the next moment needs more than the height.",
          },
          {
            kind: "relation",
            tex: String.raw`m\ddot{x} = -kx`,
            stake: "The left side is mass times acceleration. The right side is a force proportional to height, and the minus sign points that force back toward the rest point. There is no friction damper here, so the force depends on the height alone.",
            gloss: String.raw`$m$ is the mass.
$k$ is the spring stiffness.
$x$ is height from the rest point.
A damper would add a force against rate; this scene leaves that term out.`,
          },
          {
            kind: "contrast",
            tex: String.raw`\ddot{x} = -x`,
            stake: "In this scene the mass and the stiffness are both one, so acceleration equals the height with the sign flipped, a positive height gives a negative acceleration, and a negative height gives a positive one.",
          },
          {
            kind: "trace",
            text: "Height and rate [trade roles through the cycle](https://en.wikipedia.org/wiki/Simple_harmonic_motion), so one is largest near the moments when the other crosses zero, and the pair is what the next moment does.",
          },
        ],
      },
      {
        id: "state",
        title: "State is the pair",
        focus: ["Height and rate together describe the state", "The phase loop is a state picture"],
        segments: [
          {
            kind: "look",
            text: "Height says where the mass is, and rate says what it is about to do.",
          },
          {
            kind: "look",
            text: "Two moments can share a height and carry different rates, so they leave in different directions.",
          },
          {
            kind: "relation",
            tex: String.raw`x = x_0\cos t + v_0\sin t \qquad v = -x_0\sin t + v_0\cos t`,
            stake: "The start height $x_0$ and start rate $v_0$ fix the whole orbit. The clock then chooses both numbers at once. If you know only height, you can miss whether the mass is climbing or falling.",
            gloss: String.raw`$x$ is height from rest.
$v$ is rate in meters per second.
$x_0$ is height at $t=0$.
$v_0$ is rate at $t=0$.
$t$ is the slider time.`,
          },
          {
            kind: "trace",
            text: "The live chart is that pair as one point: rate against height. The white dot is the state now, and as time moves the point loops. A larger $|x_0|$ or $|v_0|$ opens a bigger ellipse.",
          },
          {
            kind: "trace",
            text: "Set the same $x_0$ with two different $v_0$ values. The white dot leaves that height in two directions on the phase loop.",
          },
        ],
      },
    ],
  },
  step: {
    threads: [
      plain(
        "Explicit Euler and a growing orbit",
        ["Both updates use the old state", "That freezes a stale force, so energy grows"],
        [
          "This scene uses [explicit Euler](https://en.wikipedia.org/wiki/Euler_method): both the new rate and the new height are written from the values at the start of the step. The force is frozen for a whole $\\Delta t$, so the gold mass keeps a push that the true spring has already changed.",
          "On an undamped spring that frozen force adds mechanical energy. The pale ellipse is the true orbit. The blue path spirals out as energy grows. Semi-implicit Euler updates the rate first, then the height with that new rate, and stays nearer the ellipse. The Method knob switches those two updates.",
        ],
      ),
      {
        id: "step",
        title: "The computed mass waits",
        focus: ["Explicit Euler uses the old state", "Energy growth spirals the phase orbit"],
        segments: [
          {
            kind: "look",
            text: "The gold mass is the numerical orbit and the wire box follows the true spring, so on the chart the pale curve is the closed ellipse and the blue curve is the stepped orbit.",
          },
          {
            kind: "look",
            text: "Explicit Euler holds both height and rate from the start of the step. Semi-implicit updates rate first, then height.",
          },
          {
            kind: "relation",
            tex: String.raw`v_{n+1} = v_n - \Delta t\,x_n`,
            stake: "Explicit Euler: the new rate still uses the old height. For this spring the acceleration is $-x$, so the update subtracts $\\Delta t$ times the height at the start of the step.",
            gloss: String.raw`$n$ is the current step.
$\Delta t$ is the step length.
$x_n$ is height at the start of the step.
$v_n$ is rate at the start of the step.`,
          },
          {
            kind: "relation",
            tex: String.raw`x_{n+1} = x_n + \Delta t\,v_n`,
            stake: "Explicit Euler also trusts the old rate for the whole step. Semi-implicit would use $v_{n+1}$ here instead. A larger $\\Delta t$ makes either promise last longer.",
          },
          {
            kind: "relation",
            tex: String.raw`E = \tfrac12 v^2 + \tfrac12 x^2`,
            stake: "For this unit spring, energy is kinetic plus potential. Explicit Euler grows $E$ each step, so the phase orbit spirals out. The Energy readout tracks that growth.",
            gloss: String.raw`$E$ is mechanical energy.
$x$ is height.
$v$ is rate.`,
          },
          {
            kind: "trace",
            text: "Lengthen the step on Explicit Euler and the gold spiral opens. Switch Method to semi and the orbit stays closer to the pale ellipse.",
          },
        ],
      },
    ],
  },
  mass: {
    threads: [
      plain(
        "The same push, a lighter rocket",
        ["Burning fuel makes the vehicle lighter", "Height is speed accumulated over time"],
        [
          "[A rocket gets lighter while it burns, because the fuel it pushes with is leaving](https://en.wikipedia.org/wiki/Variable-mass_system). The same thrust on a lighter vehicle speeds it up more. When the tank is empty the thrust stops, and gravity is the force that remains.",
          "[Height is that speed, added up over the seconds the vehicle has been moving](https://en.wikipedia.org/wiki/Equations_of_motion). The path remembers every earlier push, so the climb can still be rising after the acceleration has already turned over.",
        ],
      ),
      {
        id: "tank",
        title: "The same thrust, a lighter mass",
        focus: ["Mass changes during the burn", "Thrust over mass sets acceleration"],
        segments: [
          {
            kind: "look",
            text: "The flame can stay steady while the rocket underneath it gets lighter, and a lighter rocket accelerates more under the same thrust because the fuel it is pushing with is leaving.",
          },
          {
            kind: "relation",
            tex: String.raw`m(t) = 1.5 + 1.5\,\max(0,\,1 - t/4)`,
            stake: "The dry vehicle is always there. The fuel disappears over four seconds, and after that the thrust is gone too.",
            gloss: String.raw`Mass is in kilograms.
The fuel term reaches zero at $4\,\mathrm{s}$.`,
          },
          {
            kind: "relation",
            tex: String.raw`a = F/m - g`,
            stake: "Thrust is the input and acceleration is what the vehicle feels, so the same $F$ produces less acceleration when $m$ is large.",
            gloss: String.raw`$F$ is thrust in newtons.
$g$ is $9.81\,\mathrm{m/s^2}$.`,
          },
          {
            kind: "trace",
            text: "Acceleration bends first, because the mass is falling while gravity stays put and the thrust ends at four seconds, and the rate follows that bend while the height is still catching up to a change that already happened.",
          },
        ],
      },
      {
        id: "integrate",
        title: "Motion is accumulated",
        focus: ["Acceleration changes rate", "Rate changes height"],
        segments: [
          {
            kind: "look",
            text: "A controller can ask for thrust now, and the height only feels that thrust after it has passed through acceleration and then through rate.",
          },
          {
            kind: "relation",
            tex: String.raw`\dot v = a \qquad \dot x = v`,
            stake: "Acceleration bends the rate first. Height follows only after rate has had time to accumulate.",
            gloss: String.raw`$x$ is height from the pad.
$v$ is vertical rate.`,
          },
          {
            kind: "trace",
            text: "When the rate crosses zero, the height has reached a turn. The chart lets you see that turn before the picture alone makes it obvious.",
          },
          {
            kind: "trace",
            text: "Upward motion with negative acceleration is the moment before the turn. The state holds the motion now and the motion that follows.",
          },
        ],
      },
    ],
  },
  engine: {
    threads: [
      plain(
        "The ask and the thrust",
        ["A command can jump", "Lead asks early so actual thrust is nearer when you need it"],
        [
          "You can ask an engine for a new thrust in an instant. [The engine reaches that thrust on its own time, closing the gap faster when it is farther behind, and slower when its lag is longer](https://en.wikipedia.org/wiki/Time_constant). It also has a limit, so a request past that limit stays at the limit.",
          "The vehicle feels the thrust the engine has already made. If you need that thrust at a marked time, [you ask early](https://en.wikipedia.org/wiki/Feed_forward_(control)) by about one $\\tau$ (the Lead knob). By the need mark, gold actual thrust has already climbed through most of a time constant.",
        ],
      ),
      {
        id: "lag",
        title: "The engine has to catch up",
        focus: ["Command and actual thrust are different", "Lead shifts the ask one τ early"],
        segments: [
          {
            kind: "look",
            text: "The pale command can jump because it is only a request. The rocket moves from the thrust the engine has actually made.",
          },
          {
            kind: "look",
            text: "[Any real actuator turns a decision into force through its own timing and limits](https://en.wikipedia.org/wiki/Actuator), so the gap between the command and the thrust is what the vehicle actually flies.",
          },
          {
            kind: "relation",
            tex: String.raw`\dot{F} = (u - F)/\tau`,
            stake: "The farther actual thrust is from the command, the faster it tries to close the gap. A larger $\\tau$ makes that catch-up slower.",
            gloss: String.raw`$u$ is the command.
$F$ is actual thrust.
$\tau$ is the lag time.`,
          },
          {
            kind: "contrast",
            tex: String.raw`0 \le F \le 50`,
            stake: "The command can ask for more than the engine can supply, the vehicle feels the clamped value, and the Command aside marks the ceiling.",
          },
          {
            kind: "trace",
            text: "With Lead off, the ask and the need share one mark. With Lead on, the ask moves one $\\tau$ earlier and a need mark stays at 0.4 s so you can compare gold thrust at that instant.",
          },
          {
            kind: "trace",
            text: "Flip Lead on and scrub to the need mark. Actual thrust sits higher than the naive step, because the engine has already been catching up.",
          },
        ],
      },
      {
        id: "motion",
        title: "The state follows actual thrust",
        focus: ["Actual thrust drives acceleration", "Leading the lag is what control owes the actuator"],
        segments: [
          {
            kind: "look",
            text: "A slow engine changes when acceleration arrives, so the whole trajectory changes.",
          },
          {
            kind: "look",
            text: "This is the burn's motion chain with an actuator in front of it. The command sits upstream of the state.",
          },
          {
            kind: "relation",
            tex: String.raw`\dot v = F/m - g \qquad \dot x = v`,
            stake: "The same chain from the burn is still here. Actual thrust changes acceleration, acceleration changes rate, and rate changes height. Mass is 2.5 kg.",
            gloss: String.raw`$F$ is actual thrust.
$m$ is 2.5 kg.
$g$ is gravity.`,
          },
          {
            kind: "trace",
            text: "When actual thrust lags behind the command, the height trace is late for the same reason.",
          },
          {
            kind: "trace",
            text: "That lateness is what the next chapter's loop has to respect. A perfect command sent at the need time is still late once the engine is in the way; Lead is the first fix.",
          },
        ],
      },
    ],
  },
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
  turnFrames: {
    threads: [
      plain(
        "A body arrow and its world numbers",
        ["A body direction is fixed on the rocket", "Yaw changes the world numbers that describe it"],
        [
          "A direction painted on the rocket is one arrow, and it turns when the rocket yaws because it is part of the rocket. [The world describes that same arrow with two numbers, how much of it points to the side and how much of it points forward](https://en.wikipedia.org/wiki/Rotation_matrix).",
          "Yaw changes those two numbers and leaves the arrow on the body the same length. At zero yaw the arrow is entirely the world's forward axis. The yaw knob is how far the body has turned.",
        ],
      ),
      {
        id: "frames",
        title: "Yaw changes the world numbers",
        focus: ["A body axis is fixed on the rocket", "Its world components change with yaw"],
        segments: [
          { kind: "look", text: "The gold arrow is painted on the rocket, so it turns when the rocket yaws, and the pale arrow is the world's side axis, which stays put while the rocket yaws." },
          {
            kind: "relation",
            tex: String.raw`\mathbf{r}_{\mathrm{world}} = R(\psi)\,\mathbf{r}_{\mathrm{body}}`,
            stake: "The arrow itself is unchanged. The rotation is what makes its world components move.",
          },
          {
            kind: "trace",
            text: "World X and world Z are the two numbers that describe that one body arrow after the yaw. When the yaw is zero they are 1 and 0.",
          },
        ],
      },
    ],
  },
  turnLock: {
    threads: [
      plain(
        "Two hinges become one",
        ["Pitch lifts the nose toward straight up", "At straight up, roll and yaw are the same turn"],
        [
          "[Pitch, yaw, and roll are three hinges](https://en.wikipedia.org/wiki/Euler_angles): pitch lifts the nose up from the horizon toward straight up, yaw spins the vehicle about the vertical, and roll spins it about the nose.",
          "While the nose is out on the horizon, those last two hinges point different ways, and a roll is a different turn from a yaw. When the nose reaches straight up, the nose and the vertical are the same line, so a roll and a yaw have become [the same command](https://en.wikipedia.org/wiki/Gimbal_lock). The pitch knob carries the nose along that rise.",
        ],
      ),
      {
        id: "lock",
        title: "Two axes become one",
        focus: ["Pitch carries the nose up from the horizon", "At 90 degrees roll and yaw share an axis"],
        segments: [
          { kind: "look", text: "The pale arrow is vertical, which is the yaw axis, and the gold arrow is the nose, which is the roll axis." },
          { kind: "look", text: "Pitch is the angle that lifts the nose off the horizon toward the vertical arrow." },
          {
            kind: "relation",
            tex: String.raw`\gamma = 90^\circ - \theta`,
            stake: "The gap between the nose and the vertical axis shrinks one degree for every degree of pitch.",
          },
          {
            kind: "trace",
            text: "At 90 degrees of pitch the gap is zero. A roll about the nose and a yaw about vertical are the same turn.",
          },
        ],
      },
    ],
  },
  turnQuat: {
    threads: [
      plain(
        "A pitch that stays finite past vertical",
        ["Half the angle sets a cosine and a sine", "Those numbers stay ordinary through straight up"],
        [
          "The nose can take the same rise as in the lock scene and keep going past straight up. Stored as three hinges, that passage is the moment two hinges become one and a small extra pitch is hard to name.",
          "Stored as [the cosine and the sine of half the pitch](https://en.wikipedia.org/wiki/Quaternions_and_spatial_rotation), the same passage is two ordinary numbers that trade off smoothly. The body still has a direction on the other side of vertical. The pitch knob sets how far past that point the nose goes.",
        ],
      ),
      {
        id: "quaternion",
        title: "The same pitch, past vertical",
        focus: ["A pitch is half-angle cosine and sine", "The numbers stay finite through vertical"],
        segments: [
          { kind: "look", text: "The nose takes the same path as in the lock scene, and it is allowed to keep going past vertical." },
          {
            kind: "relation",
            tex: String.raw`q = \cos(\theta/2) + \sin(\theta/2)\,\mathbf{k}`,
            stake: "One pitch about a fixed axis is two numbers, the cosine and the sine of half the pitch.",
          },
          {
            kind: "contrast",
            tex: String.raw`\theta = 90^\circ`,
            stake: "Euler yaw and roll become the same command here. The quaternion components keep their roles and stay finite.",
          },
          {
            kind: "trace",
            text: "Watch quat w fall and quat z rise as the nose passes vertical. The body still has a direction on the other side.",
          },
        ],
      },
    ],
  },
  turnSpin: {
    threads: [
      plain(
        "A spin that nobody is changing",
        ["Zero torque leaves the spin rate constant", "Angle is that rate times time"],
        [
          "[Torque is zero, so the rocket keeps the spin it already has](https://en.wikipedia.org/wiki/Angular_momentum). The stripe walks around the body at that one pace, and the pace itself stays put.",
          "[The angle is the pace times how long the rocket has been turning](https://en.wikipedia.org/wiki/Angular_velocity). A faster spin draws a steeper climb in angle and leaves the spin as a flat line at a new height. The spin knob is that pace.",
        ],
      ),
      {
        id: "spin",
        title: "A rate that stays put",
        focus: ["No torque leaves the spin rate constant", "Angle is rate times time"],
        segments: [
          { kind: "look", text: "The stripe walks around the body at one pace, and the spin stays at that pace because the torque is zero." },
          {
            kind: "relation",
            tex: String.raw`\theta = \omega t`,
            stake: "A constant rate draws a straight ramp in angle. The slope of that ramp is the spin.",
          },
          {
            kind: "trace",
            text: "Drag the rocket and the angle ramp gets steeper, while the spin trace stays flat at a new height because the rate itself is unchanged.",
          },
        ],
      },
    ],
  },
  turnInertia: {
    threads: [
      plain(
        "The same twist, a heavier reluctance",
        ["Torque changes the spin", "Inertia is how hard that change is"],
        [
          "[Torque is a twist](https://en.wikipedia.org/wiki/Torque) that changes how fast the rocket is spinning, and [inertia is the rocket's reluctance to that change](https://en.wikipedia.org/wiki/Moment_of_inertia), so the same twist produces a smaller change in spin when the inertia is larger.",
          "Here the twist stays at a steady 2 newton-meters, so the spin climbs in a straight line and the slope of that line is the twist divided by the inertia. A larger inertia reaches the same angle later. The inertia knob is that reluctance.",
        ],
      ),
      {
        id: "inertia",
        title: "The same torque, a different inertia",
        focus: ["Torque equals inertia times angular acceleration", "More inertia climbs more slowly"],
        segments: [
          { kind: "look", text: "The torque stays at 2 N·m. The rocket speeds up, and how quickly it speeds up is the inertia." },
          {
            kind: "relation",
            tex: String.raw`\tau = I \alpha`,
            stake: "Angular acceleration is the torque divided by the inertia. The spin rate is that acceleration times time.",
          },
          {
            kind: "trace",
            text: "A larger inertia makes the spin trace shallower and the angle arrive later.",
          },
        ],
      },
    ],
  },
  turnGimbal: {
    threads: [
      plain(
        "Two engines, one allocation",
        ["Commands are side force and moment", "An allocation matrix picks two signed gimbal angles"],
        [
          "A flight computer asks for a sideways shove and a twist. [Two nozzles share that ask](https://en.wikipedia.org/wiki/Control_allocation): each can tilt left or right, and each stops at an actuator limit.",
          "The solve maps the two commands onto δ₁ and δ₂, so a common tilt builds side force and a differential tilt builds moment, and when a command needs more tilt than ±15° that gimbal clips and the delivered force or moment falls short.",
        ],
      ),
      {
        id: "gimbal",
        title: "Allocate, then clip",
        focus: ["Fy and M are the commands", "δ₁ and δ₂ come from an allocation matrix", "Each actuator stops at ±15°"],
        segments: [
          { kind: "look", text: "Side force and moment on the chart are what the clipped gimbals deliver, pitch is δ₁ and angle is δ₂, and dragging Side Fy or setting Moment M on the second slider is how the two commands move." },
          {
            kind: "relation",
            tex: String.raw`\begin{bmatrix} F_y \\ M \end{bmatrix} = \begin{bmatrix} T & T \\ T\ell & -T\ell \end{bmatrix}\begin{bmatrix} \delta_1 \\ \delta_2 \end{bmatrix}`,
            stake: "In the small-angle model, the sum of the gimbals sets side force and the difference sets moment. T is thrust per engine and ℓ is the lever to the center of mass. The scene then uses sin δ for the delivered numbers.",
            gloss: String.raw`$T$ is thrust on each engine.
$\ell$ is the moment arm.
$\delta_1$ and $\delta_2$ are the gimbal angles.`,
          },
          {
            kind: "contrast",
            tex: String.raw`|\delta_i| \le 15^\circ`,
            stake: "Each actuator is signed and hard-limited. A large Side Fy with a large Moment M can demand more than ±15° on one engine; that engine clips and the traces sit below the unsaturated ask.",
            gloss: String.raw`$\delta_i$ is either gimbal angle.`,
          },
          {
            kind: "trace",
            text: "A pure side command drives δ₁ ≈ δ₂ and a pure moment command drives δ₁ ≈ −δ₂, so mixing both makes one angle hit ±15° first while the other still has room.",
          },
        ],
      },
    ],
  },
  turnAir: {
    threads: [
      plain(
        "Where the air pushes",
        ["Aerodynamic force acts at the center of pressure", "The moment restores when that point is behind the mass"],
        [
          "Air pushes on the rocket at the [center of pressure](https://en.wikipedia.org/wiki/Center_of_pressure_(fluid_mechanics)), which is its own point, separate from the center of mass. The rocket's lean against the air is the [angle of attack](https://en.wikipedia.org/wiki/Angle_of_attack).",
          "If the center of pressure sits behind the center of mass, that push [twists the nose back toward the wind](https://en.wikipedia.org/wiki/Static_margin), and the lean swings back through zero. If the center of pressure sits ahead of the mass, the same push twists the nose farther out, and the lean grows. The margin knob moves the center of pressure from one side of the mass to the other.",
        ],
      ),
      {
        id: "pressure",
        title: "The moment and the margin",
        focus: ["Aerodynamic force acts at the center of pressure", "The moment restores when that point is behind the mass"],
        segments: [
          { kind: "look", text: "The gold mark is the center of mass, the pale blue mark is the center of pressure, and the rocket's lean is the angle of attack." },
          {
            kind: "relation",
            tex: String.raw`M = -q S d\, C_{N\alpha}\, \alpha\, \sigma`,
            stake: "The moment is proportional to the angle of attack $\\alpha$. Dynamic pressure $q$ grows with speed squared, $S$ is a reference area, and $d$ is a length, so together they scale how hard the air pushes. $C_{N\\alpha}$ is how steeply that push grows with angle. The minus sign and a positive margin $\\sigma$ make the moment oppose the lean.",
            gloss: String.raw`$\sigma$ is the margin.
Positive $\sigma$ puts the center of pressure behind the center of mass.`,
          },
          {
            kind: "contrast",
            tex: String.raw`\sigma < 0`,
            stake: "Move the center of pressure ahead of the mass and the moment has the same sign as the angle. The lean grows.",
          },
          {
            kind: "trace",
            text: "With a positive margin the angle of attack swings back through zero. With a negative margin the lean keeps growing.",
          },
        ],
      },
    ],
  },
  turnSlosh: {
    threads: [
      plain(
        "Fuel that can still move",
        ["The tank drains from the bottom", "The fuel that remains shifts the center of mass"],
        [
          "[Fuel in a tank is free to swing](https://en.wikipedia.org/wiki/Slosh_dynamics). The vehicle's [center of mass moves sideways with that swing](https://en.wikipedia.org/wiki/Center_of_mass), by the fuel's share of the whole mass. A full tank can shift the vehicle more than a nearly empty one.",
          "The tank drains from the bottom, so the fuel that remains rides higher as the burn goes on, and there is less of it. The swing can stay large while the shift of the center of mass shrinks. The swing knob is how far that remaining fuel rocks.",
        ],
      ),
      {
        id: "slosh",
        title: "Fuel that is still free to move",
        focus: ["The tank drains from the bottom", "The fuel that remains can swing and shift the center of mass"],
        segments: [
          { kind: "look", text: "The gold slug is the fuel still in the tank, so it swings, and it rides higher as the tank empties from the bottom." },
          {
            kind: "relation",
            tex: String.raw`x_{\mathrm{cm}} = \frac{m_{\mathrm{fuel}}}{m}\, x_{\mathrm{slug}}`,
            stake: "The vehicle center of mass moves sideways by the fuel's share of the mass.",
          },
          {
            kind: "trace",
            text: "The fuel trace falls as the burn goes on. The offset trace keeps the swing, and its size shrinks because there is less fuel left to move.",
          },
        ],
      },
    ],
  },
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
  desCost: {
    threads: [
      plain(
        "A cost that sets the gain",
        ["The weight on height sets the gain", "The cost does not contain the ground"],
        [
          "A landing can be scored by how far the height sits from the pad and by how much thrust you spend getting there, and [those weights choose the gain that pulls the vehicle home](https://en.wikipedia.org/wiki/Linear-quadratic_regulator).",
          "A heavier weight on height makes a stronger gain, so the fall is checked sooner and the thrust peaks later and higher. Thrust cannot go below zero, so a strong early pull that would want negative thrust just sits on that floor. The score has no ground in it, so a hard pull can pass through the pad and come back.",
        ],
      ),
      {
        id: "gain",
        title: "The weight sets both gains",
        focus: ["kp grows with the square root of q/r", "kd brakes the rate", "thrust floors at zero"],
        segments: [
          {
            kind: "look",
            text: "The vehicle starts 18 m up, already falling at 6 m/s. The gain is the only thing steering it, on a mass of 2 kg.",
          },
          {
            kind: "relation",
            tex: String.raw`u = -k_p h - k_d v`,
            stake: "u is the acceleration left after gravity. It pulls height toward the pad and brakes a downward rate. Thrust is that acceleration plus gravity, times the mass, then floored at zero.",
            gloss: String.raw`$u$ is the extra acceleration.
$h$ is height.
$v$ is the climb rate.
$k_p$ acts on height.
$k_d$ acts on rate.`,
          },
          {
            kind: "relation",
            tex: String.raw`k_p = \sqrt{q/r},\quad k_d = \sqrt{2 k_p}`,
            stake: "q is the weight on height and r is the weight on thrust. A larger q, or a smaller r, raises the height gain. The rate gain is the square root of twice that, so a fast fall gets a brake that matches the height gain.",
            gloss: String.raw`$q$ is the weight on height.
$r$ is the weight on thrust.`,
          },
          {
            kind: "trace",
            text: "At two seconds a weight of 1 has the height near 3 m, and a weight of 4 has it under 1 m. Both traces can cross the pad. Raising q can keep thrust on the zero floor at the start, then peak later and higher once the demand rises.",
          },
        ],
      },
    ],
  },
  desPath: {
    threads: [
      plain(
        "Walls on the way down",
        ["Thrust has a floor and a ceiling", "The cone keeps the path over the pad"],
        [
          "Thrust can only be so small and so large, and the vehicle has to stay inside [a cone that opens upward from the pad](http://www.larsblackmore.com/iee_tcst13.pdf), because outside that cone the pad is no longer under the vehicle in the way the landing allows.",
          "A tight cone meets the vehicle early and pushes the path onto the wall. A wide cone leaves room to come in on the guidance, and the wall stays pale and unused.",
        ],
      ),
      {
        id: "cone",
        title: "The cone and the thrust ring",
        focus: ["Downrange is limited by height and the cone angle", "Thrust magnitude stays between two bounds"],
        segments: [
          {
            kind: "look",
            text: "The vehicle starts 4 m downrange and 36 m up, inside an 8° cone. The pale wall on the chart is the allowed |x| at the current height.",
          },
          {
            kind: "relation",
            tex: String.raw`|x| \le z \tan\theta`,
            stake: "x is downrange, z is height, and θ is the cone angle from vertical, so at a given height the vehicle may sit no farther from the pad than the height times the tangent of that angle, and past the wall a sideways acceleration pushes it back in while the chart marks outside cone.",
            gloss: String.raw`$\theta$ is the cone angle.
$x$ is downrange.
$z$ is height.`,
          },
          {
            kind: "relation",
            tex: String.raw`6 \le \|T\| \le 55`,
            stake: "T is the thrust vector in newtons, the floor keeps a push on the engine, and the ceiling is as hard as this engine pushes, so the cone is the knob and the thrust bounds stay put.",
            gloss: String.raw`$\|T\|$ is the size of the thrust.`,
          },
          {
            kind: "trace",
            text: "A 10° cone pulls the vehicle toward the wall early, a 35° cone leaves more room so downrange stays well inside the pale wall, and opening past about 35° does not change the path further.",
          },
        ],
      },
    ],
  },
  desLoss: {
    threads: [
      plain(
        "A ring of allowed thrust",
        ["Allowed thrust is a ring", "The slack stays equal to the thrust you fly"],
        [
          "The thrusts you may use form a ring. The hole in the middle is every push smaller than the floor, and the outside of the ring is every push larger than the engine. [A relaxed problem fills that hole and still charges you for a slack at least as large as the floor](http://www.larsblackmore.com/iee_tcst13.pdf).",
          "On this descent the thrust you see stays on that charge. It matches the command while the command sits outside the hole. Raise the floor until it crosses the command, and the early push is lifted onto the rim. Lift it far enough and the vehicle leaves the pad.",
        ],
      ),
      {
        id: "ring",
        title: "The slack and the rim",
        focus: ["The cost pays for the slack", "The flown thrust stays at least as large as the floor"],
        segments: [
          {
            kind: "look",
            text: "Command is the push the guidance asked for and thrust is the push after the floor and the ceiling, so they share a line while the floor sits under the whole burn.",
          },
          {
            kind: "relation",
            tex: String.raw`\|T\| \le \sigma,\quad T_{\min} \le \sigma \le T_{\max}`,
            stake: "σ is the slack, the push you pay for. T is the thrust vector. The first inequality lets the real push sit inside the circle of radius σ, which fills the hole. The second keeps the slack between the floor and the ceiling. The cost adds σ up over the flight, so a larger slack costs more fuel.",
            gloss: String.raw`$\sigma$ is the slack.
$T_{\min}$ is the floor.
$T_{\max}$ is the ceiling.`,
          },
          {
            kind: "relation",
            tex: String.raw`\|T\| = \sigma`,
            stake: "The landing you see puts the thrust on the slack. A command inside the hole is raised to the floor, and then the slack is that floor. A command between the floor and the ceiling is flown as itself, and the slack equals it. For minimum fuel the optimum never wastes slack above |T|, so the relaxation is exact: the ring and the filled disc share the same cheapest path.",
          },
          {
            kind: "trace",
            text: "With the floor near 12 N the thrust matches the command and the vehicle meets the pad. Raise the floor to 20 N and thrust rides the rim while command can climb past the 55 N ceiling. The height and rate readouts show whether that still lands.",
          },
        ],
      },
    ],
  },
  desScvx: {
    threads: [
      plain(
        "Each pass steps toward the pad",
        ["Each pass builds a new thrust near the last one", "A trust region limits how far that step may go"],
        [
          "The first thrust is only a weak upward push, smaller than the weight, so the rocket falls through the pad. [Successive convexification flies that profile, solves a pad-aiming subproblem (stand-in for the convex program), and steps toward it](https://arxiv.org/abs/1608.05133).",
          "The new thrust is not free to jump to the full solve. A trust region caps how far each sample may move, and a small virtual vertical slack can close leftover pad error once the step is already near the pad. If the trial flight is worse, the step is rejected and the region shrinks.",
        ],
      ),
      {
        id: "pass",
        title: "Solve, trust, slack, accept",
        focus: ["The subproblem aims at the pad", "The trust region limits the thrust step", "Virtual slack closes leftover miss"],
        segments: [
          {
            kind: "look",
            text: "The solid height is the pass you are on and the dashed height is the pass before it, and on the first pass the two lines are the same weak push.",
          },
          {
            kind: "relation",
            tex: String.raw`\|T_{k+1} - T_k\| \le \Delta_k`,
            stake: "$T_k$ is the thrust profile on this pass, the solved pad-aiming thrust is pulled back so the step stays inside a trust radius $\\Delta_k$, and an accepted trial grows $\\Delta$ while a rejected trial shrinks it.",
            gloss: String.raw`$k$ is the pass.
$\Delta_k$ is the trust radius.`,
          },
          {
            kind: "relation",
            tex: String.raw`a = -6r/t_f^{2} - 4v/t_f`,
            stake: "The pad-aiming subproblem uses this acceleration from the state and the time left. Virtual slack then adds a small vertical push when the trust-limited trial still ends a little off the pad.",
            gloss: String.raw`$t_f$ is the time left.
$r$ is the distance still to the pad.
$v$ is the speed.`,
          },
          {
            kind: "trace",
            text: "Pass 1 falls well under the pad. Later passes cut that miss until the height meets the pad. The aside reports end-height error, the trust radius, and whether the step out of that pass was accepted.",
          },
        ],
      },
    ],
  },
  desGusto: {
    threads: [
      plain(
        "A hard trust region",
        ["Each iterate stays inside a hard trust region", "A bad trial shrinks Δ; a good one can grow it"],
        [
          "GuSTO starts from a weak first push and iterates. Each step linearizes about the path just flown, takes a hard trust-limited correction, and keeps the step only when a merit test (end-height error) improves. [There is no virtual control; feasibility is enforced by the trust region and the accept/reject rule](https://arxiv.org/abs/1903.00155).",
          "A modest starting Δ can walk toward the pad. A huge starting Δ trusts a local model that is wrong far from the path, so the trial overshoots and is rejected. The dashed height is the weak first push.",
        ],
      ),
      {
        id: "region",
        title: "Why a huge region can fail",
        focus: ["Δ is a hard cap on the thrust step", "Merit accepts or shrinks", "Too large a step trusts a bad local model"],
        segments: [
          {
            kind: "look",
            text: "The first push is 14 N straight up, under the weight of the 2 kg vehicle, the solid height is after a few GuSTO iterates, and the dashed height is that first push, so drag the trust knob to change how large a step the local model is allowed.",
          },
          {
            kind: "relation",
            tex: String.raw`\|T_{\mathrm{new}} - T_{\mathrm{old}}\| \le \Delta`,
            stake: "Δ is the trust region in newtons. The local pad-aim about the flown path proposes T_new. If the trial end-height error is worse than the current flight, GuSTO rejects the step and shrinks Δ.",
            gloss: String.raw`$\Delta$ is the trust region.
$T_{\mathrm{old}}$ is the thrust on this iterate.
$T_{\mathrm{new}}$ is the trial thrust.`,
          },
          {
            kind: "trace",
            text: "A starting region near 2–3 N improves the fall toward the pad. A starting region near 6 N takes a huge step on a bad local model, overshoots, and the merit test rejects it. The aside counts accepts and rejects.",
          },
        ],
      },
    ],
  },
  desReplan: {
    threads: [
      plain(
        "The plan is for the state you have",
        ["A gust changes the sideways speed", "Limits can make a recovery impossible"],
        [
          "A plan is a thrust that would reach the pad from the state you have now. [Recomputing that plan as the clock runs is the idea behind model predictive control](https://en.wikipedia.org/wiki/Model_predictive_control).",
          "At 2.2 seconds a sideways gust changes the speed. The live plan turns to cancel it, but thrust stays at or under 40 N and the tilt stays inside a 12° cone from vertical. The dashed downrange is the plan that never felt the gust. A large gust saturates those limits and misses the pad.",
        ],
      ),
      {
        id: "gust",
        title: "Replan inside the limits",
        focus: ["The gust is added to sideways speed", "Thrust and cone caps bind on large gusts", "A miss means the limits were not enough"],
        segments: [
          {
            kind: "look",
            text: "Downrange is the live plan after the gust and the dashed line is the plan that never felt it, with markers for the gust, an outside-cone moment, and a miss when the end is off the pad.",
          },
          {
            kind: "relation",
            tex: String.raw`a = -6r/t_f^{2} - 4v/t_f`,
            stake: "The acceleration is rebuilt from the distance and the speed the vehicle has now, and from the time left. After the gust, v includes the new sideways speed. The commanded thrust is then clipped to 40 N and to the 12° cone.",
            gloss: String.raw`$r$ is the distance still to the pad.
$v$ is the speed, gust included.
$t_f$ is the time left.`,
          },
          {
            kind: "trace",
            text: "A gust of 6 m/s recovers under the limits, and a gust of 14 m/s drives the vehicle outside the cone, saturates thrust, and ends off the pad, because a replan helps only while the limits still have room.",
          },
        ],
      },
    ],
  },
  desMiss: {
    threads: [
      plain(
        "When no soft landing exists",
        ["Soft landing needs |rate| ≤ 0.5 m/s at the pad", "Fuel-out and a hard ceiling are two ways to miss"],
        [
          "A soft landing here means the vehicle reaches the pad with $|\\dot z| \\le 0.5\\,\\mathrm{m/s}$, and anything faster is a miss. Fuel is one way to fail, because [each newton of thrust spends budget](https://en.wikipedia.org/wiki/Tsiolkovsky_rocket_equation) and when the tank is empty the thrust is gone.",
          "The other way is [infeasibility](https://en.wikipedia.org/wiki/Feasible_region): the Cause knob sets a ceiling of 18 N that cannot kill this fall from 45 m / −3 m/s. Status reads INFEASIBLE because no thrust history under that bound meets the soft-landing speed.",
        ],
      ),
      {
        id: "budget",
        title: "Thrust spends the budget",
        focus: ["Fuel-out is a miss when impact speed exceeds 0.5 m/s", "A hard ceiling is INFEASIBLE"],
        segments: [
          {
            kind: "look",
            text: "The fall starts 45 m up at −3 m/s, Cause set to fuel uses the Fuel knob, and Cause set to ceiling locks thrust at or under 18 N with ample fuel.",
          },
          {
            kind: "relation",
            tex: String.raw`\dot m_f = -T / v_e`,
            stake: "In fuel mode, $m_f$ is the budget left. At zero fuel the thrust is zero for the rest of the flight. Soft landing still needs $|\\dot z| \\le 0.5\\,\\mathrm{m/s}$ at the pad.",
            gloss: String.raw`$m_f$ is fuel left.
$T$ is thrust.
$v_e$ is exhaust speed, $280\,\mathrm{m/s}$.`,
          },
          {
            kind: "contrast",
            tex: String.raw`| \dot z(t_f) | \le 0.5`,
            stake: "That is the touchdown-speed criterion. Status soft / miss / INFEASIBLE is judged from the rate when height first hits the pad.",
            gloss: String.raw`$t_f$ is touchdown.
$0.5\,\mathrm{m/s}$ is the soft limit in this scene.`,
          },
          {
            kind: "trace",
            text: "Fuel of 0.4 kg misses, fuel near 0.7 kg is soft, and flipping Cause to ceiling is INFEASIBLE with the impact still fast.",
          },
        ],
      },
    ],
  },
  propEq: {
    threads: [
      plain(
        "Exhaust speed and the mass ratio",
        ["Final speed follows the exhaust speed and the mass ratio", "The tank gets lighter, so the same push accelerates more"],
        [
          "A rocket gets its speed by throwing mass out the back, so the faster that mass leaves, and the larger the share of the rocket that is propellant, the more speed the rocket keeps. [The rocket equation](https://en.wikipedia.org/wiki/Tsiolkovsky_rocket_equation) is that trade, with gravity off and no air in this scene.",
          "Drag the rocket to change the mass ratio. At 4, a 4000 kg rocket finishes at 1000 kg. The Isp knob is [how long one kilogram of propellant can produce one newton](https://en.wikipedia.org/wiki/Specific_impulse): 300 s here, which is an exhaust speed of 2942 m/s. The burn takes 10 s and the final speed is 4078 m/s.",
        ],
      ),
      {
        id: "log",
        title: "Speed is a logarithm",
        focus: ["Final speed is ve times ln of the mass ratio", "Acceleration rises as the mass falls", "Doubling the ratio adds ve ln 2"],
        segments: [
          {
            kind: "look",
            text: "Speed climbs as a curve, and acceleration climbs with it. The rocket is lightest at the end, so the last seconds are the hardest push.",
          },
          {
            kind: "relation",
            tex: String.raw`\Delta v = v_e \ln\frac{m_0}{m_f} \qquad v_e = I_{sp}\, g_0`,
            stake: "The final speed is the exhaust speed times the natural log of the mass ratio, specific impulse turns into an exhaust speed through standard gravity, 9.80665 m/s², and in this scene that g0 only defines ve because the rocket is in free space.",
            gloss: String.raw`$v_e$ is the exhaust speed.
$I_{sp}$ is the specific impulse.
$g_0 = 9.80665\,\mathrm{m/s^2}$.
$m_0$ is 4000 kg. $m_f = m_0$ divided by the ratio.`,
          },
          {
            kind: "relation",
            tex: String.raw`a = \frac{v_e \dot m}{m}`,
            stake: "Acceleration is the exhaust speed times the mass-flow rate, divided by the mass that is left. At ratio 4 and 300 s the burn starts at 221 m/s² and ends at 883 m/s². While gravity is off, the burn time drops out of the final speed: the same ratio and the same exhaust speed finish together.",
            gloss: String.raw`$\dot m$ is how fast the tank empties.
The default tank empties 3000 kg in 10 s, so $\dot m = 300\,\mathrm{kg/s}$.`,
          },
          {
            kind: "trace",
            text: "Doubling Isp doubles the final speed, because $v_e$ is proportional to $I_{sp}$. Raising the ratio from 2 to 4 adds $v_e \\ln 2 = 2040\\,\\mathrm{m/s}$, and the speed goes from 2039 m/s to 4078 m/s.",
          },
        ],
      },
    ],
  },
  propNozzle: {
    threads: [
      plain(
        "The bell and the air",
        ["Thrust is exhaust momentum plus a pressure push on the bell", "The best push is where the exit pressure matches the air"],
        [
          "The exhaust leaves through a bell. A wider bell lets the gas expand further, which raises the speed of the exhaust and lowers the pressure at the lip. [That lip pressure, set against the air outside, pushes on the bell](https://en.wikipedia.org/wiki/Rocket_engine_nozzle).",
          "Drag sets the expansion, the exit area divided by the throat area. This rocket is on a clock from the pad to 60 km in 12 s, and the air thins as it climbs. At expansion 16 the sea-level specific impulse is 295 s and the vacuum value on the same engine is 326 s. The pressure push is zero at 4.2 km, where the exit pressure equals the air.",
        ],
      ),
      {
        id: "bell",
        title: "Momentum plus pressure",
        focus: ["Thrust has a momentum term and a pressure term", "Isp is thrust per unit of weight flow", "A separated plume leaves the ideal term behind"],
        segments: [
          {
            kind: "look",
            text: "Isp starts at the sea-level value and climbs toward the vacuum value as the air thins. The pressure term crosses zero at the matched mark.",
          },
          {
            kind: "relation",
            tex: String.raw`T = \dot m v_e + (p_e - p_a) A_e \qquad I_{sp} = \frac{T}{\dot m g_0}`,
            stake: "The first term is the momentum leaving every second. The second term is the pressure difference across the exit area. When $p_e = p_a$ that term is zero and the bell is matched. A wide bell at the pad has $p_e < p_a$, so the pressure term is negative and the sea-level Isp sits below the vacuum Isp.",
            gloss: String.raw`$\dot m = 25\,\mathrm{kg/s}$.
$p_e$ is the pressure at the lip.
$p_a = 101325\,\mathrm{e}^{-h/8500}$ pascals, with $h$ in metres.
$A_e$ is the exit area.
The chamber is 9.7 MPa and 3600 K, with $\gamma = 1.22$ and $R = 380\,\mathrm{J/(kg\cdot K)}$.
The matched altitude at expansion 16 is 4.2 km.`,
          },
          {
            kind: "trace",
            text: "Open the bell and the vacuum Isp rises, while the sea-level number falls. At expansion 80 the ideal sea-level Isp is 197 s and the vacuum Isp is 350 s. The exit pressure there is already under 0.4 of the sea-level air, which is where a real plume separates. The curve stays on the ideal term past that point, and the aside says so.",
          },
        ],
      },
    ],
  },
  propStage: {
    threads: [
      plain(
        "Drop the empty shell",
        ["Two stages leave the lower structure behind", "The speeds match until the drop"],
        [
          "One tank has to carry its empty shell for the whole burn, while two stages burn, drop the lower shell, and let the upper burn push a lighter vehicle, which is [staging](https://en.wikipedia.org/wiki/Multistage_rocket).",
          "Both vehicles carry 1000 kg of payload and 8000 kg of propellant, and both throw the exhaust at 2942 m/s. Structure is 0.08 kg of dry mass for each kilogram of propellant in that stage. At a split of 0.75 the first burn is 2865 m/s and the second is 2948 m/s, 5814 m/s together. The pale vehicle keeps the shell and ends at 5211 m/s. Until the drop, both have burned the same propellant from the same mass, so the traces lie on each other.",
        ],
      ),
      {
        id: "split",
        title: "Two logs, then add",
        focus: ["Each burn is its own rocket equation", "Zero structure makes the split irrelevant", "The fastest split sits near 0.76"],
        segments: [
          {
            kind: "look",
            text: "The lower stage peels off at the marker and stays there while the upper stage keeps climbing, and the pale vehicle is the one tank that never drops anything.",
          },
          {
            kind: "relation",
            tex: String.raw`\Delta v = v_e \ln\frac{m_0}{m_b} + v_e \ln\frac{m_b'}{m_f}`,
            stake: "Each stage spends its own propellant, and the speeds add. $m_b$ is the stack at the end of the first burn, still holding the lower shell. $m_b'$ is the upper stage after that shell is gone. The single-stage vehicle uses one log from the full stack down to the payload plus every shell.",
            gloss: String.raw`$v_e = 2942\,\mathrm{m/s}$.
The split is the share of the 8000 kg that rides in the first stage.
Structure $k$ is kilograms of dry mass per kilogram of propellant in that stage.`,
          },
          {
            kind: "trace",
            text: "Set structure to 0 and both vehicles end at 6464 m/s, which is $2942 \\ln 9$, because there is nothing to drop and the split stops mattering, while at 0.08 the split that finishes fastest is 0.76.",
          },
        ],
      },
    ],
  },
  propLoss: {
    threads: [
      plain(
        "Gravity takes a share",
        ["The free-space speed is 4078 m/s", "A longer burn hands more of it to gravity"],
        [
          "The rocket equation's 4078 m/s is the speed this tank would have in free space, and pointing the same burn straight up means [gravity pulls for the whole time the engine is on](https://en.wikipedia.org/wiki/Gravity_drag), so a longer burn gives gravity longer.",
          "Full thrust is 80 kN, so the 3000 kg of propellant is gone in 110 s, gravity has taken 1082 m/s, and the speed at burnout is 2996 m/s. Half thrust, 40 kN, takes 221 s and finishes at 1914 m/s. Quarter thrust, 20 kN, sits under the 39.2 kN starting weight, so the vehicle stays on the pad, engine burning, through the 240 s clock, and it lifts once the mass falls to 2039 kg, at 289 s. The picture is a log of altitude so the pad stays in frame, and the readout is the true height.",
        ],
      ),
      {
        id: "gap",
        title: "The burn length, times g",
        focus: ["The subtraction applies while the vehicle is flying", "The ideal line counts propellant burned on the pad", "After burnout the vehicle coasts"],
        segments: [
          {
            kind: "look",
            text: "The ideal line is the free-space speed of the propellant already burned and the speed line is what the vehicle actually has, so the gap at the burnout marker is g times the burn.",
          },
          {
            kind: "relation",
            tex: String.raw`v = v_e \ln\frac{m_0}{m_f} - g\, t_b`,
            stake: "This is the speed at burnout when the vehicle flew the whole burn. $g$ is 9.81 m/s² and $t_b$ is how long the engine was on in flight. Hold the vehicle on the pad while thrust is at or under its weight: the mass still falls, the speed stays zero, and the ideal line still climbs. The vehicle lifts when the mass drops below thrust divided by g.",
            gloss: String.raw`$v_e \ln(m_0/m_f) = 4078\,\mathrm{m/s}$ for this tank.
Full thrust burns for 110 s. Half thrust burns for 221 s.
Quarter thrust reaches liftoff mass at 289 s.`,
          },
          {
            kind: "trace",
            text: "After the tank is empty the ideal line holds still and the vehicle coasts, so gravity keeps taking speed. The 2996 m/s and the 1914 m/s are the speeds at the burnout marker. The clock runs 240 s, and the chart is how you walk through a burn that long.",
          },
        ],
      },
    ],
  },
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
  loadMaxQ: {
    threads: [
      plain(
        "The air load peaks, then falls",
        ["Dynamic pressure grows with speed squared", "Max-Q is the peak of that load on the climb"],
        [
          "As a rocket climbs it goes faster, and the air also gets thinner, so the push of the air on the vehicle first grows and then falls. [The peak of that push is Max-Q](https://en.wikipedia.org/wiki/Max_Q), the moment of maximum dynamic pressure.",
          "The streamed channel $q_{\\mathrm{Pa}}$ is that same dynamic pressure in pascals. Drag the rocket to change the climb acceleration. Turn the throttle bucket on and the engine eases from 25 s to 48 s, which is how a vehicle keeps Max-Q inside the structural limit.",
        ],
      ),
      {
        id: "pressure",
        title: "Half density, times speed squared",
        focus: ["q is ½ ρ v²", "Density falls with height", "The peak sits where speed has grown and the air is still thick"],
        segments: [
          {
            kind: "look",
            text: "At the default climb of 22 m/s² the sky-blue q trace peaks at 46.6 kPa near 37.4 s, about 8.5 km up and 455 m/s, then falls even though the rocket is still speeding up, because the air is thinning faster than speed is growing.",
          },
          {
            kind: "relation",
            tex: String.raw`q = \tfrac12 \rho v^2,\qquad \rho(h) = 1.225\, e^{-h/8500}`,
            stake: "Dynamic pressure $q$ is the kinetic energy of the air per unit volume. Density $\\rho$ starts at 1.225 kg/m³ on the pad and falls with a scale height of 8500 m. Speed $v$ enters as a square, so a faster climb raises $q$ quickly until the thinning air wins.",
            gloss: String.raw`$q$ is dynamic pressure, shown here in kPa.
$\rho$ is air density in kg/m³.
$v$ is climb speed in m/s.
The pale dashed line is a 35 kPa structural limit, the same family as the streamed $q_{\mathrm{Pa}}$ channel.`,
          },
          {
            kind: "trace",
            text: "The pale dashed line sits at 35 kPa. At the default climb the peak crosses that line. Raise the climb toward 40 m/s² and Max-Q arrives earlier and higher, because the rocket reaches high speed while the air is still thick.",
          },
        ],
      },
      {
        id: "bucket",
        title: "Throttle down through the peak",
        focus: ["A throttle bucket cuts acceleration through Max-Q", "The peak q falls when speed grows more slowly in thick air"],
        segments: [
          {
            kind: "look",
            text: "Turn Bucket on and the flame shortens from 25 s to 48 s. Speed grows more slowly through the thick air, so the peak of q drops from 46.6 kPa to 36.3 kPa.",
          },
          {
            kind: "relation",
            tex: String.raw`a = a_{\mathrm{climb}} - g,\qquad a_{\mathrm{bucket}} = 0.62\, a_{\mathrm{climb}} - g`,
            stake: "The climb acceleration knob is the thrust acceleration. Gravity takes 9.81 m/s² back. Inside the bucket the thrust acceleration falls to 0.62 of the knob, so the rocket gains speed more slowly while q would otherwise be climbing toward its peak.",
            gloss: String.raw`$a_{\mathrm{climb}}$ is the Climb knob, 10 to 40 m/s².
The bucket runs from 25 s to 48 s when the Bucket knob is on.
A bucket that starts after Max-Q cannot lower a peak that has already happened.`,
          },
          {
            kind: "trace",
            text: "At 40 m/s² Max-Q arrives near 23.7 s, before the bucket opens, so turning the bucket on does not change that peak. The bucket only helps when it covers the seconds when q is still climbing.",
          },
        ],
      },
    ],
  },
  loadQAlpha: {
    threads: [
      plain(
        "Wind turns speed into a side load",
        ["Angle of attack is the air hitting the nose off-axis", "Bending load is q times that angle"],
        [
          "If the air meets the rocket from the side, the nose is no longer pointed straight into the flow. [That angle between the nose and the oncoming air is the angle of attack](https://en.wikipedia.org/wiki/Angle_of_attack).",
          "The air then pushes sideways as well as along the body, and the vehicle bends. The streamed channels $\\alpha$ and $q\\alpha$ are that angle and the bending product, and $g_{\\mathrm{lateral}}$ is the sideways g the structure feels. Drag the rocket to change the crosswind.",
        ],
      ),
      {
        id: "attack",
        title: "Attack is wind over speed",
        focus: ["α = atan2(wind, speed)", "The same wind is a large angle when the rocket is slow", "qα multiplies pressure by that angle"],
        segments: [
          {
            kind: "look",
            text: "This climb is the Max-Q climb at 22 m/s² with the bucket off, so q still peaks at 46.6 kPa near 37.4 s. At the default 12 m/s crosswind the peak of q·α is 82.1 kPa·deg near 26.4 s, earlier than Max-Q, because the angle of attack is larger while the rocket is still slow.",
          },
          {
            kind: "relation",
            tex: String.raw`\alpha = \mathrm{atan2}(w, \max(v, 5)),\qquad q\alpha = q \cdot \alpha_{\mathrm{deg}}`,
            stake: "Crosswind $w$ and climb speed $v$ make a right triangle, and $\\alpha$ is the angle of that triangle. The floor of 5 m/s keeps the angle finite at liftoff. The bending load is $q$ times $\\alpha$ in degrees, so a modest angle at high $q$ can still be a large side load.",
            gloss: String.raw`$w$ is the Wind knob, 0 to 30 m/s.
$\alpha$ is shown in degrees on the Attack readout.
The pale dashed line is a 90 kPa·deg bending limit.
$g_{\mathrm{lateral}}$ on a real flight is the sideways acceleration from this same side load.`,
          },
          {
            kind: "contrast",
            tex: String.raw`q\alpha \approx q \cdot \frac{w}{v}\cdot\frac{180}{\pi}`,
            stake: "When the angle is small, attack in radians is about wind over speed, so raising the Wind knob from 0 to 24 m/s roughly doubles the peak of $q\\alpha$ from the 12 m/s case, and a wind of 0 leaves the bending load at 0.",
          },
          {
            kind: "trace",
            text: "Turn Gust on and a smooth extra 12 m/s of wind arrives around 40 s, near Max-Q. The peak of q·α then jumps to 134.5 kPa·deg near 37.9 s, because the extra angle lands while q is high. Gimbal travel on a real flight often grows in that same gust, because the engine has to hold the nose against the side load.",
          },
        ],
      },
    ],
  },
  loadEnv: {
    threads: [
      plain(
        "Slowing down heats the shield",
        ["Entry dumps speed into the air", "Heat and g both rise when the entry is faster"],
        [
          "Coming back, the vehicle is fast and the air is thickening, so drag brakes the speed and the air piling up in front of the shield gets hot. A faster entry makes both the braking g and the heat larger.",
          "The streamed heat fraction is the heat already soaked divided by what the shield can take, and $exceedHeat$ is the flag that fraction raises when it passes 1. Axial g is the streamed $g_{\\mathrm{axial}}$. Drag the rocket to change the entry speed.",
        ],
      ),
      {
        id: "heat",
        title: "Heat follows root density, times speed cubed",
        focus: ["Heat rate grows with sqrt(ρ) v³", "The shield capacity divides the accumulated heat", "A heat fraction above 1 is an exceedance"],
        segments: [
          {
            kind: "look",
            text: "The rocket falls from 2500 m. At the default 90 m/s and a shield capacity of 1.0, the heat fraction finishes at 0.75 and the peak axial load is 3.01 g. Raise the entry to 135 m/s and the heat fraction finishes at 1.70, past the pale shield-limit line.",
          },
          {
            kind: "relation",
            tex: String.raw`\dot{Q} \propto \sqrt{\rho}\, v^3,\qquad f_h = \frac{Q}{Q_{\mathrm{ref}}\, c_{\mathrm{shield}}}`,
            stake: "The heat rate grows with the square root of density and with speed cubed, so a faster entry dumps heat much faster than it dumps speed. The heat fraction $f_h$ is the accumulated heat divided by a reference budget times the Shield knob. Crossing 1 means the shield has taken more heat than that budget.",
            gloss: String.raw`$Q$ is the accumulated heat.
$c_{\mathrm{shield}}$ is the Shield knob, 0.5 to 2.0.
$Q_{\mathrm{ref}}$ is chosen so the default entry finishes at 0.75.
The streamed flag $exceedHeat$ is this same crossing of 1.`,
          },
          {
            kind: "trace",
            text: "Keep the entry at 90 m/s and lower the shield to 0.7, and the same heat now finishes at 1.07, so the exceed tag appears even though the speed never changed. The heat budget is a property of the shield as well as of the trajectory.",
          },
        ],
      },
      {
        id: "axial",
        title: "Drag g is density times speed squared",
        focus: ["Axial g is the drag deceleration in g", "Faster entry raises peak g", "On the pad the readout sits at 1 g"],
        segments: [
          {
            kind: "look",
            text: "The amber trace is axial g. It starts high because the entry speed is highest at the top, then falls as drag eats the speed. Peak g at 90 m/s is 3.01 g, and at 140 m/s it is 7.30 g.",
          },
          {
            kind: "relation",
            tex: String.raw`a_{\mathrm{drag}} = k_D \rho v^2,\qquad n_x = \frac{a_{\mathrm{drag}}}{g}`,
            stake: "Drag deceleration grows with density and with speed squared, the same speed-squared shape as dynamic pressure. Dividing by $g = 9.81$ m/s² turns that deceleration into axial g. When the vehicle is resting on the pad the readout sits at 1 g.",
            gloss: String.raw`$k_D = 0.004$ in this scene, chosen so the default peak sits near 3 g.
$n_x$ is the streamed $g_{\mathrm{axial}}$ channel.
A real entry also carries $g_{\mathrm{lateral}}$ when the lift vector is tilted.`,
          },
          {
            kind: "trace",
            text: "The two traces do not peak at the same time. Axial g is largest early, while heat fraction keeps climbing for as long as the vehicle is still fast in thickening air. A shield can survive the g and still run out of heat budget, which is why both limits sit on this one entry.",
          },
        ],
      },
    ],
  },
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
};

export function readingFor(id: SceneId) {
  return READING[id];
}
