import { plain } from "../helpers";
import type { Reading } from "../types";

export const STATE_READING = {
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
} satisfies Record<string, Reading>;
