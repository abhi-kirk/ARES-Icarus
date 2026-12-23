import { plain } from "../helpers";
import type { Reading } from "../types";

export const TURN_READING = {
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
} satisfies Record<string, Reading>;
