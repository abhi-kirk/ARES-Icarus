import { plain } from "../helpers";
import type { Reading } from "../types";

export const LOADS_READING = {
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
} satisfies Record<string, Reading>;
