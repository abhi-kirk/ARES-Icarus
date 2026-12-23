import { FREQ_TIME, type FreqId } from "../frequencyPlant";
import { type TurnId, turnDuration } from "../turnPlant";
import { type VehicleId, vehicleDuration } from "../vehiclePlant";
import { type DescentId, descentDuration } from "../descentPlant";
import { type PropellantId, propDuration } from "../propellantPlant";
import { type ReliabilityId, reliabilityDuration } from "../reliabilityPlant";
import { type Reliability2Id, reliability2Duration } from "../reliabilityPlant2";
import { clampNamed, type Column, type ColumnUnit, type SceneId } from "./types";

export const SCENES: {
  id: SceneId;
  name: string;
  title: string;
  lede: string;
  opener: string;
  live: Column[];
  askable: Column[];
  chartTitle: string;
  visual: string;
}[] = [
  {
    id: "state",
    name: "The spring",
    title: "The spring",
    lede: "A mass hangs from a spring with no friction damper, so only the spring force acts, and the same start height with two rates leaves two ways.",
    opener: "Height and rate together are the state, so drag the mass to set the start height or use the Rate knob, and you can ask about a symbol or give a time.",
    live: ["height", "rate"],
    askable: ["height", "rate", "accel"],
    chartTitle: "Rate against height",
    visual: "Drag the mass to set start height x0. The Rate knob sets start rate v0. The phase loop is that pair, with a bright white dot at the current state.",
  },
  {
    id: "step",
    name: "The step",
    title: "The step",
    lede: "Explicit Euler holds the old height and rate for a whole Δt, then jumps. That freezes a stale force, so mechanical energy grows and the blue orbit spirals out. Semi-implicit updates the rate first, then the height, and stays closer to the wire box.",
    opener: "The gold mass is the stepped height and the wire box is the true height, so you can ask what a symbol means or set a step.",
    live: ["stepped", "truth"],
    askable: ["stepped", "truth", "height", "rate"],
    chartTitle: "Phase orbit: true and stepped",
    visual: "Phase: gold is the numerical orbit, pale is the true ellipse. Explicit Euler spirals out as energy grows. Semi-implicit stays nearer the wire box.",
  },
  {
    id: "mass",
    name: "The burn",
    title: "The burn",
    lede: "Thrust stays on while the tank empties, and at four seconds the tank is empty so the thrust stops, while height and rate come from integrating that acceleration.",
    opener: "Height and rate are the state, thrust is an input until the tank is empty, and you can ask what a symbol means or set a thrust.",
    live: ["accel", "rate"],
    askable: ["height", "rate", "accel", "mass", "actual"],
    chartTitle: "Acceleration and rate",
    visual: "The cutaway tank drains as the burn runs. The amber column is empty at 4 s, and the flame cuts out with it.",
  },
  {
    id: "engine",
    name: "The engine",
    title: "The engine",
    lede: "The pale line is the command and the blue line is the thrust the engine makes, capped at 50 N, and Lead asks one τ early so the actual thrust is closer when you need it.",
    opener: "The command is an input and Lead asks early so the lagging engine is nearer the need, while height and rate follow the actual thrust on a 2.5 kg vehicle.",
    live: ["actual", "command"],
    askable: ["actual", "command", "height", "rate", "accel"],
    chartTitle: "Command and actual",
    visual: "The pale command tick jumps on the force bar. The sky-blue piston lags by τ and stops at the 50 N pad. Lead moves the command step one τ early.",
  },
  {
    id: "loopOpen",
    name: "Open loop",
    title: "Open loop",
    lede: "The planner picks a thrust schedule and the rocket follows it. The command stays on that schedule, so a fixed extra thrust after one second lets the rocket drift above the target.",
    opener: "Reference height is the target and height is what the fixed thrust produces, so drag the rocket to change the extra thrust.",
    live: ["reference", "height"],
    askable: ["reference", "height", "rate", "thrust"],
    chartTitle: "Reference and height",
    visual: "The reference is the desired height. Thrust follows the schedule alone, so a small extra push keeps accumulating motion.",
  },
  {
    id: "loopError",
    name: "Three reactions to an error",
    title: "Three reactions to an error",
    lede: "The target steps at two seconds, P, I, and D each fly alone while PID flies all three together, and I alone can run far so it sits on its own axis.",
    opener: "P, D, and PID share the left axis and I is on the right, so drag a lane rocket to change Kp.",
    live: ["pHeight", "dHeight", "closedHeight", "iHeight"],
    askable: ["reference", "pHeight", "iHeight", "dHeight", "closedHeight", "height", "rate", "thrust"],
    chartTitle: "P, D, PID, and I",
    visual: "Three lane rockets chase one target bar: pale P, amber D, sky-blue PID. The far-right tick is I alone.",
  },
  {
    id: "loopEquil",
    name: "Equilibrium and linearization",
    title: "Equilibrium and linearization",
    lede: "Near hover, the same closed-loop law is shown twice: the full thrust-height relation and the linearized one. For a small starting offset they stay on top of each other.",
    opener: "Nonlinear is the real plant and linear is the small-signal model, so drag the rocket to change the starting offset.",
    live: ["nonlinear", "linear"],
    askable: ["nonlinear", "linear", "height", "rate", "thrust"],
    chartTitle: "Nonlinear and linear",
    visual: "The nonlinear trace uses the full thrust law. The linear trace uses the local small-signal model near hover.",
  },
  {
    id: "loopHover",
    name: "Hover that is unstable and still lands",
    title: "Hover that is unstable and still lands",
    lede: "Open loop has a wrong-sign term, so height runs away from equilibrium. With feedback on height, the same plant follows a landing profile and settles on the pad.",
    opener: "Open loop runs away from the hover and closed loop follows the landing down to the pad, so drag a lane rocket to raise the open-loop growth μ.",
    live: ["openHeight", "closedHeight"],
    askable: ["reference", "openHeight", "closedHeight", "height", "rate", "thrust"],
    chartTitle: "Open loop and closed loop",
    visual: "The pale open-loop rocket runs away and tints red at the frame edge. The sky-blue closed-loop rocket settles on the pad.",
  },
  {
    id: "loopMode",
    name: "A mode the loop misses",
    title: "A mode the loop misses",
    lede: "Height is what you measure, and a hidden flexible mode can grow on its own while feedback acts on that height.",
    opener: "Measured height is what the loop sees and the hidden mode is internal, so drag the bending rocket to change how strongly the mode pushes on the motion.",
    live: ["measured", "hiddenMode"],
    askable: ["reference", "measured", "hiddenMode", "height", "rate", "thrust"],
    chartTitle: "Measured and hidden mode",
    visual: "The segmented spine bows with the hidden mode. The height marker stays on measured height while the flex tint runs from sky-blue to red.",
  },
  {
    id: "loopSample",
    name: "Sample time and delay",
    title: "Sample time and delay",
    lede: "Continuous feedback updates every instant, while discrete feedback holds the thrust between samples and delay uses an old height reading, so the same gains land differently.",
    opener: "Continuous is the ideal loop and discrete uses a sample time and a delay, so drag a lane rocket to change how old the delayed height reading is.",
    live: ["continuous", "discrete"],
    askable: ["reference", "continuous", "discrete", "height", "rate", "command", "actual"],
    chartTitle: "Continuous and discrete",
    visual: "The pale continuous rocket updates every instant. The sky-blue discrete rocket holds thrust, and its base LED flashes white on each sample.",
  },
  {
    id: "freqMargin",
    name: "The margins",
    title: "The margins",
    lede: "Phase margin is how many degrees of extra lag this hover can take at the gain crossover before it rings, and gain margin is how far Kp sits above the gain that just holds.",
    opener: "The mark is the gain crossover, where the magnitude crosses 0 dB, and dragging the rocket adds delay while the clock keeps playing the hover.",
    live: ["height"],
    askable: ["height", "rate"],
    chartTitle: "Open-loop Bode",
    visual: "Frequency on the horizontal axis, not time. A click on the chart does not move the clock. Magnitude is decibels, phase is degrees, and the mark is the gain crossover.",
  },
  {
    id: "freqDelay",
    name: "Delay",
    title: "Delay",
    lede: "A delay of τ seconds subtracts ωτ radians of phase, and a sample-and-hold subtracts about half of that, ωT/2, while also trimming the magnitude by a sinc.",
    opener: "Delay and sample time are different lags, so dragging the rocket changes the sample time while the gains stay the ones from The margins.",
    live: ["height"],
    askable: ["height", "rate"],
    chartTitle: "Delay and hold",
    visual: "The phase curve falls by ωτ from the delay and by about ωT/2 from the hold. The rocket plays that same loop.",
  },
  {
    id: "freqNotch",
    name: "The notch",
    title: "The notch",
    lede: "A bend rings at one frequency, so it is a peak on the Bode plot, and a notch tuned to 8 rad/s takes that peak out, which is a different thing from the hidden mode in The loop that grew with no frequency of its own.",
    opener: "With the notch off the peak is near +10 dB and the height grows, and turning the notch on settles the hover until the bend is dragged off 8 rad/s and the peak comes back.",
    live: ["height"],
    askable: ["height", "rate"],
    chartTitle: "Bend and notch",
    visual: "The spine rings at the bend frequency. Notch on at 8 rad/s straightens it. Dragging the bend off 8 brings the whip back.",
  },
  {
    id: "turnFrames",
    name: "Frames",
    title: "Frames",
    lede: "The gold arrow is fixed to the rocket, and the pale arrow is that same direction drawn in the world, so its two components change as the rocket yaws.",
    opener: "The body arrow stays fixed on the rocket, worldX and worldZ are that arrow in the world, and dragging the rocket changes how far it yaws.",
    live: ["worldX", "worldZ"],
    askable: ["worldX", "worldZ"],
    chartTitle: "World components",
    visual: "The gold arrow stays on the body. The pale arrow stays on the world axis. Yaw turns one relative to the other.",
  },
  {
    id: "turnLock",
    name: "Gimbal lock",
    title: "Gimbal lock",
    lede: "Pitch tips the nose up from the horizon. At 90 degrees the nose lies on the vertical yaw axis, so a roll about the nose is the same turn as a yaw.",
    opener: "Pitch is how far the nose has risen and the gap is the angle left between the nose and the vertical axis, so drag the gimbal rings to change the final pitch.",
    live: ["pitch", "axisGap"],
    askable: ["pitch", "axisGap"],
    chartTitle: "Pitch and axis gap",
    visual: "Yaw, pitch, and roll rings hold a miniature rocket. Near 90° pitch the yaw and roll rings collapse into one plane and flash red.",
  },
  {
    id: "turnQuat",
    name: "Quaternions",
    title: "Quaternions",
    lede: "The same pitch, carried past vertical, stays a smooth pair of numbers. The cosine and sine of half the angle keep their roles and stay finite when the nose crosses the yaw axis.",
    opener: "quatW and quatZ are one rotation about the pitch axis. Drag the miniature rocket to change how far past vertical the nose goes.",
    live: ["quatW", "quatZ"],
    askable: ["quatW", "quatZ", "pitch"],
    chartTitle: "Quaternion components",
    visual: "The miniature rocket sweeps past vertical. The unit-circle dot is (qw, qz) = (cos(θ/2), sin(θ/2)), with no hinge collapse.",
  },
  {
    id: "turnSpin",
    name: "Spin",
    title: "Spin",
    lede: "Torque is zero, so the spin rate stays put and the angle is that rate times time. The stripe on the body walks around at a steady pace.",
    opener: "Spin is the rate and the angle is how far that rate has carried the body, so drag the rocket to change the rate.",
    live: ["angle", "spin"],
    askable: ["angle", "spin"],
    chartTitle: "Angle and spin",
    visual: "The rocket yaws at a constant rate. The angle on the chart is a straight ramp.",
  },
  {
    id: "turnInertia",
    name: "Inertia and torque",
    title: "Inertia and torque",
    lede: "A steady torque makes the spin rate climb in a straight line. More inertia, same torque, and the line is shallower.",
    opener: "The torque is fixed at 2 N·m, so drag the rocket to change the inertia and watch the spin climb more slowly.",
    live: ["angle", "spin"],
    askable: ["angle", "spin", "moment"],
    chartTitle: "Angle and spin",
    visual: "The rocket speeds up as it turns. A larger inertia reaches the same angle later.",
  },
  {
    id: "turnGimbal",
    name: "Gimbal and allocation",
    title: "Gimbal and allocation",
    lede: "Two engines share side-force and moment commands through an allocation matrix. Each gimbal is signed and clipped to ±15°. When the solve hits a limit, the delivered force and moment fall short of the ask.",
    opener: "Side force and moment are what the allocated gimbals deliver. Drag a nozzle bell to change the side-force command.",
    live: ["side", "moment"],
    askable: ["side", "moment", "pitch", "angle"],
    chartTitle: "Side force and moment",
    visual: "Left bell is δ₁ and right bell is δ₂. Each plume follows its bell. The ±15° stops flash when that actuator saturates.",
  },
  {
    id: "turnAir",
    name: "Air and center of pressure",
    title: "Air and center of pressure",
    lede: "Air pushes at the center of pressure. When that point sits behind the center of mass, the moment turns the nose back toward the wind.",
    opener: "Positive margin means the center of pressure is behind the center of mass. Drag the rocket to move that margin.",
    live: ["attack", "moment"],
    askable: ["attack", "moment"],
    chartTitle: "Angle and moment",
    visual: "The gold mark is the center of mass. The pale blue mark is the center of pressure. The rocket's tilt is the angle of attack.",
  },
  {
    id: "turnSlosh",
    name: "Tank that drains and sloshes",
    title: "Tank that drains and sloshes",
    lede: "The tank empties from the bottom while the fuel still in it swings. That swing shifts the center of mass sideways, and the shift shrinks as the fuel runs out.",
    opener: "Fill is the fuel still aboard and offset is how far the swinging fuel has moved the center of mass, so drag the rocket to change the swing.",
    live: ["fill", "offset"],
    askable: ["fill", "offset"],
    chartTitle: "Fuel and offset",
    visual: "The gold slug is the fuel that is still free to swing. It rides up the tank as the propellant burns, and its sideways travel moves the center of mass.",
  },
  {
    id: "vehAscent",
    name: "Ascent",
    title: "Ascent",
    lede: "Mass is 2 kg, so weight is 19.6 N, and thrust above that weight lifts off while thrust at or below it stays on the pad, which is what T/W is measuring.",
    opener: "Height and rate come from one thrust on a fixed mass, and T/W above 1 is what lifts the vehicle off the pad, so drag the rocket to change the thrust.",
    live: ["height", "rate"],
    askable: ["height", "rate", "accel", "thrust"],
    chartTitle: "Height and rate",
    visual: "The flame is the thrust. T/W above 1 climbs; T/W at or below 1 stays on the pad.",
  },
  {
    id: "vehNose",
    name: "Thrust along the nose",
    title: "Thrust along the nose",
    lede: "Thrust points along the nose, so cosine fights weight and sine goes downrange, and at about 66.9° the climb acceleration hits zero and the vehicle stays on the pad.",
    opener: "Gold is thrust along the nose and the pale arrows are the vertical and side shares, so drag the rocket to change the tilt.",
    live: ["height", "downrange"],
    askable: ["height", "downrange", "rate", "pitch"],
    chartTitle: "Height and downrange",
    visual: "Thrust along the nose splits into climb and downrange. Past the break-even tilt the pad holds.",
  },
  {
    id: "vehWind",
    name: "Wind",
    title: "Wind",
    lede: "The nose stays vertical, so the angle of attack is arctan(W/v), 90° at liftoff and then falling as climb speed grows, and a teaching side load also drifts the vehicle downrange.",
    opener: "Attack is the air angle on the nose and drift is the teaching side load, so drag the rocket to change the wind.",
    live: ["attack", "downrange"],
    askable: ["rate", "attack", "height", "downrange"],
    chartTitle: "Attack and downrange",
    visual: "Pale wind arrow. Attack starts near 90° and falls. Downrange grows from the side load.",
  },
  {
    id: "vehEstimate",
    name: "Sensors and an estimate",
    title: "Sensors and an estimate",
    lede: "A fixed-gain filter predicts height from thrust and then pulls toward the sensor, so a high gain follows the sensor wave and a low gain stays with the prediction.",
    opener: "The rocket is the true height and the pale mark is the estimate, so drag the rocket to change the gain.",
    live: ["measured", "estimate"],
    askable: ["height", "estimate", "measured", "rate"],
    chartTitle: "Sensor error and estimate error",
    visual: "Chart values are errors from truth. Raise Noise to grow the wave. Gain 0 trusts only the model.",
  },
  {
    id: "vehGuide",
    name: "Guidance",
    title: "Guidance",
    lede: "Closed-loop guidance aims the nose at a ground target from a filtered estimate of downrange and height. The body follows that command, and the path bends as the nose tips.",
    opener: "Downrange and height are the flown path, so drag the rocket to change the target downrange.",
    live: ["downrange", "height"],
    askable: ["downrange", "height", "aim", "pitch", "estimate"],
    chartTitle: "Downrange and height",
    visual: "The pale arrow is the live pitch command toward the target. Estimate is the filtered downrange used for aiming.",
  },
  {
    id: "vehAuto",
    name: "Autopilot as mass and air change",
    title: "Autopilot as mass and air change",
    lede: "The autopilot pitches toward a command while mass falls and air stiffness grows with speed squared. Schedule scales the gain with mass so the twist stays matched to inertia. Fixed holds one K the whole burn.",
    opener: "Pitch is the nose angle and the gain used is the live K, so drag the rocket to change the base gain.",
    live: ["pitch", "estimate"],
    askable: ["pitch", "estimate", "mass", "rate", "measured", "aim", "height"],
    chartTitle: "Pitch and gain used",
    visual: "Estimate is the live gain K. Measured is air stiffness κ = c v². Rate is speed.",
  },
  {
    id: "desCost",
    name: "A cost that makes a gain",
    title: "A cost that makes a gain",
    lede: "The weight on height chooses the gain, so a heavier weight checks the fall sooner and peaks the thrust later and higher, and because the cost has no ground in it the path can pass through the pad.",
    opener: "Height is the state and thrust is what the gain asks for, floored at zero, so drag the rocket to change the weight on height.",
    live: ["height", "thrust"],
    askable: ["height", "thrust", "rate", "command"],
    chartTitle: "Height and thrust",
    visual: "The rocket falls toward the pad. A heavier weight on height brakes sooner. Thrust can sit at zero until the demand rises.",
  },
  {
    id: "desPath",
    name: "A path under constraints",
    title: "A path under constraints",
    lede: "Thrust stays between 6 N and 55 N, and the vehicle has to remain inside a cone that opens from the pad. A tight cone puts the path on the wall.",
    opener: "Downrange is the path and the pale wall is the cone limit, so drag the rocket to change the cone.",
    live: ["downrange", "reference"],
    askable: ["height", "downrange", "reference", "thrust", "rate"],
    chartTitle: "Downrange and cone wall",
    visual: "Downrange is the vehicle. The pale wall is |x| = z tan θ. Outside that wall is a cone violation.",
  },
  {
    id: "desLoss",
    name: "Lossless convexification",
    title: "Lossless convexification",
    lede: "Allowed thrust is a ring, with a hole of pushes that are too small. The landing charges for a slack at least as large as the inner rim, and the thrust you see stays on that charge.",
    opener: "Thrust is the push that flies and command is the push the guidance asked for before the floor, so drag the rocket to raise the floor.",
    live: ["thrust", "command"],
    askable: ["thrust", "command", "reference", "height", "rate", "downrange"],
    chartTitle: "Thrust and command",
    visual: "Thrust is flown (|T| = σ). Command is the uncapped ask. The ceiling is 55 N.",
  },
  {
    id: "desScvx",
    name: "Successive convexification",
    title: "Successive convexification",
    lede: "Each pass flies the current thrust, solves a pad-aiming subproblem, limits the step with a trust region, and may add virtual slack, so early passes miss the pad and later ones close in.",
    opener: "Height is this pass and the dashed line is the pass before it, so drag the rocket to change the pass.",
    live: ["height", "reference"],
    askable: ["height", "reference", "downrange", "thrust", "rate"],
    chartTitle: "This pass and the one before",
    visual: "The rocket flies the pass you picked. Early passes fall through the pad. The aside shows end error, trust radius, and whether the next step was accepted.",
  },
  {
    id: "desGusto",
    name: "GuSTO",
    title: "GuSTO",
    lede: "GuSTO iterates with a hard trust region and a merit test. A modest Δ improves the fall. A huge Δ trusts a bad local model and can overshoot or be rejected.",
    opener: "Height is after the GuSTO iterations and the dashed line is the weak first push, so drag the rocket to change the starting trust region.",
    live: ["height", "reference"],
    askable: ["height", "reference", "downrange", "thrust"],
    chartTitle: "Corrected path and the first push",
    visual: "The rocket flies the accepted iterates. The aside shows end error, final Δ, and accept/reject counts.",
  },
  {
    id: "desReplan",
    name: "Replanning",
    title: "Replanning",
    lede: "A gust changes the sideways speed and guidance recomputes from the state you have now, inside a thrust ceiling and a glide cone, so a modest gust recovers and a large one saturates the limits and misses.",
    opener: "Downrange is the live plan and the dashed line is the plan from before the gust, so drag the rocket to change the gust.",
    live: ["downrange", "reference"],
    askable: ["downrange", "reference", "height", "rate", "thrust"],
    chartTitle: "New plan and the old one",
    visual: "Gust at 2.2 s. Thrust ≤ 40 N, cone 12° from vertical. Large gusts can miss the pad.",
  },
  {
    id: "desMiss",
    name: "Runs that do not land",
    title: "Runs that do not land",
    lede: "A soft landing needs |rate| ≤ 0.5 m/s at the pad, and fuel-out or a ceiling that is too low both miss, which is what the Cause knob switches.",
    opener: "Status is soft, miss, or INFEASIBLE. Drag the cutaway rocket to change the fuel, or flip Cause to a hard ceiling.",
    live: ["height", "rate"],
    askable: ["height", "rate", "thrust"],
    chartTitle: "Height and rate",
    visual: "The tank drains as the descent burns. Fuel-out or a low ceiling leaves a hard arrival, and the pad ring flashes red.",
  },
  {
    id: "propEq",
    name: "The rocket equation",
    title: "The rocket equation",
    lede: "Gravity is off and there is no air, so the final speed is the exhaust speed times the log of the mass ratio, and dragging the rocket sets that ratio while the Isp knob sets the exhaust speed.",
    opener: "The traces are speed and acceleration, and at the default ratio of 4 the tank goes from 4000 kg to 1000 kg in 10 s.",
    live: ["rate", "accel"],
    askable: ["rate", "accel", "mass", "height"],
    chartTitle: "Speed and acceleration",
    visual: "The tank stretches with mass ratio. The amber column drains over the 10 s burn. Ratio 4 and Isp 300 s finish at 4078 m/s.",
  },
  {
    id: "propNozzle",
    name: "The nozzle",
    title: "The nozzle",
    lede: "Thrust is the momentum of the exhaust plus the pressure push on the bell. Drag sets how wide the bell is. The rocket climbs from the pad to 60 km on a clock, so the air thins under it.",
    opener: "Isp and the pressure term. Expansion 16 gives 295 s at sea level and 326 s in vacuum.",
    live: ["isp", "push"],
    askable: ["isp", "push", "height", "thrust"],
    chartTitle: "Isp and the pressure term",
    visual: "The matched altitude, where exit pressure equals the air, is 4.2 km at expansion 16. A wide bell is negative at the pad. Once exit pressure drops below 0.4 of the air, the plume separates and this ideal term stops being the real thrust.",
  },
  {
    id: "propStage",
    name: "Two stages",
    title: "Two stages",
    lede: "The same propellant, split across two stages, drops the empty lower structure. The pale vehicle keeps that structure. Drag sets how much propellant rides in the first stage.",
    opener: "Staged speed and the single-stage speed. The two traces match until the drop, then the upper stage pulls ahead.",
    live: ["rate", "ideal"],
    askable: ["rate", "ideal", "mass"],
    chartTitle: "Staged speed and one stage",
    visual: "Split 0.75 and structure 0.08: the burns are 2865 m/s and 2948 m/s, total 5814 m/s. One stage ends at 5211 m/s. Structure 0 makes both end at 6464 m/s.",
  },
  {
    id: "propLoss",
    name: "Gravity loss",
    title: "Gravity loss",
    lede: "Flying straight up, gravity takes the free-space speed down by g times the length of the burn. A lower throttle burns longer, so gravity takes more. The picture is a log of altitude, so the pad stays in the frame. The readout is the true height.",
    opener: "The traces are speed and the ideal free-space Δv, full thrust finishes the burn at 2996 m/s, and the clock runs 240 s so the chart is the way through a burn that long.",
    live: ["rate", "ideal"],
    askable: ["rate", "ideal", "height", "mass", "thrust"],
    chartTitle: "Speed and ideal Δv",
    visual: "Full thrust, 80 kN, burns 110 s and loses 1082 m/s. Half thrust loses 2165 m/s and finishes at 1914 m/s. Quarter thrust is under the starting weight and is still on the pad at 240 s.",
  },
  {
    id: "loadMaxQ",
    name: "Dynamic pressure and Max\u2011Q",
    title: "Dynamic pressure and Max\u2011Q",
    lede: "Dynamic pressure is half the air density times speed squared, so it rises as the rocket speeds up and then falls as the air thins, and the peak of that product is Max-Q.",
    opener: "The sky-blue trace is q and the pale dashed line is 35 kPa, so drag the rocket to change the climb acceleration or turn the throttle bucket on through Max-Q.",
    live: ["qKpa", "reference"],
    askable: ["qKpa", "reference", "height", "rate"],
    chartTitle: "Dynamic pressure (kPa)",
    visual: "Density streaks thin as the rocket climbs. The bow shell grows and warms with q, then shrinks and cools when the bucket cuts thrust from 25 s to 48 s.",
  },
  {
    id: "loadQAlpha",
    name: "Angle of attack and q·α",
    title: "Angle of attack and q·α",
    lede: "A crosswind tilts the air relative to the nose, and the bending load is dynamic pressure times that angle of attack, so the same wind hurts more when q is high.",
    opener: "The sky-blue trace is q·α and the pale dashed line is 90 kPa·deg, so drag the rocket to change the crosswind or turn the gust on.",
    live: ["qAlpha", "reference"],
    askable: ["qAlpha", "reference", "attack", "qKpa"],
    chartTitle: "Bending load q·α (kPa·deg)",
    visual: "The rocket leans into the crosswind arrow. The skirt collar thickens with q·α. A gust at 40 s lifts q·α near the q peak and turns the arrow amber.",
  },
  {
    id: "loadEnv",
    name: "Heat shield and load limits",
    title: "Heat shield and load limits",
    lede: "Entry dumps speed into the air, so axial g follows density times speed squared while heat follows the square root of density times speed cubed, and the shield has a heat budget of 1.",
    opener: "The sky-blue trace is heat fraction and the amber trace is axial g, so drag the rocket to change entry speed or lower the shield capacity.",
    live: ["heatFrac", "gAxial"],
    askable: ["heatFrac", "gAxial", "height", "rate"],
    chartTitle: "Heat fraction and axial load",
    visual: "Air streaks race up past the falling rocket. The aft shield heats from steel to amber to red, and the waist collar thickens with axial g.",
  },
  {
    id: "fatSN",
    name: "Stress and cycles to failure",
    title: "Stress and cycles to failure",
    lede: "A part that survives one flight can still fail after many, and Basquin's law says the flights to failure fall as a power of the cyclic stress.",
    opener: "The sky-blue trace is life consumed and the pale dashed line is the 140 MPa baseline, so drag the specimen to change the flight peak stress.",
    live: ["damage", "reference"],
    askable: ["damage", "reference"],
    chartTitle: "Life consumed vs baseline (%)",
    visual: "A dogbone coupon stretches in the jaws. The edge crack grows with life consumed. Raising stress from 140 MPa to 180 MPa with slope 4 uses life about 2.7 times faster.",
  },
  {
    id: "fatMiner",
    name: "Miner's rule across mixed flights",
    title: "Miner's rule across mixed flights",
    lede: "Miner adds each flight as one over the life at that flight's stress, so a hard landing spends several nominal flights of life in one step.",
    opener: "The sky-blue staircase is cumulative damage D and the pale dashed line is the all-nominal baseline, so drag the specimen to change how many hard landings sit in the 20-flight history.",
    live: ["damage", "reference"],
    askable: ["damage", "reference"],
    chartTitle: "Cumulative Miner damage (D)",
    visual: "The coupon crack grows as the 20-flight strip lights. Hard landings are the tall amber bars. Failure is D = 1, and the coupon snaps.",
  },
  {
    id: "fatMargin",
    name: "Factor of safety and scatter",
    title: "Factor of safety and scatter",
    lede: "A factor of safety puts the mean strength above the mean load, and failure still happens in the overlap where a high load meets a weak part.",
    opener: "The sky-blue bell is the load and the amber bell is the strength, so drag the rack to widen the load scatter or raise the factor of safety.",
    live: ["loadPdf", "strengthPdf"],
    askable: ["loadPdf", "strengthPdf"],
    chartTitle: "Load vs strength distributions",
    visual: "Twenty-four amber rods sit on a 50 to 250 MPa rack. The sky-blue load zone widens with scatter. Rods inside the high load tail turn red and split. The failure bar is P(fail).",
  },
  {
    id: "weibHazard",
    name: "The hazard rate and shape β",
    title: "The hazard rate and shape β",
    lede: "The hazard rate is the chance a still-flying booster fails on the next flight, and the Weibull shape β decides whether that chance falls, stays flat, or climbs with age.",
    opener: "The sky-blue trace is h(t) and the pale dashed line is the memoryless β = 1 baseline 1/η, so drag the rack to change the shape β or raise the scale η.",
    live: ["hazard", "reference"],
    askable: ["hazard", "reference"],
    chartTitle: "Hazard rate h(t) (1/flight)",
    visual: "Twenty miniature boosters sit in a 2×10 rack. Each unit stays sky-blue until its Weibull life, then turns red and drops into the bay. Raising β past 1 makes late failures bunch up.",
  },
  {
    id: "weibSurvival",
    name: "Survival curve and B10 life",
    title: "Survival curve and B10 life",
    lede: "Survival R(t) is the share of the fleet still flying after t flights, and B10 is the flight count at which 10% have already failed.",
    opener: "The sky-blue trace is survival R and the amber trace is failed F, so drag the rack to change the shape β or raise the scale η.",
    live: ["survival", "failure"],
    askable: ["survival", "failure"],
    chartTitle: "Survival R(t) and failed F(t) (%)",
    visual: "The same 20-unit rack counts surviving sky-blue tubes against failed red ones. The pale line at 90% is B10, about 5.16 flights at the default β = 1.8 and η = 18.",
  },
  {
    id: "weibCensor",
    name: "Right-censored fleets",
    title: "Right-censored fleets",
    lede: "A fleet inspection stops at a cutoff, so boosters still flying are right-censored, and a failed-only average throws those survivors away.",
    opener: "The sky-blue trace is the Weibull MLE η̂ and the amber trace is the failed-only mean, so drag the cutoff wall to change how far the fleet has flown.",
    live: ["etaEst", "naiveEst"],
    askable: ["etaEst", "naiveEst", "reference"],
    chartTitle: "MLE η̂ versus failed-only mean",
    visual: "Twenty lifetime bars run toward a red cutoff wall. Bars that end left of the wall cap with a red failure dot. Bars still active past the wall stay sky-blue and open-ended.",
  },
  {
    id: "sysSeries",
    name: "Series chains and weakest links",
    title: "Series chains and weakest links",
    lede: "A series chain works only while every part works, so the chain reliability is the part reliability raised to the number of parts.",
    opener: "The sky-blue trace is chain R and the pale dashed line is one part, so drag the chain to change the part reliability p or add parts with the n knob.",
    live: ["sysRel", "reference"],
    askable: ["sysRel", "reference"],
    chartTitle: "Series chain reliability (%)",
    visual: "Machined modules sit on a steel bus. One central block pulses amber and red, and every block downstream of that break goes dim, because one open part drops the chain.",
  },
  {
    id: "sysParallel",
    name: "Parallel redundancy and common cause",
    title: "Parallel redundancy and common cause",
    lede: "Parallel branches fail only when every lane fails, and a shared common-cause path can still take the whole group down together.",
    opener: "The sky-blue trace is reliability with common cause and the pale dashed line is the independent parallel ideal, so drag a lane to change the branch count or raise the CCF β.",
    live: ["sysRel", "reference"],
    askable: ["sysRel", "idealRel", "reference"],
    chartTitle: "Parallel reliability with common cause (%)",
    visual: "Stacked sky-blue lanes run between two bus bars. An amber power trunk along the top glows brighter as the common-cause β rises.",
  },
  {
    id: "sysKofN",
    name: "Engine-out: k-of-n voting",
    title: "Engine-out: k-of-n voting",
    lede: "A k-of-n cluster still flies when at least k of n engines run, so requiring fewer than all nine engines raises mission reliability.",
    opener: "The sky-blue trace is k-of-9 reliability and the pale dashed line is the all-nine requirement, so drag the octaweb to change k or lower the engine reliability p.",
    live: ["sysRel", "reference"],
    askable: ["sysRel", "reference"],
    chartTitle: "k-of-9 mission reliability (%)",
    visual: "Nine Rao bells face the viewer, eight around one center. The 9 − k outer bells glow amber or red as tolerated failures, and the remaining k bells stay sky-blue.",
  },
  {
    id: "diagRes",
    name: "Innovation residuals and χ² gates",
    title: "Innovation residuals and χ² gates",
    lede: "An innovation residual is the gap between the sensor and the estimate, and a gate trips when that gap grows past the noise the filter still expects.",
    opener: "The sky-blue trace is |residual| and the pale dashed line is the gate, so drag the engine to change the thrust-drop fraction or raise the gate.",
    live: ["resMag", "reference"],
    askable: ["resMag", "reference"],
    chartTitle: "Innovation residual |r| (m/s²)",
    visual: "A cutaway fuselage holds an upper IMU node and a lower engine node. At 4 s the residual steps up, and the engine node plus the alarm ring flash red once |residual| exceeds the gate.",
  },
  {
    id: "diagRoc",
    name: "False alarms vs. missed faults",
    title: "False alarms vs. missed faults",
    lede: "A lower detection gate catches more real faults and also fires more false alarms, so the gate is a trade between those two errors.",
    opener: "The sky-blue trace is detection TPR and the amber trace is false-alarm FPR, so drag the board to change the separation or move the active gate τ.",
    live: ["tpr", "fpr"],
    askable: ["tpr", "fpr"],
    chartTitle: "Detection and false-alarm rates (%)",
    visual: "A 2×2 confusion board scales each tile with its live probability: TP sky-blue, FP amber, FN red, TN slate. Raising τ shrinks the false-alarm tile and grows the miss tile.",
  },
  {
    id: "diagDelay",
    name: "Persistence windows and safe aborts",
    title: "Persistence windows and safe aborts",
    lede: "A persistence window waits for N samples above the gate before it trips, so a two-sample glitch can be ignored while a real fault still confirms.",
    opener: "The sky-blue trace is |residual| and the amber trace is the consecutive count, so drag the LED strip to change N or raise the gate.",
    live: ["resMag", "persistCnt"],
    askable: ["resMag", "persistCnt", "reference"],
    chartTitle: "Residual and persistence count",
    visual: "A cutaway avionics view sits above an N-LED strip. The count lights amber sample by sample, resets after the 2.0 s glitch when N is at least 3, then fills red and fires the alarm after the 5.0 s fault.",
  },
];

export function sceneById(id: SceneId) {
  const found = SCENES.find((scene) => scene.id === id);
  if (!found) return SCENES[0];
  return found;
}

export function durationOf(id: SceneId): number {
  if (id === "state" || id === "step") return 2 * Math.PI;
  if (id === "mass") return 8;
  if (id === "engine") return 5;
  if (id === "loopOpen") return 10;
  if (id === "loopError") return 14;
  if (id === "loopEquil") return 10;
  if (id === "loopHover") return 14;
  if (id === "loopMode") return 5;
  if (id === "loopSample") return 12;
  if (isTurnScene(id)) return turnDuration(id);
  if (isVehicleScene(id)) return vehicleDuration(id);
  if (isDescentScene(id)) return descentDuration(id);
  if (isPropellantScene(id)) return propDuration(id);
  if (isFrequencyScene(id)) return FREQ_TIME;
  if (isReliabilityScene(id)) return reliabilityDuration(id);
  if (isReliability2Scene(id)) return reliability2Duration(id);
  return 5;
}

export function isLoopScene(id: SceneId): boolean {
  return id.startsWith("loop");
}

export function isTurnScene(id: SceneId): id is TurnId {
  return id.startsWith("turn");
}

export function isVehicleScene(id: SceneId): id is VehicleId {
  return id.startsWith("veh");
}

export function isDescentScene(id: SceneId): id is DescentId {
  return id.startsWith("des");
}

export function isPropellantScene(id: SceneId): id is PropellantId {
  return id.startsWith("prop");
}

export function isFrequencyScene(id: SceneId): id is FreqId {
  return id.startsWith("freq");
}

export function isReliabilityScene(id: SceneId): id is ReliabilityId {
  return id.startsWith("load") || id.startsWith("fat");
}

export function isReliability2Scene(id: SceneId): id is Reliability2Id {
  return id.startsWith("weib") || id.startsWith("sys") || id.startsWith("diag");
}

export function isStaticChart(id: SceneId): boolean {
  return (
    id === "fatMargin" ||
    id === "weibCensor" ||
    id === "sysSeries" ||
    id === "sysParallel" ||
    id === "sysKofN" ||
    id === "diagRoc"
  );
}

export function clampKnob(id: SceneId, value: number): number {
  if (id === "step") return clampNamed("dt", value);
  if (id === "mass") return clampNamed("thrust", value);
  if (id === "engine") return clampNamed("tau", value);
  if (id === "loopSample") return clampNamed("tau", value);
  if (id === "loopOpen") return clampNamed("extraThrust", value);
  if (id === "loopError") return clampNamed("kp", value);
  if (id === "loopEquil") return clampNamed("perturb", value);
  if (id === "loopHover") return clampNamed("unstable", value);
  if (id === "loopMode") return clampNamed("coupling", value);
  if (id === "turnFrames") return clampNamed("yaw", value);
  if (id === "turnLock") return clampNamed("pitch", value);
  if (id === "turnQuat") return clampNamed("tumble", value);
  if (id === "turnSpin") return clampNamed("rate", value);
  if (id === "turnInertia") return clampNamed("inertia", value);
  if (id === "turnGimbal") return clampNamed("gimbal", value);
  if (id === "turnAir") return clampNamed("margin", value);
  if (id === "turnSlosh") return clampNamed("slosh", value);
  if (id === "vehAscent") return clampNamed("lift", value);
  if (id === "vehNose") return clampNamed("lean", value);
  if (id === "vehWind") return clampNamed("wind", value);
  if (id === "vehEstimate") return clampNamed("trust", value);
  if (id === "vehGuide") return clampNamed("kick", value);
  if (id === "vehAuto") return clampNamed("hold", value);
  if (id === "desCost") return clampNamed("care", value);
  if (id === "desPath") return clampNamed("cone", value);
  if (id === "desLoss") return clampNamed("floor", value);
  if (id === "desScvx") return clampNamed("pass", value);
  if (id === "desGusto") return clampNamed("region", value);
  if (id === "desReplan") return clampNamed("gust", value);
  if (id === "desMiss") return clampNamed("fuel", value);
  if (id === "propEq") return clampNamed("ratio", value);
  if (id === "propNozzle") return clampNamed("expand", value);
  if (id === "propStage") return clampNamed("split", value);
  if (id === "propLoss") return clampNamed("throttle", value);
  if (id === "freqMargin") return clampNamed("lag", value);
  if (id === "freqDelay") return clampNamed("sample", value);
  if (id === "freqNotch") return clampNamed("bend", value);
  if (id === "loadMaxQ") return clampNamed("climbAcc", value);
  if (id === "loadQAlpha") return clampNamed("relWind", value);
  if (id === "loadEnv") return clampNamed("entrySpeed", value);
  if (id === "fatSN") return clampNamed("relStress", value);
  if (id === "fatMiner") return Math.round(clampNamed("hardCount", value));
  if (id === "fatMargin") return clampNamed("relScatter", value);
  if (id === "weibHazard" || id === "weibSurvival") return clampNamed("weibBeta", value);
  if (id === "weibCensor") return clampNamed("censorAt", value);
  if (id === "sysSeries") return clampNamed("partRel", value);
  if (id === "sysParallel") return Math.round(clampNamed("redCount", value));
  if (id === "sysKofN") return Math.round(clampNamed("kReq", value));
  if (id === "diagRes") return clampNamed("diagDrop", value);
  if (id === "diagRoc") return clampNamed("rocSep", value);
  if (id === "diagDelay") return Math.round(clampNamed("persistN", value));
  return value;
}

export const COLUMNS: Record<Column, { name: string; label: string; unit: ColumnUnit; words: string[] }> = {
  height: { name: "Height", label: "Height (m)", unit: "m", words: ["height", "state", "position"] },
  rate: { name: "Rate", label: "Rate (m/s)", unit: "m/s", words: ["rate", "slope", "speed"] },
  stepped: { name: "Step", label: "Step (m)", unit: "m", words: ["step", "stair", "euler"] },
  truth: { name: "True height", label: "True height (m)", unit: "m", words: ["true", "truth", "exact"] },
  accel: { name: "Acceleration", label: "Acceleration (m/s²)", unit: "m/s2", words: ["accel", "acceleration"] },
  mass: { name: "Mass", label: "Mass (kg)", unit: "kg", words: ["mass", "weight", "tank"] },
  command: { name: "Command", label: "Command (N)", unit: "N", words: ["command", "ask"] },
  actual: { name: "Actual", label: "Actual (N)", unit: "N", words: ["actual", "thrust", "engine"] },
  reference: { name: "Reference", label: "Reference (m)", unit: "m", words: ["reference", "target", "setpoint"] },
  pHeight: { name: "P response", label: "P (m)", unit: "m", words: ["proportional", "p"] },
  iHeight: { name: "I response", label: "I (m)", unit: "m", words: ["integral", "i"] },
  dHeight: { name: "D response", label: "D (m)", unit: "m", words: ["derivative", "d"] },
  nonlinear: { name: "Nonlinear", label: "Nonlinear (m)", unit: "m", words: ["nonlinear", "full"] },
  linear: { name: "Linear", label: "Linear (m)", unit: "m", words: ["linear", "linearized"] },
  openHeight: { name: "Open loop", label: "Open loop (m)", unit: "m", words: ["open", "unstable"] },
  closedHeight: { name: "Closed loop", label: "Closed loop (m)", unit: "m", words: ["closed", "feedback"] },
  measured: { name: "Measured", label: "Measured (m)", unit: "m", words: ["measured", "sensor"] },
  hiddenMode: { name: "Hidden mode", label: "Hidden mode", unit: "unitless", words: ["hidden", "mode", "internal"] },
  continuous: { name: "Continuous", label: "Continuous (m)", unit: "m", words: ["continuous", "analog"] },
  discrete: { name: "Discrete", label: "Discrete (m)", unit: "m", words: ["discrete", "sample", "digital"] },
  thrust: { name: "Thrust", label: "Thrust (N)", unit: "N", words: ["thrust", "force"] },
  worldX: { name: "World X", label: "World X", unit: "unitless", words: ["world", "x", "component"] },
  worldZ: { name: "World Z", label: "World Z", unit: "unitless", words: ["world", "z", "component"] },
  pitch: { name: "Pitch", label: "Pitch (deg)", unit: "deg", words: ["pitch", "tip"] },
  axisGap: { name: "Axis gap", label: "Axis gap (deg)", unit: "deg", words: ["gap", "lock", "axis"] },
  quatW: { name: "quat w", label: "quat w", unit: "unitless", words: ["quaternion", "w"] },
  quatZ: { name: "quat z", label: "quat z", unit: "unitless", words: ["quaternion", "z"] },
  angle: { name: "Angle", label: "Angle (deg)", unit: "deg", words: ["angle", "theta"] },
  spin: { name: "Spin", label: "Spin (deg/s)", unit: "deg/s", words: ["spin", "rate", "omega"] },
  side: { name: "Side force", label: "Side force (N)", unit: "N", words: ["side", "force"] },
  moment: { name: "Moment", label: "Moment (N·m)", unit: "Nm", words: ["moment", "torque"] },
  attack: { name: "Attack", label: "Attack (deg)", unit: "deg", words: ["attack", "alpha", "aoa"] },
  fill: { name: "Fuel", label: "Fuel (kg)", unit: "kg", words: ["fuel", "fill", "propellant"] },
  offset: { name: "Offset", label: "Offset (m)", unit: "m", words: ["offset", "slosh", "cg"] },
  downrange: { name: "Downrange", label: "Downrange (m)", unit: "m", words: ["downrange", "range", "sideways"] },
  estimate: { name: "Estimate", label: "Estimate (m)", unit: "m", words: ["estimate", "filter", "prediction"] },
  aim: { name: "Aim", label: "Aim (deg)", unit: "deg", words: ["aim", "command", "guidance", "kick"] },
  ideal: { name: "Ideal", label: "Ideal (m/s)", unit: "m/s", words: ["ideal", "single", "stage"] },
  isp: { name: "Isp", label: "Isp (s)", unit: "s", words: ["isp", "impulse", "specific"] },
  push: { name: "Pressure", label: "Pressure (N)", unit: "N", words: ["pressure", "bell", "exit"] },
  qKpa: { name: "q", label: "q (kPa)", unit: "kPa", words: ["q", "dynamic", "pressure", "max-q"] },
  qAlpha: { name: "q·α", label: "q·α (kPa·deg)", unit: "kPa·deg", words: ["qalpha", "bending", "alpha"] },
  heatFrac: { name: "Heat frac", label: "Heat fraction", unit: "unitless", words: ["heat", "shield", "fraction"] },
  gAxial: { name: "Axial g", label: "Axial g", unit: "g", words: ["g", "axial", "load"] },
  damage: { name: "Damage", label: "Damage", unit: "unitless", words: ["damage", "life", "miner"] },
  loadPdf: { name: "Load", label: "Load density", unit: "%/MPa", words: ["load", "pdf", "scatter"] },
  strengthPdf: { name: "Strength", label: "Strength density", unit: "%/MPa", words: ["strength", "pdf", "margin"] },
  hazard: { name: "Hazard", label: "Hazard h(t)", unit: "1/flight", words: ["hazard", "weibull", "rate"] },
  survival: { name: "Survive", label: "Survival R (%)", unit: "%", words: ["survival", "reliability", "weibull"] },
  failure: { name: "Failed", label: "Failed F (%)", unit: "%", words: ["failure", "failed", "cdf"] },
  etaEst: { name: "MLE η̂", label: "MLE η̂ (flights)", unit: "flights", words: ["mle", "eta", "censor"] },
  naiveEst: { name: "Failed-only", label: "Failed-only mean", unit: "flights", words: ["naive", "mean", "failed"] },
  sysRel: { name: "System R", label: "System R (%)", unit: "%", words: ["system", "reliability", "series"] },
  idealRel: { name: "Ideal R", label: "Ideal R (%)", unit: "%", words: ["ideal", "parallel", "independent"] },
  resMag: { name: "|Residual|", label: "|Residual| (m/s²)", unit: "m/s2", words: ["residual", "innovation", "gate"] },
  persistCnt: { name: "Count", label: "Count", unit: "unitless", words: ["count", "persist", "window"] },
  tpr: { name: "Detection", label: "Detection %", unit: "%", words: ["tpr", "detection", "roc"] },
  fpr: { name: "False alarm", label: "False alarm %", unit: "%", words: ["fpr", "false", "alarm"] },
};

export function columnName(column: Column): string {
  return COLUMNS[column].name;
}

export function columnLabel(column: Column): string {
  return COLUMNS[column].label;
}

export function columnUnit(column: Column): ColumnUnit {
  return COLUMNS[column].unit;
}

export function columnWords(column: Column): string[] {
  return COLUMNS[column].words;
}

export function chartColumns(id: SceneId): Column[] {
  return sceneById(id).askable;
}

export function visualContext(id: SceneId): string {
  return sceneById(id).visual;
}

export function dragHint(id: SceneId): string {
  if (id === "state") return "Drag to set height";
  if (id === "step") return "Drag the mass";
  if (id === "mass") return "Drag to set the thrust";
  if (id === "engine") return "Drag to set the lag";
  if (id === "loopError") return "Drag to set Kp";
  if (id === "loopHover") return "Drag to set the growth μ";
  if (id === "loopMode") return "Drag to set the coupling";
  if (id === "loopSample") return "Drag to set the delay";
  if (id === "turnLock") return "Drag to set the pitch";
  if (id === "turnQuat") return "Drag to set the tumble";
  if (id === "turnGimbal") return "Drag to set the side force";
  if (id === "desMiss") return "Drag to set the fuel";
  if (id === "propEq") return "Drag to set the mass ratio";
  if (id === "propNozzle") return "Drag to set the expansion";
  if (id === "propStage") return "Drag to set the split";
  if (id === "propLoss") return "Drag to set the throttle";
  if (id === "freqMargin") return "Drag to add delay";
  if (id === "freqDelay") return "Drag to set the sample time";
  if (id === "freqNotch") return "Drag to move the bend";
  if (id === "loadMaxQ") return "Drag to set climb acceleration";
  if (id === "loadQAlpha") return "Drag to set crosswind";
  if (id === "loadEnv") return "Drag to set entry speed";
  if (id === "fatSN") return "Drag specimen to set cyclic stress";
  if (id === "fatMiner") return "Drag specimen to set hard landings";
  if (id === "fatMargin") return "Drag rack to widen load scatter";
  if (id === "weibHazard" || id === "weibSurvival") return "Drag rack to set shape β";
  if (id === "weibCensor") return "Drag wall to set the cutoff";
  if (id === "sysSeries") return "Drag chain to set part reliability";
  if (id === "sysParallel") return "Drag lane to set branch count";
  if (id === "sysKofN") return "Drag octaweb to set required k";
  if (id === "diagRes") return "Drag engine to set the thrust drop";
  if (id === "diagRoc") return "Drag board to set the separation";
  if (id === "diagDelay") return "Drag strip to set persist N";
  return "Drag the rocket";
}
