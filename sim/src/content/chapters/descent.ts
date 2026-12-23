import { plain } from "../helpers";
import type { Reading } from "../types";

export const DESCENT_READING = {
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
} satisfies Record<string, Reading>;
