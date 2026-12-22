# Icarus

Icarus is my study of rockets: a web simulator with a C++ landing engine, interactive lessons on rocketry concepts, high-power rocket flights, and more.

## Icarus-I
**Icarus-I** ([rockets/](rockets/)) is the first physical airframe, a LOC IV flown for Level 1 at Snow Ranch on 12 December 2026 on an H100W. High-Power Rocketry Level 1 certification was successfuly completed.

<table>
  <tr>
    <td align="center" width="50%">
      <img src="rockets/icarus-i/photos/02-l1-flight/01-icarus-i-snow-ranch.jpg" alt="Icarus-I at Snow Ranch before its Level 1 certification flight" width="420"/>
    </td>
    <td align="center" width="50%">
      <video src="https://github.com/user-attachments/assets/cd47d929-1031-4205-9d0b-78c7b2cc7b7b" width="420" controls></video>
    </td>
  </tr>
</table>

Flight 1 at Snow Ranch on an H100W-14A (8 s delay), 1617 g at liftoff, recovered intact.

## Icarus-S
**Icarus-S** ([sim/](sim/)) is the site at [icarus-arc.com](https://icarus-arc.com). It has two parts: 
- **Rocket Dynamics** (interactive lessons on rocketry concepts from a simple spring and burn up to descent and propellant), and 
- **Simulator** (climb, hot return, vertical landing, and a Moon divert).

<p align="center">
  <img src="sim/images/simulator-moon-divert.jpg" alt="Icarus-S Simulator running a lunar MPC divert from 280 m altitude onto the landing pad" width="900"/>
</p>

Moon divert in Simulator using MPC from 280 m.

**The engine** ([engine/](engine/)) is a C++ simulation of powered descent. The default plant is six degrees of freedom: position, velocity, a quaternion, body rates, and fuel, with thrust through a gimbal. PID, MPC, and SCvx fly the landing, and `IcarusStream` writes each sample as the flight runs. Landing is the hardest part because the rocket is lightest right at touchdown, and the hover loop goes unstable if you stay in it too long.

<p align="center">
  <img src="engine/images/trajectory_pid_3dof.png" alt="3-DOF powered descent from 300 m onto a drifting pad" width="900"/>
</p>

The picture is the earlier three-degree-of-freedom cascade PID landing from 300 m with wind and a drifting pad. As the tank burns down, the same thrust produces more acceleration near the ground.

<p align="center">
  <img src="engine/images/icarus-architecture.png" alt="Guidance, control, and dynamics for the 3-DOF landing" width="900"/>
</p>

Guidance turns position error into a target velocity, control turns velocity error into thrust, and dynamics integrates gravity, drag, and changing mass.
