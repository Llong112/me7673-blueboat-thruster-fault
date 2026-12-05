# Project Overview

## System

The BlueBoat is a surface vessel with two motors, one on each side. The motors push together to move the boat forward, and a difference in thrust turns it. In the simulator, the boat approaches a straight wall, turns its bow toward it, and stops at a selected distance.

## Goals

Su et al. studied how propeller faults affect trajectory tracking in a differential-drive surface vessel [\[3\]](references.md#ref-3). This project asks a related question: when one motor loses power, how accurately can the BlueBoat stop at the requested distance with its bow facing the wall? I compare a PD controller with an input–output feedback linearizing controller at stopping distances of 1, 2, and 3 m. Both controllers run the same healthy cases and the same faults, with either the port or starboard motor delivering 75% or 50% of its healthy power. I compare stopping accuracy, heading error, settling time, and thrust demand.

## Simulator

The BlueBoat simulation builds on the ROS 2 UVMS Simulator and SimLab software [\[4\]](references.md#ref-4).

[AI use and contributions](https://github.com/Llong112/me7673-blueboat-thruster-fault/blob/main/README.md#ai-use-and-contributions)

## Connection to the Midterm

<a id="link-to-midterm"></a>

My midterm proposal asked whether an underwater vehicle could maintain its distance and heading relative to a wall when its sonar switched between 5 Hz and 20 Hz or temporarily lost measurements. The final project focuses on one part of that broader inspection problem: controlling the approach to the wall and coming to a stop. I use a surface vessel with reliable state feedback so I can isolate how a loss of motor power affects that maneuver.
