# Selfcar

Selfcar is a vehicle-agnostic autonomy sandbox. The first target is a fictional
mid-size passenger car in a deterministic Python simulator. Vehicle-specific
limits live in JSON profiles, while mission, control and safety logic use a
stable interface.

> **Simulation only.** This repository is not approved for controlling a real
> vehicle or for public-road use. A physical adapter must remain disabled until
> independent hazard analysis, hardware emergency-stop design, closed-course
> testing and applicable regulatory approval are complete.

## Current MVP

- forward/reverse-capable kinematic bicycle model
- configurable dimensions, mass, steering, acceleration and braking limits
- waypoint following with speed control
- obstacle-aware safety supervisor and explicit emergency stop
- stale-state and invalid-number fail-closed behavior
- deterministic CLI demo and unit tests
- adapter boundary for future CARLA, ROS 2 or closed-course hardware work

## Architecture

```text
Mission -> Path follower -> normalized ControlCommand -> Safety supervisor
                                                        |
                                                        v
Vehicle profile -> Dynamics/adapter <-------------- safe command
```

No autonomy component knows a manufacturer or model. A later vehicle is added
as a new profile plus a tested adapter; planning and safety remain unchanged.

## Run

Python 3.11 or newer is recommended. No runtime dependency is required.

```bash
python -m selfcar.cli --profile configs/generic_midsize.json
python -m unittest discover -s tests -v
```

The demo drives a short virtual route and stops before a simulated obstacle.

## Vehicle profile contract

`configs/generic_midsize.json` is deliberately fictional. Replace it only with
verified engineering data. Units are SI: metres, seconds, kilograms, radians
and metres per second. The profile is validated at startup.

## Development roadmap

1. Deterministic simulation and safety invariants (current phase).
2. CARLA adapter, scenario suite and recorded regression tests.
3. ROS 2 message adapter in shadow mode only.
4. Hardware-in-the-loop with redundant independent emergency stop.
5. Closed-course validation by qualified automotive safety engineers.

Physical actuation and public-road operation are intentionally out of scope for
the current phase.
