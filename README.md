\# Stewart Platform Simulation — C++ Robotics Control



A high-fidelity C++ simulation of a 6-DOF Stewart platform (parallel robot) 

with full FOC motor drive modeling and joint-space PD position control.



Built as a robotics C++ learning project, progressing from basic data structures 

to a complete closed-loop control simulation with safety monitoring.



\---



\## Architecture



SafetyMonitor

└── StewartPlatform

└── ActuatorState × 6

├── PDController       (position loop — outer)

└── FOCMotorDriver     (current loop — inner)

├── Motor electrical dynamics (id, iq, back-EMF)

└── Lead screw mechanical dynamics (stroke, velocity)



\### Control Hierarchy



| Layer | Rate | Description |

|---|---|---|

| Safety monitor | Every cycle | Velocity/force limit checking, ESTOP |

| PD position loop | 1 kHz | Stroke error → force command |

| FOC current loop | 10 kHz | iq\_ref → actual force via PI + decoupling |

| Plant simulation | 10 kHz | Electrical + mechanical dynamics |



\---



\## Features



\- \*\*Inverse kinematics\*\* — exact ZYX Euler rotation matrix, 6-leg length computation

\- \*\*Jacobian\*\* — unit vector Jacobian for future task-space control

\- \*\*FOC simulation\*\* — PI current controller with back-EMF decoupling, 

&#x20; voltage saturation, lead screw mechanical coupling

\- \*\*PD position control\*\* — gains designed via ZOH pole placement for 

&#x20; desired ωn and ζ

\- \*\*Safety monitor\*\* — state machine (READY/RUNNING/ESTOP/FAULT), 

&#x20; velocity and force limit checking, emergency stop

\- \*\*Configurable geometry\*\* — circular or custom attachment point layout

\- \*\*Precision switchable\*\* — `real\_t` alias for double/float switching



\---



\## Motor Model



Based on \*\*Maxon EC-i 40, 48V winding\*\*:



| Parameter | Value |

|---|---|

| Phase resistance R | 0.431 Ω |

| Phase inductance L | 0.461 mH |

| Torque constant Kt | 97.8 mNm/A |

| Flux linkage ψ | 2·Kt/(3·p) = 7.07 mWb |

| Rotor inertia J | 7.8 × 10⁻⁶ kg·m² |

| Pole pairs p | 3 |



Lead screw: 5 mm/rev, 90% efficiency, 2 kg moving mass.



\---



\## Building



\### Requirements

\- C++17 compiler (MSVC, GCC, Clang)

\- CMake 3.16+



\### Build



```bash

mkdir build \&\& cd build

cmake ..

cmake --build .

./StewartSim

```



\### Visual Studio

Open `Stewart\_Platform\_V1.sln` directly.



\---



\## Project Structure



Stewart\_Platform\_V1/

├── main.cpp

├── CMakeLists.txt

├── math/

│   └── Math.h              # Vector ops, rotation matrix, Clarke/Park

├── geometry/

│   ├── Geometry.h/.cpp     # Pose6DoF, PlatformGeometry

│   └── Kinematics.h/.cpp   # Inverse kinematics, Jacobian

├── actuator/

│   ├── MotorDriver.h/.cpp  # FOC motor driver simulation

│   └── ActuatorState.h/.cpp # Actuator with PD controller

├── control/

│   └── PDController.h      # PD position controller

└── platform/

├── StewartPlatform.h/.cpp  # 6-leg platform orchestration

└── SafetyMonitor.h/.cpp    # Safety state machine



\---



\## Simulation Results



Step response — pure heave (z = +5cm):

\- All 6 legs converge identically ✅

\- Settling time \~1.8s at ωn = 10 rad/s, ζ = 0.707 ✅



Step response — heave + roll (z = +5cm, roll = 0.1 rad):

\- 6 different target strokes correctly computed by IK ✅

\- All legs converge to individual targets ✅

\- Small overshoot (\~3%) on extended legs ✅



\---



\## Roadmap



\- \[ ] Field weakening for high-speed operation

\- \[ ] Forward kinematics (Newton-Raphson, requires Eigen)

\- \[ ] Task-space impedance control via Jacobian

\- \[ ] ROS2 node wrapper (rclcpp)

\- \[ ] Real hardware interface (CAN bus, ODrive)

\- \[ ] Multithreading (FOC at 10kHz, position at 1kHz)

\- \[ ] Web visualization (WebAssembly)



\---



\## Author



Masoud Roudneshin — PhD Electrical \& Computer Engineering  

Specialization: Robotics, Optimization and Control 

