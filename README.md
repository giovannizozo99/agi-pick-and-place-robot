# AGI Pick-and-Place Robot

**An autonomous line-following car delivers a payload to a 4-servo robot arm, which finds the car and picks up and places the payload.**

Built by team AGI ("A Group of Individuals") for Introduction to Engineering (ENGR112) at Ashesi University, Fall 2026. Team of 7.



https://github.com/user-attachments/assets/aadbb89d-c0d1-42d2-8cc1-fe52a077c889

*mind that battery does not match final payload specifciations*




https://github.com/user-attachments/assets/8547506e-4f3e-4564-8fcd-7b8205f63799




https://github.com/user-attachments/assets/2ebf609a-17fb-40ab-a561-9dd9d946977f




## How it works

```mermaid
flowchart LR
    A[Car follows the line] --> B[Car avoids tunnel walls]
    B --> C[Car stops on the stop line]
    C --> D[Arm sweeps with ultrasonic sensor]
    D --> E[Arm detects the car and adjusts for its edges]
    E --> F[Inverse kinematics calculates servo angles]
    F --> G[Arm picks up and places the payload]
```

**Car**
- Follows a line using a 5-sensor IR array
- Uses two side-mounted ultrasonic sensors to avoid the tunnel walls
- Stops on a line running across the track (perpendicular to the car), where the arm takes over

**Arm**
- 4 servos: base, shoulder, elbow and gripper
- Sweeps the base while an ultrasonic sensor looks for the car
- Adjusts its position from edge detection, then picks up the payload and places it
- Uses inverse kinematics to calculate the shoulder, elbow and gripper angles

## Engineering design
Before building, we did the design work in the course: written requirements and specifications, four concepts compared in a Pugh matrix, and calculations to justify the chosen design:
- Torque and safety-factor checks for the arm's servos
- Centre-of-gravity, tipping and wheel-slip analysis for the car
- Motor, speed and power calculations

The structure was designed in SolidWorks, with 3D-printed (PLA) and plexiglass parts.

## Team
| Name | Contribution |
|---|---|
| Giovanni | Arm code, calibration and testing, assembly, SolidWorks |
| Joy | Arm and car programming, testing, circuits, assembly, SolidWorks |
| Benetta | Circuits, assembly, car logic, project presentation, SolidWorks |
| Sompa | Car and arm programming, assembly, 3D printing, SolidWorks, team meeting organiser |
| Adara | Arm inverse kinematics math, arm circuit, assembly, SolidWorks |
| Solomon | Car assembly, car testing |
| Maame | Circuits, assembly, project presentation video |

## Parts
**Arm**
- Arduino Uno
- 4 servo motors (base, shoulder, elbow, gripper)
- 1 HC-SR04 ultrasonic sensor
- 3D-printed PLA links, base and gripper

**Car**
- Arduino Uno
- 2 DC motors with a motor driver, rear wheels and a front caster
- 5-sensor IR line-follower array
- 2 HC-SR04 ultrasonic sensors (side-mounted)
- 3D-printed PLA and plexiglass body

## Code
- `AGIRobotArmCode.ino`: sweeps with the ultrasonic sensor, detects the car, adjusts for edge detection, then picks up and places the payload
- `FinalLineANDTunnel.ino`: follows the line, avoids tunnel walls, and stops on the stop line
