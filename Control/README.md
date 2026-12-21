# :control_knobs: Control

[:back: Back to the Foyer](../README.md)

> [!NOTE]
> At present this README file only contains high-level information. I'll add more details if/when I get the time. If you would like to see how to actually implement these controllers, check out [this repository](https://github.com/woolfrey/testing_robot_library).

The `Control` sublibrary provides classes for real-time feedback control of robots. In the current release it supports two types of robots:
1. Serial link robots (i.e. robot arms), and
2. Non-holonomic mobile robotics (i.e. differential drive / wheeled mobile robots).

## Serial Link Robots

There are 3 control classes for serial link robots:
- [SerialKinematicControl](https://github.com/Woolfrey/control_serial_link_velocity) (i.e. velocity control),
- [SerialLinkDynamic](https://github.com/Woolfrey/control_serial_link_dynamic) (i.e. torque control), and
- [SerialLinkImpedance](https://github.com/Woolfrey/control_serial_link_impedance) (also torque control, but with no dynamic modeling).

The diagram below illustrates the relationship between the control classes and other classes within `RobotLibrary`:

```mermaid
    flowchart TD
    
    %% Definitions
    subgraph Math
        solver[QPSolver]
    end
    
    subgraph Model
        tree[KinematicTree]
    end
    
    subgraph Control
        base[SerialLinkBase]
        impedance[SerialLinkImpedance]
        kinematic[SerialLinkKinematic]
        dynamic[SerialLinkDynamic]
    end
    
    subgraph Trajectory
        joint[SplineTrajectory]
        cartesian[CartesianSpline]
    end
    
    %% Relationships
    base ---> impedance
    base ---> kinematic
    base ---> dynamic

    base -.->|points to|tree
    base -.->|inherits|solver

    joint -.->|joint <br> trajectories|Control
    cartesian -.->|cartesian <br> trajectories|Control
```

The `SerialLinkBase` class provides a common interface between all the serial link control classes. This enables polymorphism so you can run different controllers for the same task. The serial link classes can achieve both:
- Joint trajectory tracking, and
- Cartesian trajectory tracking.

In the latter case, a [QP Solver](https://github.com/Woolfrey/software_simple_qp) is used to optimize the joint control subject to joint limits, singularity avoidance, and utilizing kinematic redundancy autonomously to enhance task performance.

## Mobile Robots

These classes are for non-holonomic robots. They are commonly referred to as differential-drive robots, but the actual kinematic model is "Unicycle" since it also extends to how bipedal robots are sometimes modeled when walking. This library features both feedback, _and_ predictive control. It is possible to pass information about obstacles to the controller to perform real-time collision avoidance.

The diagram below shows that relationship between classes and sub-libraries:

```mermaid
    flowchart TD
    
    %% Definitions
    subgraph Model
      unicycle[Unicycle]
      obstacle[Obstacle]
    end

    subgraph Control
      base[UnicycleBase]
      feedback[UnicycleFeedback]
      predictive[UnicyclePredictive]
    end

    subgraph Trajectory
      hermite[HermiteSpline]
      minarc[MinimumArcLength]
    end

    %%% Relationships
    unicycle ---> base
    base ---> feedback
    base ---> predictive
    obstacle -.-> feedback
    obstacle -.-> predictive
    hermite -.->|reference <br> state|Control
    minarc -.->|reference <br> state|Control
```

The `UnicycleFeedback` control class uses a [QP Solver](https://github.com/Woolfrey/software_simple_qp) to adhere to a control barrier function in order to avoid collision with obstacles. Since the robot is non-holonomic, the simple feedback controller is unable to circumnavigate obstacles. It _should_, however, decelerate in order to prevent a collision.

The `UnicyclePredictive` control class uses a custom differential dynamic programming algorithm to simultaneously track a desired trajectory, and drive around obstacles (where possible).

[:top: Back to Top](#control_knobs-control)
