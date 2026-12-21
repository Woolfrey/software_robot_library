# :stopwatch: Trajectory
[:back: Back to the Foyer](../README.md)

This sub-library contains classes for generating trajectories; paths as functions of time. These are used as references by the control classes to compute feedback.

> [!NOTE]
> This README contains high-level information; I will add more detail if/when I get time. You can always checkout this [this repository](https://github.com/Woolfrey/testing_robot_library) to see how to utilize these classes.

The diagram below illustrates the important relationships.

```mermaid
    flowchart TD
    
    %% Definitions
    subgraph Math
      polynomial[Polynomial]
      spline[Spline]
    end

    subgraph Trajectory
      base[TrajectoryBase]
      splinetraj[SplineTrajectory]
      cartesian[CartesianTrajectory]
      trapezoidal[TrapezoidalVelocity]
      hermite[HermiteSpline]
      minarc[MinimumArcLength]
    end

    subgraph Control
      serial[SerialLink]
      unicycle[Unicycle]
    end

    subgraph Model
      pose[Pose]
      pose2d[Pose2D]
    end

    %%% Relationships
    base ---> splinetraj
    base ---> minarc
    base ---> trapezoidal
    polynomial ---> spline
    spline ---> splinetraj
    splinetraj ---> cartesian
    polynomial ---> hermite
    polynomial ---> minarc
    pose ---> cartesian
    pose2d ---> hermite
    pose2d ---> minarc
    trapezoidal ---> serial
    splinetraj ---> serial
    cartesian ---> serial
    hermite ---> unicycle
    minarc ---> unicycle
```

In general, there are 3 types of trajectories:
- Joint-space trajectories (for serial link robots) via `SplineTrajectory` and `TrapezoidalVelocity`,
- Cartesian trajectories (for serial link robots), and
- Trajectories for mobile robots via `HermiteSpline`, or `MinimumArcLength`.

[:top: Back to Top](#stopwatch-trajectory)
