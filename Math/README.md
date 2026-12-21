# :abacus: Math

[:back: Back to the Foyer](../README.md)

The `Math` sublibrary provides algorithms, and abstractions to the other classes within the library. The diagram below shows some of the more important class relationships:

```mermaid
    flowchart TD
    
    %% Definitions
    subgraph Math
      solver[QPSolver]
      shape[Shape]
      ellipsoid[Ellipsoid]
      plane[Plane]
      spline[Spline]
      skew[SkewSymmetric]
      polynomial[Polynomial]
    end
    
    subgraph Control
      serial[SerialLinkBase]
      unicycle[UnicycleFeedback]
      mpc[UnicyclePredictive]
    end

    subgraph Model
      obstacle[Obstacle2D]
      body[RigidBody]
    end

    subgraph Trajectory
      joint[SplineTrajectory]
      cartesian[CartesianTrajectory]
      hermite[HermiteSpline]
      minarc[MinimumArcLength]
    end

    %%% Relationships
    solver ---> serial
    solver ---> unicycle
    shape ---> obstacle
    plane -.-> shape
    ellipsoid -.-> shape
    skew -.-> body
    polynomial ---> spline
    spline --->joint
    joint ---> cartesian
    polynomial ---> hermite
    polynomial ---> minarc
    obstacle -.-> unicycle
    obstacle -.-> mpc
```

The QP solver is downloaded automatically from [this other library](https://github.com/Woolfrey/software_simple_qp).

[:top: Back to Top](#abacus-math)
