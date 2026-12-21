# :building_construction: Model
[:back: Back to the Foyer](../README.md)

The `Model` sublibrary is for computing the kinematics and dynamics of rigid body robots. They are utilized by the control classes to compute feedback. At present, there are two streams of robot models:
- Serial-link robots via the `KinematicTree` class, and
- Mobile robots via the `Unicycle` class (i.e. differential drive, or non-holonomic robots).

The `Model` classes contain important information such as:
- Spatial relationships,
- Dynamic properties,
- Joint limits and speed limits,
- etc.

These are then utilized by the control classes.

## Serial Link Robots

The `KinematicTree` class is the core for all dynamic modeling of rigid body systems. It can compute the full inverse dynamics for floating-base robots. All you need is a URDF file to generate the model. Below is a diagram of the class relationships:

```mermaid
    flowchart TD
    
    %% Definitions
    subgraph Math
      skew[SkewSymmetric]
    end

    subgraph Model
      tree[KinematicTree]
      joint[Joint]
      link[Link]
      body[RigidBody]
      pose[Pose]
    end

    subgraph Control
      serial[SerialLinkBase]
    end

    %%% Relationships
      skew ---> body
      pose ---> body
      body ---> link
      joint ---> link
      link ---> tree
      tree --> serial
```

The `KinematicTree` class provides important algorithms for things like:
- Forward kinematics,
- Jacobian matrices,
- Inertia and Coriolis matrices, and
- Gravitational torque.

## Mobile Robots

The mobile robot classes revolve around 2 important classes:
- The fundamental `Unicycle` class which contains the kinematic model for a mobile robot, and
- The `Obstacle2D` class which is used by controllers for collision avoidance.

The diagram below shows the relationships:

```mermaid
    flowchart TD
    
    %% Definitions
    subgraph Math
      shape[Shape]
    end

    subgraph Model
      obstacle[Obstacle2D]
      pose[Pose2D]
      body[RigidBody2D]
      unicycle[Unicycle]
    end

    subgraph Control
      base[UnicycleBase]
      feedback[UnicycleFeedback]
      mpc[UnicyclePredictive]
    end

    %%% Relationships
    shape ---> obstacle
    pose ---> body
    pose --> obstacle
    body ---> unicycle
    unicycle ---> base
    base ---> feedback
    base ---> mpc
    obstacle -.-> feedback
    obstacle -.-> mpc
```

[:top: Back to Top](#building_construction-model)
