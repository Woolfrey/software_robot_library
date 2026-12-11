# :control_knobs: Control

[:back: Back to the Foyer](../README.md)

## Serial Link Control

```mermaid
    flowchart BT
    
    %% Definitions
    subgraph Math
        A[QPSolver]
    end
    
    subgraph Model
        B[KinematicTree]
    end
    
    subgraph Control
        C[SerialLinkBase]
        D[SerialLinkKinematic]
        E[SerialLinkDynamic]
    end
    
    subgraph Trajectory
        F[SplineTrajectory]
        G[CartesianSpline]
    end
    
    %% Relationships
    C -.->|points to| B
    C -.->|inherits| A
    D ---> C
    E ---> C
    F -.->|joint <br> reference| Control
    G -.->|endpoint <br> reference| Control
```

```mermaid
classDiagram
    direction TB

    namespace Math {
        class QPSolver~DataType~
    }

    namespace Model {
        class KinematicTree
    }

    namespace Trajectory {
        class SplineTrajectory
        class CartesianSpline
    }

    namespace Control {
        class SerialLinkParameters {
            <<struct>>
            +cartesianPoseGain
            +cartesianVelocityGain
            +jointPositionGains
            +jointVelocityGains
            +controlFrequency
            +solverOptions
        }
        class SerialLinkBase {
            <<abstract>>
            #_model : shared_ptr~KinematicTree~
            #_endpointFrame : ReferenceFrame
            #_redundantTask : Vector
            +update()
            +resolve_endpoint_motion(motion)* Vector
            +resolve_endpoint_twist(twist)* Vector
            +track_endpoint_trajectory(pose, vel, acc)* Vector
            +track_joint_trajectory(pos, vel, acc)* Vector
            +set_redundant_task(task) bool
        }
        class SerialLinkKinematic
        class SerialLinkDynamic {
            #_dynamicControlBarrierScalar
        }
    }

    QPSolver <|-- SerialLinkBase : DataType = double
    SerialLinkBase <|-- SerialLinkKinematic
    SerialLinkBase <|-- SerialLinkDynamic
    SerialLinkBase o-- KinematicTree : shared
    SerialLinkBase ..> SerialLinkParameters : configured by
    SerialLinkBase ..> CartesianSpline : uses
    CartesianSpline *-- SplineTrajectory

    note for SerialLinkKinematic "Control output: joint velocities"
    note for SerialLinkDynamic "Control output: joint torques"
```

[:top: Back to Top](#control_knobs-control)
