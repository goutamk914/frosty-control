# System diagram

```mermaid
flowchart TB
  subgraph Sensors
    PP["Pinpoint odometry<br/>(PinpointLocalizer, Pedro)"]
    LL["Limelight 3A<br/>(NOT MOUNTED)"]
    ENC["Flywheel encoder<br/>(outtake getVelocity)"]
    IS["Intake ball sensor<br/>(NOT INSTALLED)"]
    GP["Gamepad 1"]
  end

  subgraph Shared
    CLK["MonoClock<br/>System.nanoTime"]
    PH["PoseHistory<br/>(capture-time lookup)"]
    PS["PipelineScheduler<br/>one owner, generation, settle"]
    VF["VisionFrame<br/>capture/receipt times, dedupe stamp"]
    LOG["EventLog → JsonlFileSink<br/>(background thread)"]
    ARB["ActuatorArbiter<br/>one owner per actuator"]
  end

  subgraph P3["Project 3 – localization"]
    TS["TagPoseSolver<br/>position only, HIVE at rest"]
    MG["MeasurementGate"]
    LM["LocalizationManager<br/>fixed-gain correction"]
  end

  subgraph P1["Project 1 – shooting assist"]
    HSE["HiveStateEstimator"]
    FM["FlywheelMonitor"]
    SR["ShotReadiness"]
    SA["ShootingAssist"]
  end

  subgraph P2["Project 2 – collection"]
    BP["BallProjector"]
    BT["BallTracker"]
    TSel["TargetSelector + CollectionGeometry"]
    AC["AcquisitionConfirmer"]
    CC["CollectionController"]
  end

  subgraph Actuators
    DRV["Drive motors<br/>(qual1main mixing or Pedro)"]
    STP["Stopper servo"]
    INT["Intake motor + CR servos"]
    FLY["Flywheel (open loop 0.56)"]
  end

  PP --> PH
  PP --> LM
  LL --> VF
  PS --> VF
  VF --> HSE
  VF --> TS
  VF --> BT
  HSE -- "rest state" --> TS
  PH --> TS
  TS --> MG --> LM
  LM -- "setPose (Pinpoint)" --> PP
  LM -- "correction events" --> CC
  ENC --> FM
  HSE --> SA
  FM --> SR --> SA
  PH -- "rotation since capture" --> SA
  PH -- "pose at capture" --> BT
  BP --> BT --> TSel --> CC
  IS --> AC --> CC
  GP --> SA
  SA --> ARB
  CC --> ARB
  GP --> ARB
  ARB --> DRV
  ARB --> STP
  ARB --> INT
  ARB --> FLY
  CLK -.-> PH
  CLK -.-> VF
  SA -.-> LOG
  CC -.-> LOG
  LM -.-> LOG
  HSE -.-> LOG
```

**Loop order** (Frosty Assist TeleOp):

1. clear bulk cache
2. odometry update, then record it in the history
3. read one camera frame
4. HIVE estimators (both alliances)
5. tag solve and gate
6. flywheel monitor
7. driver controls
8. assist update and ownership hand-over
9. actuator commands (each checked against its owner)
10. apply drive
11. telemetry at 10 Hz

Autos run the same pattern, with `follower.update()` last.
