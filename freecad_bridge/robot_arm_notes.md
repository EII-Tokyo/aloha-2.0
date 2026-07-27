# Robot Arm Notes

## Follower: Seeed reBot Arm B601 DM

Source: `Seeed-Projects/reBot-DevArm`

- Role: follower arm
- Mechanical structure: 6 DOF arm + 1 gripper
- Motor family: Damiao 43 series
- Payload: 1.5 kg
- Max reach: 767 mm
- Weight: approx. 4.5 kg
- Supply voltage: DC 24 V
- Official assembled CAD source:
  - `assets/rebot_b601_dm/reBot_B601_DM_v1.1_20260425.step`
- Base-only parts currently used:
  - `01_BASE_Plate.step`
  - `01_BASE_Link.step`
  - `02_Base_Reinforcement_Part.step`
  - `02_Base_Motor_Shim.step`
  - `02_Arm_Yaw_Limit.step`

## Leader: Star Arm 102-LD

Source: `servodevelop/Star-Arm-102`

- Role: leader arm / teleoperation master
- Mechanical structure: 6 DOF + 1 end effector / handle joint
- Weight: 663 g
- Communication: UART via UC-01 hub
- Supply voltage: 12 V, 2 A optional power supply
- Joint ranges:
  - Joint 1: +/-110 deg
  - Joint 2: 0 to 180 deg
  - Joint 3: 0 to 270 deg
  - Joint 4: +/-90 deg
  - Joint 5: +/-65 deg
  - Joint 6: +/-150 deg
  - Gripper/handle: 0 to 90 deg
- Available CAD/description source:
  - URDF: `assets/stararm102/stararm102_description.urdf`
  - Meshes: `assets/stararm102/meshes/*.STL`

## Assembly Policy

- Do not manually place follower parts if the official assembled STEP can provide positions.
- For base-only work, import named base STEP parts only.
- Leader assembly is paused for now.
- Later full assembly should use the preserved official coordinates first, then apply only global placement transforms for mounting on the TRACER base.
