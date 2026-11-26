# Assist Robot

Assist Robot defines common robot state, kinematic data and control interfaces used across device and application-specific plugins.

## Modules

- **`assist_robot`** contains the reusable robot data and components.
- **`assist_robot_gl`** renders robot-related geometry and state.
- **`assist_robot_imgui`** provides interactive robot inspection and controls.

Hardware integrations build on these modules while keeping vendor-specific communication in their own package.
