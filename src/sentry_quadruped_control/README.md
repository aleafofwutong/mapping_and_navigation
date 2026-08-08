# X30 Lite3 policy adapter

This package combines a command-synchronized X30 four-beat walking trajectory
with the ONNX policy distributed by `DeepRoboticsLab/Lite3_rl_deploy`. The
default `physical_walk` mode uses two-link inverse kinematics, a 75 percent
support phase, and IMU heading hold without a policy residual.

Available modes are `physical_walk` (default), `hybrid_trot` (optional policy
residual), `trot` (legacy deterministic gait), and `lite3` (the original direct
policy mapping). The policy modes are retained for comparison because the
Lite3 model is not calibrated for X30 dynamics.

This is a simulation adapter, not an X30-trained locomotion policy. Gazebo has
no hidden wheels or differential-drive plugin: base motion comes from foot
contacts, while a ground-truth pose relay supplies simulation odometry for SLAM
and Nav2.

Safety behavior includes a smooth stand transition, command and sensor
timeouts, raw-action clipping, joint-limit clipping, and command rate limits.
Do not deploy this policy on physical X30 hardware without retraining and
hardware-specific validation.

The model and policy behavior come from `DeepRoboticsLab/Lite3_rl_deploy`
commit `305d8e41f8e19227f7c534b89ffa3627a2c05f06`. Licenses for the DeepRobotics
model and vendored ONNX Runtime are installed with this package.
