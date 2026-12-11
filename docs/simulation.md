# Why `use_sim` Matters
The `use_sim:=true` parameter controls several critical differences between simulation and
real hardware:

**Clock source (wall time vs sim time)**

Real hardware uses the system **wall clock**. Isaac Sim uses its own **simulation clock** which
runs at a different rate. When `use_sim:=true`, all nodes set `use_sim_time: true`, meaning they
read time from the `/clock` topic published by Isaac Sim instead of the system clock. If you
forget this, TF timestamps (wall time) won't match sensor timestamps (sim time), and you get
errors like "no map received" or TF extrapolation warnings.

> **Important:** In Isaac Sim, the action graph **must** have `Isaac Read Simulation Time`
> connected to all ROS 2 publisher timestamp inputs AND to `ROS2 Publish Clock`. Without
> `/clock` being published, `use_sim_time: true` has no effect.

**Hardware interface**

| | Real hardware | Simulation |
|---|---|---|
| Wheels | CyberGear motors via CAN bus | `TopicBasedSystem` plugin (`/isaac_wheel_states`) |
| Arm | CyberGear + Dynamixel via CAN/serial | `TopicBasedSystem` plugin (`/isaac_arm_states`) |
| Lidar | RPLidar physical sensor | Isaac Sim lidar sensor (publishes `/scan` directly) |

When `use_sim:=true`, the URDF xacro switches from real hardware plugins to `TopicBasedSystem`,
and the SLAM launch skips launching the physical RPLidar node.

# Why the sim mirrors the real robot

If Isaac Sim is open while the **real** hardware launch is running, moving the
real arm moves the sim arm 1:1. This is not a sync of two clocks, it is just a topic subscription:

```
real motors → ros2_control (wall clock) → joint_state_broadcaster → /joint_states
                                                                        │ DDS (same ROS_DOMAIN_ID)
Isaac Sim OmniGraph: ROS2 Subscribe Joint State ────────────────────────┘
                     → Articulation Controller (position targets) → sim physics
```

- `/joint_states` carries joint **names and positions**. The OmniGraph subscriber reads the
  latest message and sets those positions as drive targets on the matching joints.
- It **ignores the message timestamp**. It only applies "the newest value I have" on each sim
  tick. So the real robot stamps with wall time, the sim runs on its own sim clock, and nothing
  compares them, which means no mismatch error.
- The sim lags the real arm by about one physics step plus network delay (a few ms), so it looks
  1:1. It is a *follower*, not a synchronized twin: if physics blocks a joint (collision, weak
  drive gains), the sim pose will differ and nothing corrects it back.

# Train the arm with Isaac Lab and run it on the real robot

Example: **reach**. The arm learns in simulation to move `ee_link` to a random target position, and
then the same policy drives the real arm. Isaac Lab with the Newton physics engine is used, **Isaac
Sim is not needed**. Robot model: `omniman_description/urdf/omniarm.urdf` (arm on a fixed base).

## 1. Install Isaac Lab

Follow the uv method: https://isaac-sim.github.io/IsaacLab/main/source/isaaclab/installation.html#installation-method-uv

Assumes Isaac Lab is in `~/IsaacLab`.

## 2. Connect our task (once)

```bash
cd ~/IsaacLab
uv run --extra importers python -c "print('ok')"    # installs the URDF importer
uv pip install -e ~/workspaces/nxp_omniman_ws/src/omniman_rl
```

The second line links `omniman_rl` into `~/IsaacLab/.venv` (nothing is copied). Run it again if the
task `Omniarm-Reach-v0` is ever not found, for example after `uv sync`.

## 3. Train

```bash
cd ~/IsaacLab
CUDA_VISIBLE_DEVICES=1 uv run --extra importers isaaclab train \
  --rl_library rsl_rl --task Omniarm-Reach-v0 physics=newton_mjwarp
```

- `CUDA_VISIBLE_DEVICES=1` selects the second GPU, omit it for the first.
- Takes about 4 minutes. Add `--num_envs 64 --max_iterations 100` for a quick test.
- Checkpoints: `~/IsaacLab/logs/rsl_rl/reach_omniarm/<date_time>/model_<N>.pt`
- Good result: `success_rate` near 1.0, `position_error` near 0.03 m.

### Watch training live

Training runs headless by default. Three ways to see it, from the least to the most intrusive:

1. **Curves (always on).** Rewards and success are written to the run folder. In another terminal:

   ```bash
   cd ~/IsaacLab
   .venv/bin/tensorboard --logdir logs/rsl_rl/lift_omniarm     # open http://localhost:6006
   ```

2. **Look at the policy so far.** A checkpoint is saved every 50 iterations. Open the newest one
   with `play` (section 4) in a second terminal while training goes on, and repeat it later to see
   the progress. It needs about 1 GB of GPU memory, so it fits next to the training.

3. **Open the viewer inside the training.** Add `--viz newton` to the `train` command, on the PC with
   the monitor. Every step is drawn, so training is slower, use fewer environments:

   ```bash
   uv run --extra importers isaaclab train --rl_library rsl_rl --task Omniarm-Lift-v0 \
     --num_envs 256 --viz newton
   ```

   The task and the checkpoints are the same as without it. Close the window or press Ctrl+C to stop.

You cannot change the task of a run that is already training: stop it and start again. If the
network input and output sizes stay the same, `--resume` continues from the last checkpoint instead
of starting from zero.

## 4. Play in the simulator

```bash
cd ~/IsaacLab
uv run --extra importers isaaclab play --rl_library rsl_rl --task Omniarm-Reach-v0 \
  --checkpoint ~/IsaacLab/logs/rsl_rl/reach_omniarm/<date_time>/model_999.pt \
  --viz newton --num_envs 16 physics=newton_mjwarp
```

Opens a window with 16 arms. Run it on the PC with the monitor, not over SSH. The small frame is the
target, there is no object. Without `--checkpoint`, `play` loads the newest run folder, which can be
an unfinished run with an untrained policy.

## 5. Run on the real arm (inference)

The package `omniman_rl_inference` runs the trained policy as a ROS 2 node. It reads `/joint_states`
and a target point, and sends joint position targets to `arm_group_position_controller` at 30 Hz.
The policy runs in plain numpy, no PyTorch or Isaac Lab is needed on the robot PC.

**a. Export the policy (training PC).** This converts the checkpoint to a small file and stores the
joint limits, home pose and target range with it:

```bash
cd ~/IsaacLab
uv run --extra importers python -I ~/workspaces/nxp_omniman_ws/src/omniman_rl/scripts/export_reach_policy.py \
  ~/IsaacLab/logs/rsl_rl/reach_omniarm/<date_time>/model_999.pt
```

It writes `omniman_rl_inference/models/reach_policy.npz`. Commit and push it, then `git pull` on the
robot PC.

**b. Build (robot PC).**

```bash
cd ~/workspaces/nxp_omniman_ws
colcon build --packages-select omniman_rl_inference
source install/setup.bash
```

**c. Start the robot with the position controller.** The policy needs `arm_group_position_controller`.
It starts by default (`use_trajectory:=false`), with `use_trajectory:=true` only the trajectory
controller runs and the policy has nothing to send to:

```bash
ros2 launch omniman_ros2_control nxp_omniman_launch.py
```

**d. Start the policy**, slowly at first, with the e-stop in reach:

```bash
ros2 launch omniman_rl_inference reach_inference.launch.py velocity_scale:=0.3
```

It starts from whatever pose the arm is in. The policy was trained around the home pose
`[0, -0.6, 0, -1.0, 0, 0]` rad, so behaviour far from it is untested.

**e. Enable and send a target:**

```bash
ros2 service call /reach_policy/enable std_srvs/srv/SetBool "{data: true}"
ros2 topic pub --once /reach_policy/target geometry_msgs/msg/PointStamped \
  "{header: {frame_id: base_link}, point: {x: 0.3, y: 0.0, z: 0.25}}"
```

Stop with `{data: false}`, the arm holds its last target.

Safety built into the node:
- Does nothing until `~/enable` is called.
- Any target is accepted, but the policy was trained only for x 0.20 to 0.40, y -0.20 to 0.20,
  z 0.12 to 0.40 m in `base_link`; outside that box its behaviour is untested. A target in another
  frame is converted with TF.
- Stops sending if `/joint_states` is older than 0.2 s.
- Joint speed is at most 1 rad/s times `velocity_scale`, and joint limits are enforced.

The numpy controller was checked against the training task in the simulator: observations and joint
targets match to 1e-6, and all 1409 targets in the test were reached.

## 6. Files

```
omniman_rl/                        training side, created for this project, not part of Isaac Lab
├── pyproject.toml                 registers the task with Isaac Lab
├── scripts/export_reach_policy.py checkpoint -> reach_policy.npz
└── omniman_rl/
    ├── assets/omniarm.py          robot: URDF path, home pose, motor gains
    ├── mdp/actions.py             speed limited joint action (1 rad/s)
    └── tasks/reach/               task: targets, rewards, PPO settings
omniman_rl_inference/              robot side, ROS 2 package
├── omniman_rl_inference/policy.py   policy and controller logic (numpy)
├── omniman_rl_inference/reach_node.py   ROS 2 node
├── launch/, config/               launch file and parameters
└── models/reach_policy.npz        exported policy
```

`omniman_rl/usd_cache/` and `*.egg-info` are generated.

## 7. Notes

- **Temp folder:** if training fails with `PermissionError` in `/tmp/https`, another user owns that
  folder. Use `export TMPDIR=$HOME/tmp` (add to `~/.bashrc`, run `mkdir -p ~/tmp`).
- **Motor gains:** Robstride joints use the real `effort_kp 500` / `effort_kd 5`. The Dynamixel
  wrist gains (19 / 1) are an estimate, tune them on the real arm.
- **Speed limit:** the simulator ignores the URDF velocity limit, so the action enforces 1 rad/s.
- **After editing the URDF:** delete `omniman_rl/usd_cache/`, it caches the converted robot.
- **Scope:** only position is rewarded, no orientation. The gripper stays closed.
- **New task:** copy `omniman_rl/omniman_rl/tasks/reach/`, change the config and register a new id in
  its `__init__.py`.
