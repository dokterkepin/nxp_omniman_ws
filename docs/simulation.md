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

The package `omniman_rl_inference` runs the trained policies as ROS 2 nodes. One node,
`policy_node`, runs every task (reach, lift, ...): it reads `/joint_states` and the task's inputs (a
target point, the cube), and sends joint position targets to `arm_group_position_controller` at
30 Hz and open/close to `gripper_controller`. What a policy reads and writes is stored in its
exported file, so a new task needs no new node. The policy runs in plain numpy, no PyTorch or
Isaac Lab is needed on the robot PC.

**a. Export the policy (training PC).** This converts the checkpoint to a small file and stores
everything the robot side needs with it (joint order, observations, actions, joint limits, start
pose, target range). It then runs the robot-side code next to the simulator and only writes the
file if both compute the same observations and joint targets:

```bash
cd ~/IsaacLab
uv run --extra importers python -I ~/workspaces/nxp_omniman_ws/src/omniman_rl/scripts/export_policy.py \
  --task Omniarm-Reach-v0 ~/IsaacLab/logs/rsl_rl/reach_omniarm/<date_time>/model_999.pt
```

It writes `omniman_rl_inference/models/reach_policy.npz` (`lift_policy.npz` for
`--task Omniarm-Lift-v0`). Commit and push it, then `git pull` on the robot PC.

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

**e. Send a target with the joystick and watch it in RViz.**

![RViz with the robot, the reach box and the target sphere](images/reach_policy.png)

What you see in RViz:
- the robot model;
- the white box, the area the policy was trained on (x 0.20 to 0.40, y -0.20 to 0.20, z 0.12 to 0.40 m
  in `base_link`);
- the sphere, the target. **Orange** = you are moving it, not sent yet. **Green** = this is where
  the arm was sent. **Red** = outside the white box, the policy was not trained there (red is shown even after
  you sent it).

Step by step (steps 1 to 3 each need their own terminal, with the workspace sourced):

1. Start the robot, as in step c:

   ```bash
   ros2 launch omniman_ros2_control nxp_omniman_launch.py
   ```

2. Start the joystick driver. It is not part of the policy launch:

   ```bash
   ros2 run joy_linux joy_linux_node --ros-args -p dev:=/dev/input/js0
   ```

3. Start the policy (step d). It also starts the joystick target node:

   ```bash
   ros2 launch omniman_rl_inference reach_inference.launch.py velocity_scale:=0.3
   ```

4. Open RViz, on any PC with the same `ROS_DOMAIN_ID`:

   ```bash
   ros2 launch omniman_ros2_control rviz_launch.py
   ```

   The RViz config already has the `Reach target` display on topic `/reach_target_marker`, and
   Fixed Frame `base_footprint`. If you do not see the sphere and the box, check that this display is
   ticked.

5. Move the target with the joystick. The sphere starts in the middle of the white box and turns orange
   while it moves:
   - left stick up/down: target forward and back (x)
   - left stick left/right: target left and right (y)
   - right stick up/down: target up and down (z)

6. Press **A**. The sphere turns green, the policy is enabled, and the arm moves to the sphere.
   Move the stick and press **A** again to send a new position.

7. Press **B** to stop. The policy is disabled and the arm holds its last target.

The button and axis numbers are in `omniman_rl_inference/config/joystick.yaml`. For another pad,
check them with `ros2 topic echo /joy`.

To send a point without the joystick, start the launch with `use_joystick:=false` and use:

```bash
ros2 service call /reach_policy/enable std_srvs/srv/SetBool "{data: true}"
ros2 topic pub --once /reach_policy/target geometry_msgs/msg/PointStamped \
  "{header: {frame_id: base_link}, point: {x: 0.3, y: 0.0, z: 0.25}}"
```

Stop with `{data: false}`.

Safety built into the node:
- Does nothing until `~/enable` is called.
- Any target is accepted, but the policy was trained only for x 0.20 to 0.40, y -0.20 to 0.20,
  z 0.12 to 0.40 m in `base_link`; outside that box its behaviour is untested. A target in another
  frame is converted with TF.
- Stops sending if `/joint_states` is older than 0.2 s.
- Joint speed is at most 1 rad/s times `velocity_scale`, and joint limits are enforced.

The numpy controller was checked against the training task in the simulator: observations and joint
targets match to 1e-6, and all 1409 targets in the test were reached.

**f. Pick and place a cube.** The lift policy grasps the cube and carries it, the reach policy
moves the gripper away afterwards.

Set up the real scene like the training:
- a 5 cm cube with a 4 cm ArUco marker (`4X4_50`, id 0) in the middle of the top face, its edges
  parallel to the cube edges;
- the table top 23 cm above the bottom of the mobile base (not the wheels), right in front of it;
- the cube on the table between x 0.17 and 0.44 m and y -0.12 and 0.12 m in `base_link`.

Step by step (each command in its own terminal, with the workspace sourced):

1. Start the robot, camera and ArUco detection:

   ```bash
   ros2 launch omniman_ros2_control nxp_omniman_launch.py
   ```

2. Start the joystick driver:

   ```bash
   ros2 run joy_linux joy_linux_node --ros-args -p dev:=/dev/input/js0
   ```

3. Start pick and place, slowly at first:

   ```bash
   ros2 launch omniman_rl_inference pick_place.launch.py velocity_scale:=0.3
   ```

4. Open RViz (`ros2 launch omniman_ros2_control rviz_launch.py`). The cube is drawn where the
   robot thinks it is: **blue** = the marker is seen, **yellow** = hidden, last position kept,
   **purple** = in the gripper. The white box is the area the cube can be carried to.

5. Move the sphere to the place spot with the joystick (its height does not matter, the cube goes
   back on the table) and press **A**. The arm then:
   1. moves to the start pose above the table, gripper open;
   2. grasps the cube and lifts it 6 cm;
   3. carries it to the place spot, 3 cm above the table;
   4. opens the gripper;
   5. moves the gripper 8 cm up.

   Each phase stops the arm if it takes longer than 20 s. **B** stops at any time, the arm holds
   its position. Follow it with `ros2 topic echo /pick_place/state`.

What to expect (simulator, 512 random trials with this exact sequence): the cube is lifted and
carried to the spot in 97% of the trials, and the arm is within 1.5 cm of the spot when the gripper
opens. After the release the cube ends a median 2.2 cm from the spot (44% within 2 cm, 14% within
1 cm), because it shifts a little when the fingers open. So this places a cube roughly, not
precisely. A trained release step would improve it.

Only the lift, with the sphere as the goal for the cube:
`ros2 launch omniman_rl_inference lift_inference.launch.py velocity_scale:=0.3`.

The camera is on the wrist, so the marker is hidden when the gripper is close to the cube.
`aruco_object_node` then keeps the cube where it was last seen, or moves it with the gripper while
the gripper holds it. "Holds" means the gripper joint is between `holding_min` and `holding_max` in
`config/aruco_object.yaml` (0.0 to 0.016 m). Check the real value once with the cube in the
gripper (`ros2 topic echo /joint_states`) and adjust them if needed.

## 6. Files

```
omniman_rl/                        training side, created for this project, not part of Isaac Lab
├── pyproject.toml                 registers the task with Isaac Lab
├── scripts/export_policy.py       checkpoint -> <task>_policy.npz, checked against the simulator
└── omniman_rl/
    ├── assets/omniarm.py          robot: URDF path, home pose, motor gains
    ├── mdp/                       speed limited joint action, cube observations and rewards
    └── tasks/reach/, tasks/lift/  tasks: scene, rewards, randomization, PPO settings
omniman_rl_inference/              robot side, ROS 2 package
├── omniman_rl_inference/
│   ├── policy.py                  runs any exported policy (numpy, no ROS)
│   ├── policy_node.py             ROS 2 node for any policy: joint states + inputs -> commands
│   ├── aruco_object_node.py       cube pose from the ArUco marker, follows the gripper when held
│   ├── aruco_target_node.py       ArUco marker as a reach target
│   ├── target_joystick_node.py    joystick target marker in RViz
│   └── pick_place_node.py         pick and place sequence using the two policies
├── launch/                        reach_inference, lift_inference, pick_place
├── config/                        parameters of each node
└── models/                        reach_policy.npz, lift_policy.npz
```

`omniman_rl/usd_cache/` and `*.egg-info` are generated.
