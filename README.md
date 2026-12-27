# VoxPick: a voice-controlled robot that finds, picks and packs

A simulated 5-joint robot arm that finds things with a camera, picks them up and
puts them where they belong, on a voice or text command. Built with ROS 2, Gazebo,
MoveIt and Alexa.

| What it does | State |
|---|---|
| Sorts 28 colored blocks into 4 bins, including stacks | Works |
| Picks products from straight above, turning the gripper to match them | Works when it is told where they are |
| Finds and recognizes products with a trained detector | Trained, not connected to the arm yet |
| Packs an order into a box | In progress |

## Why this exists

I started this as a straightforward "learn ROS2 by building a 3-joint arm"
project — URDF, `ros2_control`, MoveIt, the usual pipeline. Once the arm could
move on command from Alexa, though, the 3 hardcoded poses it responded to
started bugging me. "Pick," "sleep," "wake" — fine for a demo, but it's not
actually *doing* anything with the world around it, just replaying fixed
joint angles on cue.

So I added a camera, taught it to find colored blocks, and wired that into
the same voice interface — the arm now picks up whichever block you actually
ask for, wherever it currently is, and drops it in the bin of the same color,
instead of reaching for a memorized spot. Say "sort" and it clears the whole
table.
Getting there took a lot more wrong turns than I expected going in: a camera
sensor that turned out to look sideways instead of down, a MoveIt planner
that happily planned the arm straight through a table because nobody ever
told it the table existed, a TCP point I had to remeasure three times because
the gripper's fingertip gap moves as the fingers close. I kept detailed
notes on all of that (and the reasoning behind each fix, not just the fix
itself) while building it — mostly for my own learning, but it's shaped how
I approach every bug since.

The arm has grown along with the tasks. Three joints could reach a block but not
choose the gripper's angle, so it got a wrist, and later a joint that turns the
gripper. Now I'm moving from colored blocks to real products: the goal is to ask
for "two coffee cans and a tea box" and have the robot pack them.

## Packages

| Package | Description |
|---|---|
| `voxpick_bringup` | Top-level launch files that bring up the simulated robot. |
| `voxpick_description` | URDF/xacro robot description, meshes, Gazebo worlds, product models, overhead camera, and `ros2_control` hardware interface. |
| `voxpick_controller` | Launch files and configuration for spawning `ros2_control` controllers (joint state broadcaster, arm, gripper). |
| `voxpick_moveit` | MoveIt configuration for motion planning. |
| `voxpick_msgs` | Custom action/message definitions (e.g. `VoxpickTask`, carrying the detected blocks' positions and colors for dynamic picks). |
| `voxpick_remote` | Remote control interfaces: the Alexa skill backend, the task action server (wake, sleep + MoveIt Task Constructor pick and place), the Behavior Tree sort server, the text command interpreter, and a standalone `mtc_demo`. |
| `voxpick_vision` | Finds the colored blocks with the overhead camera (color + depth) and publishes their positions. Also makes the labeled training pictures of the products. |
| `voxpick_cpp_examples` | Example C++ nodes. |

## Prerequisites

- ROS 2 (Humble or newer — tested on Jazzy)
- Gazebo / Ignition Gazebo, matching your ROS distro
- MoveIt 2
- MoveIt Task Constructor (installed by the `rosdep install` step below)
- Python 3 with `pip`
- `python3-opencv` and `cv_bridge` (usually already pulled in by `rosdep
  install` below — needed by `voxpick_vision` for color detection)
- [ngrok](https://ngrok.com/) (only needed for the Alexa remote interface)
- An Alexa developer account + skill configured in the [Alexa Developer Console](https://developer.amazon.com/alexa/console/ask) (only needed for the Alexa remote interface)

On modern Debian/Ubuntu, system `pip` refuses to install packages globally
("externally-managed-environment" / PEP 668). Every `pip install` below
needs `--break-system-packages` appended, e.g.:
```bash
pip3 install flask --break-system-packages
```

## Setup

```bash
cd voxpick   # the root of this repo
rosdep install --from-paths src --ignore-src -r -y
colcon build
source install/setup.bash
```

### Alexa remote interface

`voxpick_remote` includes a Flask-based Alexa skill backend
(`alexa_interface.py`) that talks to the robot over a ROS 2 action client.
It requires an Alexa skill ID, which is kept out of source control via a
`.env` file, and a public HTTPS tunnel (ngrok) so Amazon's servers can reach
your local Flask server.

1. **Install the Python dependencies.** Flask/ask-sdk alone isn't enough —
   `ask-sdk-webservice-support` pulls in `certvalidator` → `oscrypto` for
   request-signature verification, and the version of `oscrypto` on PyPI
   (1.3.0) doesn't support OpenSSL 3.x, which every modern distro ships.
   Install it from a patched commit instead of letting pip pull the broken
   PyPI release:
   ```bash
   pip3 install flask flask-ask-sdk ask-sdk-core ask-sdk-model python-dotenv --break-system-packages
   pip3 uninstall -y oscrypto --break-system-packages
   pip3 install --break-system-packages git+https://github.com/wbond/oscrypto.git@1547f535001ba568b239b8797465536759c742a3
   ```
   If you skip the `oscrypto` patch, `alexa_interface.py` will crash on
   every request with `oscrypto.errors.LibraryNotFoundError: Error
   detecting the version of libcrypto` even though it starts up fine.

2. **Create a `.env` file at the workspace root** (same directory as this
   README) with your skill ID from the Alexa Developer Console
   (**Build** tab, or the URL of the console itself):
   ```bash
   echo "ALEXA_SKILL_ID=amzn1.ask.skill.<your-id>" > .env
   ```
   `load_dotenv()` searches upward from the current working directory, so
   this only gets picked up if you `ros2 launch` from the workspace root.
   `.env` is already in `.gitignore`.

3. **Start ngrok**, pointed at port 5000 (Flask's default):
   ```bash
   ngrok http 5000
   ```
   Keep this terminal open. Copy the `https://...ngrok-free.dev` (or
   similar) forwarding URL it prints.

4. **Set the skill's endpoint** in the Alexa Developer Console
   (**Build → Endpoint**) to that ngrok HTTPS URL, with `/` as the path.
   Save it.

5. **Launch the full stack** (see below) — `remote_interface.launch.py`
   (included in `simulated_robot.launch.py`) starts `alexa_interface.py`
   as a ROS node, which runs Flask on `127.0.0.1:5000`.

## Docker (reproducible setup)

Getting this project running natively required a fair amount of dependency
wrangling (see "Troubleshooting" below) —
the `Dockerfile` at the repo root exists specifically to eliminate that for
anyone else trying to run this. It builds a self-contained image (ROS2
Jazzy, Gazebo, MoveIt, every `rosdep` and Python dependency this project
needs) from a clean `osrf/ros:jazzy-desktop-full` base, so `docker build` +
`docker run` reproduces the exact working environment without touching
`rosdep` or `apt` by hand.

**Build the image** (from the repo root, where the `Dockerfile` lives):
```bash
docker build -t voxpick .
```

**Run it with GUI support**, so Gazebo/RViz actually render on your screen
instead of failing to find a display. This needs your host's X11 display
server shared into the container, plus your actual GPU device for hardware
rendering:
```bash
xhost +local:docker   # one-time per login session: trust local Docker connections
docker run -it \
  --env="DISPLAY=$DISPLAY" \
  --volume="/tmp/.X11-unix:/tmp/.X11-unix:rw" \
  --device=/dev/dri:/dev/dri \
  voxpick
```
This drops you into a shell inside the container with ROS2 and the
workspace already sourced (via `ros_entrypoint.sh`). From there:
```bash
ros2 launch voxpick_bringup simulated_robot.launch.py
```

**The Alexa node (`alexa_interface.py`) needs a `.env` file to start**,
same as native setup — `.env` is gitignored (it holds a real credential)
and `COPY src/ src/` in the `Dockerfile` only copies `src/`, so it's never
baked into the image either way. Pass it in at runtime instead, with
`--env-file`:
```bash
docker run -it \
  --env-file=.env \
  --env="DISPLAY=$DISPLAY" \
  --volume="/tmp/.X11-unix:/tmp/.X11-unix:rw" \
  --device=/dev/dri:/dev/dri \
  voxpick
```
Testing the Alexa integration for real still needs `ngrok` and a registered
Alexa skill (see above) — that stays a host-side workflow regardless of
Docker, since a throwaway container has no stable public address of its
own.

## Vision-grounded pick & place

The robot isn't limited to fixed poses anymore. There's a table with 28
blocks on it (7 each of red, blue, green and yellow) and one bin per color
beside the robot. The blocks are 8 to 16 cm tall, and four of them stand on top
of another block. A camera watches the workspace from above,
`voxpick_vision`'s `color_detector` node finds the blocks, and
`voxpick_remote`'s `command_interpreter` node turns a plain-text (or
voice) command into an actual pick-and-place sequence.

- **How it finds the blocks**: HSV color thresholding on the overhead camera
  feed, plus the camera's depth image. The depth of each pixel gives its position
  in the camera's frame, and `tf2` turns that into the robot's frame, so the
  detector knows the middle and height of each block's top face. If the camera
  moves, only its pose in the URDF has to change.
- **How it handles stacks**: a block under another one is left out until the top
  one is gone, so stacks come apart from the top.
- **How it decides what you asked for**: a small keyword/synonym matcher, on
  purpose not a paid LLM call — Claude Pro (the chat subscription) and the
  Anthropic API are separate products with separate billing, and I didn't
  want every test run to cost money. The parsing is isolated into one
  function (`extract_target_color` in `command_interpreter.py`), so swapping
  in a real LLM later is a small, contained change if I ever want it.
- **How it picks which block**: if several blocks match, it takes the one
  nearest the gripper. A block that others are in the way of is left for later.
- **How it checks its work**: `sort_server` runs every pick and sort as a
  [Behavior Tree](https://www.behaviortree.dev/). After the lift, the fingers
  show whether there is a block between them; if not, the arm skips the trip to
  the bin. After the trip, the camera checks that the block has left the table.
  Either way, a missed block is tried again from its new position, up to three
  times, then skipped.
- **How it actually moves a block**: `task_server` builds one
  [MoveIt Task Constructor](https://moveit.github.io/moveit_task_constructor/)
  (MTC) task: open gripper, approach, descend, close, lift, move above the
  matching bin, lower, release, rise above the bin. The whole sequence is planned
  before the arm moves, so an unreachable bin is caught before the block is
  picked up rather than while holding it. Blocks are dropped in turn at four spots
  in the bin, so they don't pile up and roll out.
- **What the wrist joints do**: the arm started with 3 joints, enough to reach
  a position but not to choose the gripper's angle there. `wrist_joint` adds
  that pitch (negative tilts the gripper down). A pick keeps the wrist straight
  if it can and bends it, up to 50 degrees, if another block is in the way.
  `gripper_roll_joint` turns the gripper to match how a product lies; picks in the
  block world leave it at 0. `joint_4` and `joint_5` are the gripper fingers.
- **How it avoids the other blocks**: `task_server` adds every block the camera
  has seen in the last minute to MoveIt's planning scene, at its measured height.
  If only blocked blocks are left, the gripper may brush neighbors of about the
  same height, but never taller ones.

Two limits: the camera check shows that a block left the table, not that it
landed in the bin. And where blocks stand very close together, the gripper can fail
to get between them and skip a block.

The pick-and-place speed is set by `kVelocityScale` and `kAccelerationScale`
at the top of `task_server.cpp`, as fractions of the limits in
`joint_limits.yaml`.

Once the full stack is running (see below), try it with no Alexa setup needed
at all:
```bash
ros2 topic pub --once /voice_command std_msgs/msg/String "{data: 'pick up the red one'}"
```
Sort the whole table, or just one color:
```bash
ros2 topic pub --once /voice_command std_msgs/msg/String "{data: 'sort'}"
ros2 topic pub --once /voice_command std_msgs/msg/String "{data: 'sort out the red blocks'}"
```
Stop a pick or a sort (if the arm is holding a block, it drops it at the next move; above the
bin it still counts as sorted):
```bash
ros2 topic pub --once /voice_command std_msgs/msg/String "{data: 'stop'}"
```
Or, with the Alexa skill wired up, just ask it: "pick up the blue one," "grab
the red block," etc. — the skill now has a `PickColorIntent` with a `color`
slot (built on `AMAZON.Color`) feeding into the exact same text pipeline, and
a `SortIntent` with an optional color. `AMAZON.StopIntent`,
`AMAZON.CancelIntent` or a custom `StopIntent` stops a pick or a sort.

### Order packing (in progress)

The next step is a robot that packs an order: it finds the right products and puts
them in a cardboard box. `order_world.sdf` has the table, the box and four scanned
products (credits in `src/voxpick_description/models/CREDITS.md`). It needs the trained
network (see below). Start everything with:
```bash
ros2 launch voxpick_bringup simulated_robot.launch.py scene:=order
```
Then type an order:
```bash
ros2 topic pub --once /voice_command std_msgs/msg/String "{data: 'two coffee cans and a tea box'}"
```
`sort` or `pack everything` packs the whole table, and `stop` ends an order. The products are
coffee cans, coffee jars, chocolate powder and tea boxes. The robot doesn't guess: if it
doesn't understand a word, or a number is missing, it says so and picks nothing. If the table
runs out of a product, it packs what is there and reports what is missing. If a product slips
out of the gripper on the way to the box, it doesn't count: the robot picks another one. After
three drops in a row it stops.

To order by voice, add an intent to the skill in the Alexa Developer Console (**Build** tab):

1. Under **Intents**, add a custom intent named `OrderIntent`.
2. Add a slot named `order` with the type `AMAZON.SearchQuery`, which passes on free speech.
3. Add these sample utterances (**Bulk Edit** takes them all at once), then save and build:
   ```
   pack {order}
   please pack {order}
   pack me {order}
   can you pack {order}
   i want {order}
   i need {order}
   i would like {order}
   get me {order}
   bring me {order}
   order {order}
   ```

Then say "pack two coffee cans and a tea box". Alexa says what the robot answers, for example
"Packing 2 coffee cans and 1 tea box" or "I am still busy. Say stop first." She can't speak up
when the order is finished; that is only in the terminal.

`product_detector` runs the network on the overhead camera and gets each product's name and
the corners of its top. The depth camera adds the height, and together they give the
position and the angle. A product that the arm partly covers is left out until the arm has
moved away. The network runs in its own process, because PyTorch and ROS need different
NumPy versions.

Here the arm picks from above: it points the gripper straight down, turns towards the
product at a safe height, and only then comes down. A pick (`VoxpickTask`) can say in
`target_angle` which way to close the fingers, and the gripper turns to match. Pointing
straight down it reaches about 1.5 m; for products farther away the gripper leans outward, only
as much as needed.

Color can't tell these products apart, so a neural network does. Its training
pictures come from Gazebo: each one shows products standing and lying at random
spots, with random light and a random arm pose. Each label holds the four corners of
a product's top, so the detector also learns how the product is turned. This saves
100 labeled pictures in `datasets/products`, in the format YOLO reads for turned boxes
(OBB):
```bash
ros2 launch voxpick_vision training_pictures.launch.py count:=100 seed:=1
```
Use another `seed` for other tables. About 15% of the pictures are kept apart for testing.

Training runs in its own Python environment, so it can't disturb the NumPy version ROS
needs. It uses [Ultralytics YOLO](https://github.com/ultralytics/ultralytics) (AGPL-3.0
license) and works without a graphics card:
```bash
python3 -m venv .venv
.venv/bin/pip install torch torchvision --index-url https://download.pytorch.org/whl/cpu
.venv/bin/pip install ultralytics
.venv/bin/yolo obb train model=yolo11n-obb.pt data=datasets/products/data.yaml imgsz=640 epochs=50 batch=8 device=cpu
```
The pictures and the trained network are not in this repo. With 600 pictures, 50 epochs
took 73 minutes on a laptop processor. `product_detector` expects the network at
`runs/products_640/weights/best.pt`; copy yours there, or change its `network` parameter.

### Results so far

All in simulation.

| Test | Result |
|---|---|
| Sorting the block table with the camera (28 blocks, 4 of them stacked) | 28 of 28 in the right bin |
| Packing 12 standing products, positions given | 12 of 12 in the box |
| Packing products turned 15 to 90 degrees, standing and lying, positions given (last three sets) | 60 of 60 in the box |
| Packing products found by the camera (6 tables, 51 products) | 50 of 51 in the box, one on its rim |
| ...of those, products 1.51 to 1.71 m away | 15 of 15 in the box |
| Detector: products found and named right in the 79 kept-apart pictures | 654 of 664 |
| Detector: position and angle error | usually 1 to 2 mm and about 1 degree |

Every product the detector got wrong was partly hidden behind the arm. Known gaps: lying
cans roll away in Gazebo, so they are untested.

### Design decisions

| Decision | Why |
|---|---|
| Pick products from straight above | A flat gripper sweeps low over the table and hits the neighbors |
| Stop above the table before every pick | Going there directly, the gripper pushed products about 10 cm away |
| Lean the gripper outward for far products, as little as possible | A lean of 5 to 10 degrees adds about 20 cm of reach; more would grip turned products worse |
| A fifth joint that turns the gripper | Without it, most picks failed once a product was turned 30 degrees |
| Plan the whole pick before moving | An unreachable bin is found before the block is picked up |
| Check every block pick and retry | A missed block is noticed instead of silently skipped |
| Refuse an order with an unknown word | Leaving out a misheard product, or guessing, would pack the wrong box |
| Train on pictures from Gazebo | The labels are free and exact |
| Label the turned top of each product | The gripper needs its middle and its angle, not just a box around it |
| Train at 640 pixels instead of 960 | The only failures came from the arm hiding products, which sharper pictures can't fix |

### MTC demo

`mtc_demo` is the small standalone program I used to learn MTC before moving it
into `task_server`. It always picks `red_block_1` from its starting position
and drops it in the red bin. With the full stack running:
```bash
ros2 launch voxpick_remote mtc_demo.launch.py
```
RViz's "Motion Planning Tasks" panel shows its stages, which helps when one of
them fails to plan.

## Launching everything (recommended order)

Use three terminals:

**Terminal 1 — ngrok** (only if testing the Alexa interface):
```bash
ngrok http 5000
```

**Terminal 2 — the ROS 2 stack:**
```bash
cd voxpick   # the root of this repo
source install/setup.bash
ros2 launch voxpick_bringup simulated_robot.launch.py scene:=blocks
```
`scene` picks the table and the matching robot settings:

| Scene | On the table |
|---|---|
| `blocks` (default) | 28 colored blocks, different heights, some stacked |
| `blocks_small` | 16 colored blocks |
| `order` | 12 standing products and the order box (needs the trained network) |
| `order_mixed` | the same, with products turned any way and some lying down |

This brings up Gazebo/Ignition with the robot (overhead camera, table, and blocks
included in the world), the `ros2_control` controllers, MoveIt + RViz, and
the remote interface — task server, Alexa Flask backend, color or product detector, and
command interpreter — all in one launch. Nothing extra to run by hand.

Watch this terminal's output for a few seconds after launch:
- `[alexa_interface.py-N]` should **not** print a traceback and should
  stay running. If it dies immediately, it's almost always a missing
  Python package — see "Alexa remote interface" above.
- If you ever restart this launch after changing Python dependencies
  (e.g. reinstalling `oscrypto`), the *old* process needs to actually be
  killed and relaunched — a `pip install` doesn't affect code already
  loaded in a running process.

**Terminal 3 — test it** (run `source install/setup.bash` here too):
- For pick and place: send a text command to `/voice_command`, as shown in
  "Vision-grounded pick & place" above.
- For motion planning: use the RViz "Motion Planning" panel that comes up
  automatically (Plan, then Execute).
- For the Alexa skill: either the **Alexa Simulator** in the Developer
  Console (**Test** tab, must be enabled for "Development"), or from the
  terminal with the ASK CLI (`npm install -g ask-cli` → `sudo` if you hit
  `EACCES`, then `ask configure`):
  ```bash
  ask dialog --skill-id amzn1.ask.skill.<your-id> --locale en-US --stage development
  ```
  Note: with `ask dialog` (and the real device/Alexa app), you must open
  the skill by its **invocation name** first (`open <invocation name>`)
  before any bare intent utterance like "grab the pen" will resolve — this
  is normal session behavior, not a bug.

## Troubleshooting (things that have actually gone wrong)

- **MoveIt execution fails with `Invalid Trajectory: start point deviates
  from current robot state more than 0.01`** — the `controller_manager`'s
  `update_rate` in `voxpick_controller/config/voxpick_controller.yaml`
  was too low (10 Hz). `/joint_states` wasn't being published often enough
  for MoveIt's execution-state check to keep up. Fixed by raising it to
  `update_rate: 100`.

- **RViz warning: `planning_scene_monitor: Maybe failed to update robot
  state, time diff: <huge number>`** — the `rviz_node` in
  `voxpick_moveit/launch/moveit.launch.py` wasn't getting
  `use_sim_time`, so its internal clock ran on wall time while Gazebo's
  `/clock` and `/joint_states` were stamped with sim time. Fixed by adding
  `{"use_sim_time": is_sim}` to the rviz node's parameters alongside
  `move_group`.

- **Alexa simulator says "There was a problem with the requested skill's
  response" / ngrok shows `502 Bad Gateway`** — nothing is listening on
  port 5000. Either `ros2 launch` isn't running at all, or
  `alexa_interface.py` crashed on startup. Check Terminal 2's output for a
  traceback right after `[alexa_interface.py-N]: process started`.

- **`ModuleNotFoundError: No module named 'flask'`** — the Python
  environment `ros2 launch` uses doesn't have the Alexa dependencies
  installed. Install with `--break-system-packages` (see above).

- **`oscrypto.errors.LibraryNotFoundError: Error detecting the version of
  libcrypto`** — PyPI's `oscrypto` (1.3.0) doesn't support OpenSSL 3.x.
  Reinstall from the patched git commit (see above), **then restart
  `ros2 launch`** — a currently-running process won't pick up a package
  you just reinstalled.

- **A trained utterance (e.g. "grab the pen") still triggers
  `AMAZON.FallbackIntent`** — the interaction model was edited/saved but
  never *rebuilt*. In the console: **Build → Interaction Model → Intents**,
  check "Last successful build" at the top. Click **Build Model** (not
  just Save) and wait for it to finish before retesting.

- **Can't type into the Alexa Simulator's input box** — known flaky
  browser UI. Try disabling browser extensions (VPN/ad-block extensions
  especially), hard-refresh (Ctrl+Shift+R), or fall back to testing via
  the ASK CLI (`ask dialog`, see above) instead of the web simulator.

- **`ask dialog` says "This utterance did not resolve to any intent in
  your skill"** for an utterance that works fine in the browser — you
  need to open the skill with its invocation name first in that CLI
  session (`open <invocation name>`); bare intent utterances only resolve
  inside an active session.

- **The arm "successfully" plans a path straight through the table** — no
  collision error, nothing — because MoveIt's planner only avoids obstacles
  it actually knows about (its own "planning scene"), which is completely
  separate from whatever Gazebo is physically simulating. A table that only
  exists in the SDF world is invisible to MoveIt. Fix: register it as a
  `moveit_msgs::msg::CollisionObject` via `PlanningSceneInterface` (done once,
  in `task_server`'s constructor) with the same size/pose as the real table.

- **A Gazebo camera points sideways instead of where you aimed it** — a
  camera sensor's "forward" is its link's local **+X** axis by default, not
  +Z like the ROS "optical frame" convention you might expect. `rpy="0 0 0"`
  on the mounting joint leaves it pointed along +X, which is sideways
  relative to most robots. Check the actual aim with the sensor's
  `visualize:true` frustum cone in the Gazebo GUI — don't just trust the
  rotation math, a sign error here is easy to make and easy to miss.

- **The gripper's grasp point drifts between measurements** — if you're
  using RViz's "Publish Point" tool to measure a point near the fingertips
  (e.g. for a TCP frame), remember the fingers *rotate*, they don't slide —
  the visual gap between them shifts with the gripper's joint angle. Measure
  at the angle the gripper will actually be at during a real grasp, zoom in
  close before clicking, and expect to redo it at least once.

- **A pick command does nothing and the log says `No detection yet for
  <color>`** — the command arrived, but `color_detector` isn't running. If
  its log says a module "compiled using NumPy 1.x cannot be run in NumPy
  2.x", a `pip install` has put a newer NumPy or OpenCV in `~/.local`, which
  `cv_bridge` can't use. `remote_interface.launch.py` already avoids this by
  setting `PYTHONNOUSERSITE=1` for that node; set it yourself if you start
  `color_detector` with `ros2 run`.

- **MTC planning fails with `Unable to sample any valid states for goal
  tree` or `min_fraction not met`** — the arm can't hold every gripper angle. Give
  `MoveTo` joint values from position-only IK instead of a Cartesian target,
  and raise `CartesianPrecision.rotational` for straight-line moves (the
  default is only 0.01 rad).

- **MTC plans but won't execute** — `move_group` needs the
  `move_group/ExecuteTaskSolutionCapability` capability. It's set in
  `moveit.launch.py` and comes from the
  `moveit-task-constructor-capabilities` package.

- **Build or launch errors after moving the workspace folder** — colcon
  stores absolute paths in `build/` and `install/`. Delete both and rebuild.
