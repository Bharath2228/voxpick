# VoxPick

**Say "two coffee cans and a tea box", and the robot arm finds them, picks them up and packs them.**

A simulated 5-joint robot arm that sees its table with a depth camera, plans its own moves and
takes orders by voice (Alexa) or text. Built with ROS 2, Gazebo and MoveIt 2.

<a href="docs/media/gazebo_order.mp4"><img src="docs/media/order_gazebo.gif" width="700" alt="The arm packs two coffee cans and a tea box in Gazebo"></a>

*Packing "two coffee cans and a tea box" (1.5x speed). Click any preview for the full video.*

## The story: from colored blocks to products

**It started with a course.** I built a simple 3-joint arm by following Antonio Brandi's course
"Robotics and ROS 2 - Learn by Doing! Manipulators". It could only move between stored positions. When
the course ended, I kept going on my own.

**The first real job was colored blocks.** You say "sort the blocks", and the arm clears a table of 28 blocks
into four bins, one for each color. A depth camera above the table shows the color, the place and the
height of every block, so the arm can even take stacks apart from the top. After every pick it looks
again, and if it missed a block, it tries again.

<a href="docs/media/gazebo_blocks.mp4"><img src="docs/media/blocks_gazebo.gif" width="600" alt="The arm sorts colored blocks into bins in Gazebo"></a>

*Sorting the blocks (2x speed)*

**Then came real products.** Color was no longer enough: a coffee jar and a tea box are both green.
Products also lie on their side or stand at an angle. So I trained a neural network to recognize them,
and gave the arm a joint that turns the gripper to fit each one.

**Now it packs orders.** You say "two coffee cans and a tea box":

1. **It answers:** "Packing 2 coffee cans and 1 tea box."
2. **It looks:** the network names every product and sees how it is turned; the depth camera adds
   exactly where and how high it is.
3. **It packs:** the arm picks up the products one by one and puts them in the box.
4. **It checks:** if it missed or dropped something, it tries again, just as with the blocks.
5. **It doesn't guess:** if it doesn't understand a word, it picks nothing and asks. If a product runs
   out, it packs the rest and reports what is missing.

Another video shows it [packing 12 products, some of them lying down](docs/media/gazebo_mixed.mp4).

## How it works

```mermaid
flowchart LR
    A["Voice (Alexa)<br>or text"] --> B["Read the order"]
    B --> C["Behavior tree:<br>look, pick, check, retry"]
    D["Overhead<br>depth camera"] --> E["Detect<br>blocks: color<br>products: YOLO11"]
    E --> C
    C --> F["Plan the whole pick<br>MoveIt Task Constructor"]
    F --> G["Robot arm<br>in Gazebo"]
    G -. "camera and gripper check" .-> C
```

This is what the robot detects while it packs an order, shown in RViz:

<a href="docs/media/rviz_order.mp4"><img src="docs/media/order_rviz.gif" width="600" alt="The detected products with their names in RViz"></a>

<details>
<summary>Show the same for the colored blocks</summary>
<br>

<a href="docs/media/rviz_blocks.mp4"><img src="docs/media/blocks_rviz.gif" width="600" alt="The detected blocks with their colors in RViz"></a>

</details>

Products are recognized by a YOLO11 network that I trained further on pictures made in Gazebo. How
each part works, and why I built it that way, is in **[docs/details.md](docs/details.md)**.

## What I achieved

The project began as a 3-joint arm that replayed three fixed poses. This is what it became:

| | At the start | Now |
|---|---|---|
| **Arm** | 3 joints | 5 joints; the gripper turns to fit each product and reaches up to 1.7 m |
| **Seeing** | nothing | a depth camera, blocks found by color, and products found by a network I trained myself |
| **Deciding** | one command, one fixed move | reads whole orders, picks, checks and retries |
| **Moving** | remembered positions | plans every pick around the other things on the table |

Measured in simulation:

| Test | Result |
|---|---|
| Blocks sorted into the right bin, some of them stacked | **28 of 28** |
| Products found by the camera and packed, on 6 different tables | **50 of 51**, one stuck on the rim of the box |
| Products recognized in pictures the network had never seen | **654 of 664** |
| Position error of the detector | usually **1 to 2 mm** |
| Count still right after "stop" at 79 random moments | **every time** |

| | |
|---|---|
| ![Overhead photo with eleven products, each outlined and named](docs/media/detected_products.jpg) | ![Overhead photo with the colored blocks, each outlined and named](docs/media/detected_blocks.jpg) |
| The trained network finds products, turned or lying down, and says how sure it is | The color detector finds the blocks |
| ![A cardboard box full of products](docs/media/packed_box.jpg) | ![Chart: accuracy rises from 44 to 89 percent during training](docs/media/training.svg) |
| All 12 products in the box after "pack everything" | How well it learned: a strict score that also judges how exactly each outline fits |

What I'm most proud of:

- **Training without a single hand-made label.** Gazebo made and labeled all 600 pictures: 521 to
  learn from and 79 for the test.
- **A robot that doesn't fool itself.** It checks the gripper on the way and the table after every
  pick, and picks again if something was missed or dropped.
- **One system from voice to gripper.** Alexa, vision, planning and control work together and start
  with one command.

## What I learned

**Robot control and planning**

- **ROS 2:** I split the robot's software into nodes that communicate through topics, and used actions
  for long tasks such as a pick, so they can report their result and be canceled at any time.
- **Kinematics:** I saw how the number of joints limits a robot. With three joints the arm could reach a
  position but not choose the gripper's angle, so I extended it to five.
- **Motion planning with MoveIt 2:** I set up collision-free planning, with the table, the bins and the
  neighboring objects as obstacles.
- **MoveIt Task Constructor:** I describe a pick as a chain of stages, from approach to release, and plan
  the whole chain before the arm moves.
- **Behavior trees:** I built the decision logic from small steps (look, pick, check, retry), which makes
  it easy to handle failures and to extend.

**Perception**

- **Depth camera and tf2:** I combine the color and depth images and transform the result into the
  robot's coordinates, which gives the 3D position and height of every object.
- **Computer vision with OpenCV:** I detect the colored blocks with color thresholds and contours.
- **Deep learning with YOLO11:** I generated and labeled my own training pictures in simulation, trained a
  detector for rotated objects, and measured it on pictures it had never seen.

**Building a complete system**

- **Simulation:** I modeled the arm in URDF, controlled it with `ros2_control`, and built the test scenes
  in Gazebo.
- **Voice control:** I created an Alexa skill with intents and slots and connected it to the robot
  through a Flask web service.
- **Testing:** Besides unit tests, I stopped the robot at random moments, which uncovered crashes that
  normal runs never showed.

## Quick start

You need Ubuntu 24.04 with [ROS 2 Jazzy](https://docs.ros.org/en/jazzy/Installation.html). `rosdep`
installs Gazebo, MoveIt and the rest. There is also a
[Docker image](docs/details.md#docker-reproducible-setup).

```bash
git clone https://github.com/Bharath2228/voxpick.git
cd voxpick
source /opt/ros/jazzy/setup.bash
rosdep install --from-paths src --ignore-src -r -y
colcon build
source install/setup.bash
ros2 launch voxpick_bringup simulated_robot.launch.py scene:=blocks
```

Then, in a second terminal in the same folder:

```bash
source install/setup.bash
ros2 topic pub --once /voice_command std_msgs/msg/String "{data: 'sort the blocks'}"
```

Without an Alexa setup, `alexa_interface.py` stops with an error at the start. Text commands work
anyway.

| Scene | On the table | Try |
|---|---|---|
| `blocks` | 28 blocks, some stacked | `sort the blocks`, `pick up the red one` |
| `blocks_small` | 16 blocks | `sort out the blue blocks` |
| `order` | 12 standing products | `two coffee cans and a tea box` |
| `order_mixed` | 12 products, some lying down | `pack everything` |

`stop` works in every scene. The two order scenes need the trained network, which is not in this
repo: [train it](docs/details.md#training-the-product-detector) first.

To talk to the robot, set up the [Alexa skill](docs/details.md#alexa). If something doesn't work, see
[Troubleshooting](docs/details.md#troubleshooting).

## Packages

| Package | What is in it |
|---|---|
| `voxpick_bringup` | The launch file that starts everything |
| `voxpick_description` | Robot model, Gazebo worlds, products, camera |
| `voxpick_controller` | Controllers for the arm and the gripper |
| `voxpick_moveit` | MoveIt configuration |
| `voxpick_msgs` | Actions for picking and sorting |
| `voxpick_remote` | Alexa, order reader, behavior tree and pick planning |
| `voxpick_vision` | Block and product detectors, training pictures |
| `voxpick_cpp_examples` | Small C++ examples from the beginning |

## Known limits

- It runs only in simulation so far.
- Products are dropped into the box from about 20 cm, so they don't lie neatly.
- Blocks that stand very close together can be skipped.
- Alexa can't announce when an order is finished; the terminal shows it.

The product models are scanned objects; see
[CREDITS.md](src/voxpick_description/models/CREDITS.md).
