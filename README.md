<div align="center">

# DrinkBot

**A robot barista that runs on your computer. Build it, launch it, order a drink — step by step, from zero.**

A six-axis robotic arm picks up an empty cup, hands it to an automated drink
dispenser, fills your order ingredient by ingredient on a weighing scale, then
carries the finished drink to the serving tray. Everything happens inside a
free robot simulator on your own PC.

**No robot hardware. No robotics experience needed. 100% free.**

[![ROS 2 Humble](https://img.shields.io/badge/ROS%202-Humble-337ab7?logo=ros&logoColor=white)](https://docs.ros.org/en/humble/index.html)
[![Gazebo Classic 11](https://img.shields.io/badge/Simulator-Gazebo%20Classic%2011-f58220)](https://gazebosim.org/)
[![Ubuntu 22.04](https://img.shields.io/badge/Ubuntu-22.04%20LTS-E95420?logo=ubuntu&logoColor=white)](https://releases.ubuntu.com/22.04/)
[![License: MIT](https://img.shields.io/badge/License-MIT-green.svg)](LICENSE)
[![Beginner friendly](https://img.shields.io/badge/Difficulty-beginner%20friendly-brightgreen)](#step-1--install-ubuntu-2204)
[![PRs Welcome](https://img.shields.io/badge/PRs-welcome-ff69b4)](CONTRIBUTING.md)

**Watch it work — the full demo video (~1.5 min):**

[Play the demo video](docs/drinkbot_demo.webm) — GitHub does not play
repo-hosted `.webm` clips inline on repository pages, so this link opens the
video in your browser or downloads it instead.

*The video shows a complete order: the arm grabs a cup, the dispenser
fills it, and the finished drink lands on the serving tray.*

</div>

---

## What is DrinkBot?

Imagine a coffee shop where a robot arm is the barista. You press a button and
say *"one Classic Milk Tea, please"* — the robot picks an empty cup, puts it
under the drink machine, the machine pours tea, milk and syrup onto a built-in
weighing scale until the exact amount is reached, then the robot carries the
cup to the serving tray and waits for the next order.

**DrinkBot is exactly that, in software.** Two free open-source programs make
it possible:

| Program | What it is | Why we use it |
| --- | --- | --- |
| **ROS 2** (Robot Operating System) | The "operating system" that lets many small programs talk to each other and to robot hardware | It is the industry standard for robotics |
| **Gazebo** (Classic 11) | A 3D world simulator — a video game for robots | You can test a real robot program with **no real robot**, on your own computer |

The project is a complete, working robot barista system with three parts:

```
+------------------------+        +-------------------------------+
|        MenuOS          |        |      Robotic Arm System       |
|  orders - recipes -    |  goal  |  MoveIt 2 motion - gripper -  |
|  queue - status feed   +------->|  task sequencer - safety      |
+------------------------+        +---------------+---------------+
                                                  | authorize / dispense / ack
                                  +---------------v---------------+
                                  |      Dispensing System (DS)   |
                                  |  jars - pumps - valves -      |
                                  |  scale - ledger - faults      |
                                  +-------------------------------+
```

1. **MenuOS** — takes orders and knows the recipes (like the cashier).
2. **Robotic Arm System** — the 6-axis arm that moves cups around (the barista).
3. **Dispensing System (DS)** — jars, pumps, valves and a scale that pour the
   ingredients (the drink machine).

You do **not** need to understand any of that to run it. The steps below are
copy-and-paste. If you can install a program on a computer, you can run
DrinkBot.

---

## Table of contents

1. [What you need before starting](#what-you-need-before-starting)
2. [Step 1 — Install Ubuntu 22.04](#step-1--install-ubuntu-2204)
3. [Step 2 — Install ROS 2 and the robot tools](#step-2--install-ros-2-and-the-robot-tools)
4. [Step 3 — Download DrinkBot](#step-3--download-drinkbot)
5. [Step 4 — Build the project](#step-4--build-the-project)
6. [Step 5 — Start the simulation](#step-5--start-the-simulation)
7. [Step 6 — Order your first drink](#step-6--order-your-first-drink)
8. [Step 7 — Explore everything else](#step-7--explore-everything-else)
9. [Shutting down and restarting](#shutting-down-and-restarting)
10. [Troubleshooting — every error explained](#troubleshooting--every-error-explained)
11. [How DrinkBot works under the hood](#how-drinkbot-works-under-the-hood)
12. [Repository map — what every file is](#repository-map--what-every-file-is)
13. [FAQ](#faq)
14. [Known limitations](#known-limitations)
15. [Roadmap](#roadmap)
16. [Contributing, starring and license](#contributing-starring-and-license)

---

## What you need before starting

| Requirement | Minimum | Comfortable |
| --- | --- | --- |
| Computer | any PC/Mac from the last ~8 years | same |
| RAM | 8 GB | 16 GB |
| Free disk space | 30 GB | 60 GB |
| CPU cores | 2 | 4+ |
| Internet | needed once, for installing | — |
| Operating system | see Step 1 | Ubuntu 22.04 |
| Programming skill | **none** to run it | Python, if you want to modify it |

**Time budget, honestly measured:** installing Ubuntu in a virtual machine
30–60 min, installing ROS 2 about 20 min, building DrinkBot 10–20 min, first
run 5 min. Roughly **1.5 to 2 hours total**, most of it waiting for downloads.

### 30-second lesson: the terminal

All commands in this guide are typed into the **terminal** (also called the
command line). It is just a text window where you type a command and press
Enter.

- Open a terminal in Ubuntu: press **Ctrl + Alt + T**.
- Paste into the terminal: **Ctrl + Shift + V** (not Ctrl + V).
- After typing a command, press **Enter** and wait.
- When you see `$` at the start of a line in this guide, that symbol is *not*
  part of the command — do not type it.

That is genuinely all the computer skill this project needs.

---

## Step 1 — Install Ubuntu 22.04

DrinkBot runs on **Ubuntu 22.04** (a free operating system). ROS 2 Humble is
built for exactly this version, so use this version — not 20.04, not 24.04.

Pick the situation that matches you:

### A. "I already have Ubuntu 22.04" — skip to [Step 2](#step-2--install-ros-2-and-the-robot-tools)

Check your version: open a terminal and type `lsb_release -a`. You want
`Ubuntu 22.04.x LTS (Jammy)`.

### B. "I have Windows or macOS" — install a free virtual machine (recommended)

A virtual machine (VM) is a full computer running inside a window on your
computer. It is safe: anything you do inside it cannot harm your real machine.

1. Download **VirtualBox** (free) from <https://www.virtualbox.org/wiki/Downloads>
   and install it like any normal program. Keep clicking *Next*.
2. Download the **Ubuntu 22.04 Desktop ISO** (a 4.7 GB file) from
   <https://releases.ubuntu.com/22.04/> — the file is named like
   `ubuntu-22.04.5-desktop-amd64.iso`.
3. Open VirtualBox, click the blue **New** button and fill in:
   - Name: `Ubuntu22`
   - Type: `Linux`, Version: `Ubuntu (64-bit)`
4. Memory (RAM): set **8192 MB** (if your PC has 16 GB+) or **4096 MB** at the
   very minimum. Click *Next*.
5. Hard disk: choose *Create a virtual hard disk now*, then *VDI*, then
   *Dynamically allocated*, size **40 GB**. Click *Create*.
6. Select your new VM, click **Settings → Display**, and tick
   **Enable 3D Acceleration** (this makes the 3D robot world run smoothly).
7. Click **Start** (green arrow). When it asks for a start-up disk, choose the
   Ubuntu ISO you downloaded.
8. Choose *Install Ubuntu* → normal installation → *Erase disk and install
   Ubuntu* (this erases the **virtual** disk only — your real computer is
   untouched) → pick a username and password → wait ~15 minutes → reboot.
9. Log in. Welcome to Ubuntu.

### C. "I want Ubuntu as my real operating system (dual boot)"

Also fine and slightly faster than a VM. Download the ISO from the link above,
write it to a USB stick with [balenaEtcher](https://etcher.balena.io/), boot
from the USB, and follow the installer. Search *"install Ubuntu dual boot"* on
YouTube for a video walkthrough — hundreds exist.

> **Windows WSL2 note:** ROS 2 Humble runs under WSL2, but the Gazebo 3D
> window needs extra graphics setup on WSL. If you are a beginner, use the
> VirtualBox route — it just works.

---

## Step 2 — Install ROS 2 and the robot tools

Open a terminal (Ctrl + Alt + T). You will paste a few blocks of commands.
Each block takes 1–10 minutes. While a command runs, you will see text scroll
by — that is normal. Wait for it to finish before running the next block.

**Block 2.1 — Prepare the software sources** (about 1 minute):

```bash
sudo apt update
sudo apt install -y software-properties-common curl git
sudo add-apt-repository universe
```

`sudo` means "run as administrator" — Ubuntu will ask for the password you
chose during installation. **While typing a password in the terminal, nothing
appears on screen — not even dots. That is normal.** Type it and press Enter.

**Block 2.2 — Add the official ROS 2 repository** (about 1 minute):

```bash
sudo curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key -o /usr/share/keyrings/ros-archive-keyring.gpg
echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] http://packages.ros.org/ros2/ubuntu $(. /etc/os-release && echo $UBUNTU_CODENAME) main" | sudo tee /etc/apt/sources.list.d/ros2.list > /dev/null
sudo apt update
```

**Block 2.3 — Install ROS 2 Humble Desktop** (about 15–20 minutes, ~2 GB
download — go make a coffee):

```bash
sudo apt install -y ros-humble-desktop
```

**Block 2.4 — Install the robot tools DrinkBot uses** (about 5 minutes):

```bash
sudo apt install -y ros-humble-moveit \
  ros-humble-gazebo-ros-pkgs \
  ros-humble-gazebo-ros2-control \
  ros-humble-ros2-control \
  ros-humble-ros2-controllers \
  python3-colcon-common-extensions \
  python3-rosdep
```

**Block 2.5 — Set up rosdep** (ROS's package helper, 1 minute):

```bash
sudo rosdep init
rosdep update
```

(If `sudo rosdep init` says *"already exists"*, that is fine — skip it.)

**Block 2.6 — Make ROS load automatically in every terminal** (5 seconds):

```bash
echo "source /opt/ros/humble/setup.bash" >> ~/.bashrc
source ~/.bashrc
```

**Check it worked.** Type:

```bash
ros2 --help
```

You should see a long usage text starting with `usage: ros2 [-h] ...`.
If instead you see `ros2: command not found`, go back and re-run Block 2.6,
then try again.

---

## Step 3 — Download DrinkBot

One command:

```bash
git clone https://github.com/aungkoswe/DrinkBot.git
cd DrinkBot/drinkbot_ws
```

The first command downloads the whole project into a folder named `DrinkBot`
in your home directory. The second moves you into the part of it we build.

**No-git alternative:** on the GitHub page of this repository, click the green
**Code** button → **Download ZIP** → right-click the ZIP → *Extract Here* →
then open a terminal in the extracted folder and `cd` into `drinkbot_ws`.

Everything that matters lives inside `drinkbot_ws`:

```
DrinkBot/
├── README.md            ← this guide
├── LICENSE              ← MIT license
├── docs/                ← demo video + full PDF deployment guide
│   ├── drinkbot_demo.webm
│   └── DrinkBot_Deployment_Operation_Guide.pdf
└── drinkbot_ws/         ← the robot project itself (8 ROS 2 packages)
    ├── src/             ← all the source code (8 packages)
    ├── docs/            ← technical design documents
    └── tools/           ← a self-check script
```

---

## Step 4 — Build the project

Stay inside `drinkbot_ws`. You can always check where you are with `pwd`.

**Block 4.1 — Let rosdep resolve the remaining dependencies** (1–3 minutes):

```bash
rosdep install --from-paths src --ignore-src -y
```

**Block 4.2 — Build everything** (10–20 minutes on the first run; it is much
faster afterwards):

```bash
colcon build --symlink-install
```

You will see hundreds of lines of build output. Success looks like a final
summary of `8 packages` finished (with `Summary: 8 packages finished [...]`)
and **no red `Failed` lines**. Warnings in yellow are harmless.

**Block 4.3 — Load the freshly built programs** (must be repeated in every
new terminal before running DrinkBot commands):

```bash
source install/setup.bash
```

> The golden rule of this whole guide: **every new terminal you open must run
> `source install/setup.bash` inside `~/DrinkBot/drinkbot_ws` first**, or you
> will get `Package 'drinkbot_bringup' not found`. This is the single most
> common beginner mistake — not a bug, just how ROS works.

**Optional self-check.** Not sure the download is complete and consistent?
Run the built-in checker — it needs no ROS and reports any inconsistency:

```bash
python3 tools/check_workspace.py
```

---

## Step 5 — Start the simulation

In the same terminal:

```bash
ros2 launch drinkbot_bringup sim.launch.py
```

**What happens now** (in order):

1. A lot of text scrolls by — ROS is starting Gazebo, the robot controllers,
   the motion planner (MoveIt 2) and the three DrinkBot systems. Normal.
2. After roughly 30–60 seconds a **Gazebo window** opens: you will see the
   white six-axis robot arm standing at a **drink station** with ingredient
   jars, an empty **cup slot** on one side, a **dispensing bay** with a
   scale, and a **serving tray** on the other side.
3. An **RViz window** opens as well (that is the motion-planning panel — you
   can simply watch it or close it; closing it does not stop the robot).
4. The launch command keeps printing logs — leave this terminal open the
   whole time. This terminal is now "busy" running the simulation.

> First launch is slow, and the robot may sit still for a few seconds while
> all controllers finish starting. When the log goes quiet, DrinkBot is ready.

**Useful launch switches:**

| Command | What it does |
| --- | --- |
| `ros2 launch drinkbot_bringup sim.launch.py` | normal launch (Gazebo window + RViz) |
| `ros2 launch drinkbot_bringup sim.launch.py gui:=false` | no Gazebo window (for weak PCs / servers) — everything still runs, watch it via the status topics in Step 6 |
| `ros2 launch drinkbot_bringup sim.launch.py rviz:=false` | skip the RViz window |
| `ros2 launch drinkbot_bringup sim.launch.py demo_order:=true` | auto-orders a Classic Milk Tea ~18 s after launch |

**Optional demo mode:** there is also a dedicated launcher that starts the
simulation and places a demo order for you:

```bash
ros2 launch drinkbot_bringup demo_order.launch.py
# or choose the recipe and size yourself:
ros2 launch drinkbot_bringup demo_order.launch.py recipe:=citrus_cooler size_scale:=0.5
```

---

## Step 6 — Order your first drink

Open a **second terminal** (Ctrl + Alt + T — the first one is busy running the
simulation) and load the project in it:

```bash
cd ~/DrinkBot/drinkbot_ws
source install/setup.bash
```

Now place the order:

```bash
ros2 service call /menuos/create_order drinkbot_msgs/srv/CreateOrder "{recipe_id: classic_milk_tea, size_scale: 1.0}"
```

If you copy-paste, copy the **entire line** including the `"{...}"` part —
the quotes and braces matter. A successful reply ends with:

```
accepted=True, order_id='ORD-000001', message='order accepted'
```

**Now watch the show.** Switch to the Gazebo window and watch the arm:

1. A cup **appears** in the cup slot (CUP_SPAWN).
2. The arm **picks the cup** and carries it to the dispensing bay (PICK_CUP,
   MOVE_TO_BAY, PLACE_CUP).
3. The arm parks and **watches while the drink machine pours** each
   ingredient onto the scale — tea, then milk, then syrup for a milk tea
   (DISPENSE). Numbers on the status topic show the grams climbing.
4. The arm **retrieves the cup** and serves it on the **serving tray**
   (PICK_FROM_BAY, MOVE_TO_SERVE, PLACE_SERVE).
5. The arm **returns home** (RETURN_HOME) — order complete, about 1–3 minutes.

**Watch the live status** in the second terminal while the robot works:

```bash
ros2 topic echo /menuos/order_status
```

You will see the status flow: `status: QUEUED` → `IN_PROGRESS` with a
`stage:` name and rising `progress:` from 0.05 to 1.0 → finally
`status: SUCCEEDED`. Other interesting live views:

```bash
ros2 topic echo /arm_status       # what the arm is doing right now
ros2 topic echo /ds/status        # jar levels, pump states, faults
ros2 topic echo /station/bay_cup  # the bay cup handoff signal
```

> Careful when typing topic names: `/menuos/order_status~` (with a trailing
> tilde) is a typo and will throw an `invalid topic name` error. There is no
> `~` at the end — many people type it by accident when pressing keys fast.

---

## Step 7 — Explore everything else

### The full menu (three recipes)

| Recipe ID | Drink | Ingredients (regular size) |
| --- | --- | --- |
| `classic_milk_tea` | Classic Milk Tea | tea_base 120 g, milk 60 g, syrup 20 g |
| `berry_smoothie` | Berry Smoothie | fruit_mix 80 g, milk 100 g, syrup 15 g, water 40 g |
| `citrus_cooler` | Citrus Cooler | water 150 g, syrup 25 g, topping 10 g |

`size_scale` multiplies every quantity: `0.5` = small, `1.0` = regular,
`1.5` = large, up to `2.0` maximum. One order at a time; the arm serves each
finished drink into a free slot on the tray (two slots).

```bash
ros2 service call /menuos/create_order drinkbot_msgs/srv/CreateOrder "{recipe_id: berry_smoothie, size_scale: 1.5}"
ros2 service call /menuos/create_order drinkbot_msgs/srv/CreateOrder "{recipe_id: citrus_cooler, size_scale: 0.5}"
```

### Send a custom drink straight to the arm (advanced, no MenuOS)

Skip the menu and define the drink yourself, ingredient by ingredient:

```bash
ros2 action send_goal /robot/process_order drinkbot_msgs/action/ProcessOrder \
  "{order_id: 'ORD-TEST1', recipe_id: 'manual', size_scale: 1.0, steps: ['water:150.0', 'syrup:25.0']}" \
  --feedback
```

The `--feedback` flag streams the stage name and progress live in your
terminal — great for learning what the robot does and when.

### Check a jar's fill level

```bash
ros2 service call /ds/verify_jar drinkbot_msgs/srv/VerifyJar "{ingredient_id: tea_base}"
```

The reply tells you whether the jar is present, its fill level in grams, and
its capacity.

### Emergency stop

```bash
ros2 service call /safety/stop drinkbot_msgs/srv/SetSafetyStop "{active: true, reason: 'operator'}"
```

The arm freezes and the dispenser shuts its pumps and valves. Release with
`active: false` — the arm first returns home, then normal operation resumes.

---

## Shutting down and restarting

- Click the terminal that runs the launch command and press **Ctrl + C**.
  Everything shuts down (some red exit messages are normal).
- Gazebo Classic sometimes leaves a background process behind. If a new
  launch hangs, run:

  ```bash
  killall -9 gzserver gzclient 2>/dev/null; true
  ```

- **Restarting resets everything**: the serving tray empties, the fault
  latches clear, and the order counter starts again at `ORD-000001`. That is
  expected behaviour, not a bug.

---

## Troubleshooting — every error explained

| Symptom | Meaning | Fix |
| --- | --- | --- |
| `ros2: command not found` | ROS 2 is not loaded in this terminal | `source /opt/ros/humble/setup.bash` (Step 2 Block 2.6 makes this automatic) |
| `Package 'drinkbot_bringup' not found` | You forgot to load the project, or you are in the wrong folder | `cd ~/DrinkBot/drinkbot_ws && source install/setup.bash` |
| `colcon: command not found` | Build tool missing | `sudo apt install python3-colcon-common-extensions` |
| Build shows red `Failed` | Something is off in the workspace | Run `python3 tools/check_workspace.py` inside `drinkbot_ws`, then rebuild. Make sure you have 20+ GB free disk |
| Gazebo window is black or ultra-slow (VM) | 3D acceleration disabled | VirtualBox: Settings → Display → tick *Enable 3D Acceleration*, restart the VM. Or run without a window: `gui:=false` |
| Order fails with `joint goal failed: error_code=-2` | The motion planner (OMPL is a *sampling* planner) randomly picked a path it later rejected. Rare and transient | Just **send the same order again**. The arm system already auto-retries these internally (up to 3 attempts) |
| `error_code=99999` | MoveIt could not find any valid plan for a move | Same as above — resend the order |
| `error_code=-4` | A trajectory the controller was executing failed | Same as above — resend the order |
| `serving tray is full ... E_SERVE_FULL` | Both tray slots hold finished drinks | **Restart the simulation** (Ctrl + C, launch again) to reset the tray |
| `E_BAY_BLOCKED` | A cup is stuck in the dispensing bay (e.g. after an aborted order) | Remove the cup in Gazebo (right-click it → Delete) or restart the sim, then call `ros2 service call /robot/clear_bay drinkbot_msgs/srv/ClearBay "{}"` |
| `E_ARM_BUSY` | You sent a second order while one is running | One order at a time — wait for the current one to finish |
| `E_JAR_MISSING` / `E_JAR_LOW` | A jar is not seated or nearly empty | Check with `/ds/verify_jar`; restart the sim to refill jars |
| Dispensed grams differ by ~1 g between runs | Simulated scale noise and pump dosing quantum | Normal — not a bug |
| Order numbers restart at `ORD-000001` after relaunch | Counter lives in the sim | Normal |
| `invalid topic name` when echoing a status | Typo — usually a trailing `~` | Type the topic exactly: `/menuos/order_status` |
| gzserver refuses to die after Ctrl + C | Known Gazebo Classic behaviour | `killall -9 gzserver gzclient` |
| RViz quits with code -11 at shutdown | Known MoveIt shutdown quirk, happens *after* you press Ctrl + C | Ignore — harmless |

---

## How DrinkBot works under the hood

### The eight ROS 2 packages

| Package | Role |
| --- | --- |
| `drinkbot_msgs` | The shared contract: 5 messages, 8 services, 2 actions used by all three systems |
| `drinkbot_description` | The robot body: a self-contained 6-axis arm + parallel gripper model (URDF/xacro, no downloads needed) |
| `drinkbot_moveit_config` | Motion-planning configuration (MoveIt 2: OMPL, kinematics, RViz panel) |
| `drinkbot_arm` | The barista brain: order state machine, motion executor, gripper, safety logic |
| `drinkbot_ds` | The drink machine brain: authorization tokens, anti-duplicate ledger, jar checks, metered pouring, fault latching |
| `drinkbot_menuos` | The cashier brain: order intake, recipe database, queue, live status feed |
| `drinkbot_bringup` | The launch glue: Gazebo world, controllers, station and recipe configs, one-command startup |
| `drinkbot_gazebo_grasp` | A Gazebo plugin that makes the gripper **physically** hold the cup in the simulation |

### The order pipeline, stage by stage

Every order walks the same 9-stage pipeline. The `progress` number is what
you see streaming on `/menuos/order_status`:

| Stage | What happens | Progress |
| --- | --- | --- |
| CUP_SPAWN | An empty cup appears in the cup slot | 0.05 |
| PICK_CUP | The arm descends, grips the cup, lifts it | 0.16 |
| MOVE_TO_BAY | The arm carries the cup to the dispensing bay | 0.28 |
| PLACE_CUP | The arm places the cup on the bay scale | 0.36 |
| DISPENSE | Each ingredient pours until its target grams; progress rises 0.36 → 0.85 | 0.36–0.85 |
| PICK_FROM_BAY | The arm retrieves the full cup | 0.90 |
| MOVE_TO_SERVE | The arm carries the drink to the serving tray | 0.95 |
| PLACE_SERVE | The drink is placed in a free tray slot | 0.98 |
| RETURN_HOME → DONE | The arm goes home; the order reports SUCCEEDED | 1.00 |

### Safety design, briefly

Dispensing is **authorized per step**: the arm must request a single-use
token from the DS before every pour, the DS refuses duplicates via its
completion ledger, a safety stop kills motion and pouring instantly, and the
whole DS wire protocol is documented so the simulated drink machine can one
day be replaced by real firmware (see `drinkbot_ws/docs/DS_PROTOCOL.md`).

---

## Repository map — what every file is

```
DrinkBot/
├── README.md                 ← you are here: the complete beginner guide
├── LICENSE                   ← MIT — free to use, modify, share
├── docs/
│   ├── drinkbot_demo.webm               ← the demo video
│   ├── DrinkBot_Deployment_Operation_Guide.pdf ← full operator manual (22 pages of commands, fault tables, recovery procedures)
│   └── README.md                        ← what is inside docs/
└── drinkbot_ws/
    ├── README.md             ← the technical (developer-level) guide
    ├── src/                  ← the eight packages (see table above)
    ├── docs/
    │   ├── ARCHITECTURE.md   ← system design and requirement traceability
    │   ├── INTERFACES.md     ← every topic, service, action documented
    │   ├── SEQUENCES.md      ← order lifecycle and fault-recovery diagrams
    │   └── DS_PROTOCOL.md    ← the JSON wire protocol for real hardware
    └── tools/check_workspace.py ← zero-dependency self-check script
```

---

## FAQ

**Can this damage my computer?**
No. It is a simulation — everything happens inside Gazebo, in software.

**Do I need to know programming?**
Not to run it. Every command you need is in this guide, ready to copy-paste.
You need Python only if you later want to modify the robot's behaviour.

**Do I need internet?**
Only during setup (Steps 2–4). The simulation itself runs fully offline.

**Can I run it directly on Windows or macOS?**
Not directly — it needs Ubuntu 22.04. The virtual machine in Step 1 solves
this in under an hour, for free, and cannot touch your real system.

**The robot sometimes fails an order. Is it broken?**
No. The motion planner is *sampling-based* — it "guesses" paths, and
occasionally a guessed path gets rejected for safety. It is the same physics
behaviour real robots show. Resend the order; it also auto-retries internally.

**Can I change the recipes?**
Yes! Open `drinkbot_ws/src/drinkbot_bringup/config/recipes.yaml` with any text
editor, add or edit a recipe (each step is `"ingredient_id:grams"`), then
rebuild with `colcon build --symlink-install` and relaunch. The ingredient
IDs must match the jars in `ds_params.yaml` in the same folder.

**Where do I go after this guide?**
Read `docs/DrinkBot_Deployment_Operation_Guide.pdf` (the full operator
manual), then the developer docs under `drinkbot_ws/docs/`. That takes you
from "user" to "robotics developer".

---

## Known limitations

- Simulation only — the DS protocol is hardware-ready, but no real pump
  firmware exists yet.
- Two tray slots; a third drink needs a restart (by design — the operator
  must clear the tray, which is how a real kiosk would work).
- One order at a time (the arm has one gripper).
- Jar levels and order counters reset on relaunch (the world is not saved).
- Intermittent planning retries (see troubleshooting) can occasionally make
  an order fail — resend it.

## Roadmap

- [ ] Bridge the DS protocol to real peristaltic-pump firmware
- [ ] More recipes and a customer-facing web menu
- [ ] Arm acceleration tuning for shorter order times
- [ ] Multi-arm station (two baristas, one queue)

## Contributing, starring and license

Issues and pull requests are very welcome — whether it is a typo fix, a new
recipe, or a new package. If this project helped you learn ROS 2, a star is
the best "thank you": it helps other beginners find it.

Licensed under the **MIT License** — use it, modify it, teach with it.

<div align="center">

**If this guide got a robot barista running on your machine, please give the repo a star — it genuinely helps.**

</div>
