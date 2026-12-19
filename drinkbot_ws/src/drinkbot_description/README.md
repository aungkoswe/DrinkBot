# drinkbot_description

URDF/Xacro for the DrinkBot six-axis arm + parallel gripper. All geometry
is primitive (cylinders / boxes), so the package builds offline with zero
mesh downloads.

## Robot geometry (z heights above base_link)

| Segment | Height | Notes |
| --- | --- | --- |
| joint1 (pan) | 0.09 | shoulder pan, axis z |
| joint2 (pitch) | 0.26 | link1 length 0.17 |
| joint3 (pitch) | 0.56 | link2 length 0.30 incl. elbow housing |
| joint4 (roll) | 0.83 | link3 length 0.27 incl. wrist housing |
| joint5 (pitch) | 0.93 | link4 length 0.10 |
| joint6 (roll) | 1.02 | link5 length 0.09 |

Nominal reach to `tool0` from the shoulder: ~0.80 m. The root link `world`
is attached to `base_link` with a fixed joint at `mount_z` (default 0.72 m),
the counter-top height used by the Gazebo world (`drinkstation.world`) and
by the MoveIt planning frame.

## Gripper

Two prismatic fingers slide along +/-x. Joint value q is the finger offset
from the closed-side origin. The pad inner face sits at |0.026 + q - 0.008|
from the gripper centre line:

- q_open = 0.0140 -> inner gap 64 mm (cup OD is 60 mm)
- q_closed = 0.0115 -> inner gap 59 mm (0.5 mm press per pad)

The TCP frame `tool0` sits at the wrist-roll origin (between the
fingertips). Fingertips reach 0.06 m below the gripper body so the body
never dips into the cup mouth; at grasp, tool0 = cup_top + 0.005 and the
pads grip the upper 5.5 cm of the cup wall.

## IMPORTANT - keep this xacro YAML-safe

`gazebo_ros2_control` fetches the expanded URDF from `robot_state_publisher`
and passes it to rcl as a single argument:

    --param robot_description:=<the whole multi-line URDF>

rcl then re-parses everything after `:=` **as YAML** (libyaml). The URDF
must therefore parse as one YAML plain scalar:

- never write `word: text` (a colon followed by a space) anywhere in this
  file, including XML comments - libyaml sees a mapping instead of a scalar
  and the rule fails with `Couldn't parse parameter override rule`, which
  aborts the gazebo_ros2_control plugin and the controller_manager never
  starts;
- never write ` #` (a space followed by a hash) - libyaml truncates the
  value there and the URDF arrives cut in half;
- do not add XML comments unless you re-check the two rules above.
  `tools/check_workspace.py` (check 3d) enforces this.

Known-safe content: XML tags, quoted attribute values, `http://...` URLs
(colon followed by a slash, not a space) and the xacro header comment above.
