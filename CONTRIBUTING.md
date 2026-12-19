# Contributing to DrinkBot

Thank you for wanting to improve DrinkBot! Contributions of every size are
welcome — from fixing a typo in this guide to adding a whole new package.

## How to contribute

1. **Fork** this repository (button in the top-right of the GitHub page).
2. **Create a branch** for your change:
   `git checkout -b my-improvement`
3. **Make your change.** Some ideas:
   - a new recipe in `drinkbot_ws/src/drinkbot_bringup/config/recipes.yaml`
   - a fix or improvement in the beginner guide (README.md)
   - a code improvement in one of the eight packages
   - better documentation in `drinkbot_ws/docs/`
4. **Test your change**: rebuild with `colcon build --symlink-install`,
   relaunch the simulation, and place at least one order to confirm
   everything still works end to end.
5. **Open a pull request** and describe what you changed and why.

## Ground rules

- Keep the beginner guide copy-pasteable: every command must work on a fresh
  Ubuntu 22.04 + ROS 2 Humble install.
- Keep code Python (ament_python) or C++ (ament_cmake) consistent with the
  existing packages; run `python3 tools/check_workspace.py` before submitting.
- New ingredient IDs must match the jars in `ds_params.yaml`.
- Be kind. This repository exists to help beginners.

## Reporting a problem

Open an issue and include: your Ubuntu version, the exact command you ran,
and the full terminal output (copy the text, do not screenshot it — text is
searchable and easier to read).
