from setuptools import setup

package_name = "drinkbot_arm"

setup(
    name=package_name,
    version="16.0.0",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="DrinkBot Team",
    maintainer_email="dev@drinkbot.local",
    description=(
        "Robotic Arm System: motion execution (MoveIt 2), gripper control, "
        "order state machine, DS coordination, safety handling."
    ),
    license="Apache-2.0",
    entry_points={
        "console_scripts": [
            "arm_system = drinkbot_arm.arm_system:main",
        ],
    },
)
