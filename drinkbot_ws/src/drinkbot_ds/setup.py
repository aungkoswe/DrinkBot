from setuptools import setup

package_name = "drinkbot_ds"

setup(
    name=package_name,
    version="0.1.0",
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
        "Dispensing System (DS) controller: virtual hardware, authorization, "
        "duplicate-dispense prevention, fault handling."
    ),
    license="Apache-2.0",
    entry_points={
        "console_scripts": [
            "ds_controller = drinkbot_ds.ds_controller:main",
        ],
    },
)
