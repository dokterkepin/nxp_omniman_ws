from glob import glob

from setuptools import find_packages, setup

package_name = "omniman_rl_inference"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/launch", glob("launch/*.py")),
        ("share/" + package_name + "/config", glob("config/*.yaml")),
        ("share/" + package_name + "/models", glob("models/*.npz")),
    ],
    install_requires=["setuptools", "numpy"],
    zip_safe=True,
    maintainer="dokterkepin",
    maintainer_email="btw.sneakythief33@gmail.com",
    description="Runs policies trained with Isaac Lab on the real Omniman arm",
    license="Apache-2.0",
    entry_points={
        "console_scripts": [
            "policy_node = omniman_rl_inference.policy_node:main",
            "aruco_object_node = omniman_rl_inference.aruco_object_node:main",
            "aruco_target_node = omniman_rl_inference.aruco_target_node:main",
            "pick_place_node = omniman_rl_inference.pick_place_node:main",
            "target_joystick_node = omniman_rl_inference.target_joystick_node:main",
        ],
    },
)
