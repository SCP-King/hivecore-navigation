from glob import glob
from setuptools import setup

package_name = "n01_sim_harness"
setup(
    name=package_name,
    version="0.1.0",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/scenarios", glob("scenarios/*.json")),
    ],
    install_requires=["setuptools", "numpy", "Pillow", "scipy", "matplotlib", "PyYAML"],
    zip_safe=False,
    maintainer="N-01 contributors",
    maintainer_email="noreply@example.invalid",
    description="N-01 isolated real-node simulation harness",
    license="Apache-2.0",
    entry_points={"console_scripts": [
        "sim_world_node = n01_sim_harness.sim_world_node:main",
        "n01_sim_scene_3d = n01_sim_harness.scene_3d_publisher:main",
        "n01_sim_run = n01_sim_harness.sim_runner:main",
        "n01_sim_build_map = n01_sim_harness.map_builder:main",
        "n01_sim_viz = n01_sim_harness.visualizer:main",
        "n01_sim_endurance = n01_sim_harness.endurance_runner:main",
    ]},
)
