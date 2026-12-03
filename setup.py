import os
from glob import glob
from setuptools import setup

pkg = "asv_arena"
setup(
    name=pkg, version="0.1.0", packages=[pkg],
    data_files=[
        ("share/ament_index/resource_index/packages", [f"resource/{pkg}"]),
        (f"share/{pkg}", ["package.xml"]),
        (f"share/{pkg}/launch", glob("launch/*.py")),
        (f"share/{pkg}/worlds", glob("worlds/*.sdf")),
        (f"share/{pkg}/rviz", glob("rviz/*.rviz")),
    ],
    install_requires=["setuptools"], zip_safe=True,
    entry_points={"console_scripts": [
        "mission = asv_arena.mission:main",
        "generate_world = asv_arena.world_gen:main",
    ]},
)
