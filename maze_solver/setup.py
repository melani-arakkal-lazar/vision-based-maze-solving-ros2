from glob import glob

from setuptools import setup

package_name = "maze_solver"

setup(
    name=package_name,
    version="1.0.0",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/launch", glob("launch/*.py")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="Melani Arakkal Lazar",
    description="Vision-based maze solving with AI path planning for TurtleBot3",
    license="MIT",
    tests_require=["pytest"],
    entry_points={"console_scripts": ["mission_node = maze_solver.mission_node:main"]},
)
