from setuptools import find_packages, setup

package = "spark_navigation_sim"

setup(
    name=package,
    version="0.1.0",
    packages=find_packages(),
    data_files=[
        ("share/ament_index/resource_index/packages", [f"resource/{package}"]),
        (f"share/{package}", ["package.xml"]),
        (f"share/{package}/launch", ["launch/executor_only.launch.py"]),
    ],
    install_requires=["setuptools", "rich"],
    maintainer="JorgeDFR",
    maintainer_email="JorgeDFR@users.noreply.github.com",
    description="Deterministic headless navigation experiments",
    license="Apache-2.0",
    entry_points={"console_scripts": [
        "executor = spark_navigation_sim.ros.executor_node:main",
        "scenario_runner = spark_navigation_sim.ros.scenario_runner:main",
        "sim_files = spark_navigation_sim.io.cli:main",
    ]},
)
