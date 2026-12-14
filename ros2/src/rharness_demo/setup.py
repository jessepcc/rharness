from setuptools import setup

setup(
    name="rharness_demo",
    version="0.1.0",
    license="Apache-2.0",
    packages=["rharness_demo"],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/rharness_demo"]),
        ("share/rharness_demo", ["package.xml"]),
        ("share/rharness_demo/launch", ["launch/demo.launch.py"]),
    ],
    install_requires=["setuptools"],
    entry_points={"console_scripts": ["virtual_scene = rharness_demo.node:main"]},
)
