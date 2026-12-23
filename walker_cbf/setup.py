from setuptools import setup

setup(
    name="walker_cbf",
    version="0.1.0",
    packages=["walker_cbf"],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/walker_cbf"]),
        ("share/walker_cbf", ["package.xml"]),
    ],
    install_requires=["setuptools"],
    entry_points={
        # "ros2 run walker_cbf cbf_node" calls main() in cbf_node.py
        "console_scripts": ["cbf_node = walker_cbf.cbf_node:main"],
    },
)
