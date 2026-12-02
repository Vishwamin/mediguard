from setuptools import setup

name = "mediguard_knowledge"
setup(
    name=name,
    version="0.1.0",
    packages=[name],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + name]),
        ("share/" + name, ["package.xml"]),
        ("share/" + name + "/data", ["data/catalog.json"]),
    ],
    install_requires=["setuptools"],
    entry_points={"console_scripts": [
        "verify_service = mediguard_knowledge.service_node:main",
        "seed_graph = mediguard_knowledge.graph:seed_main",
    ]},
)
