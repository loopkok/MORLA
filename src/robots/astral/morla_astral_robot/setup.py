from glob import glob
from pathlib import Path
from setuptools import setup

package_name = "morla_astral_robot"
setup(
    name=package_name,
    version="0.1.0",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", [f"resource/{package_name}"]),
        (f"share/{package_name}", ["package.xml"]),
        ("share/ament_index/resource_index/morla_components", [f"resource/morla_components_index/{package_name}"]),
        *[(f"share/{package_name}/{path.rsplit('/', 1)[0]}", [path]) for path in glob("config/**/*", recursive=True) if Path(path).is_file()],
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="MORLA maintainers",
    maintainer_email="robot@localhost",
    description="Astral robot component and profile package",
    license="Apache-2.0",
    entry_points={"console_scripts": []},
)
