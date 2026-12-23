from glob import glob

from setuptools import setup


package_name = "geozigzag_gazebo"
share_dir = f"share/{package_name}"

setup(
    name=package_name,
    version="0.1.0",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", [f"resource/{package_name}"]),
        (share_dir, ["package.xml"]),
        (f"{share_dir}/launch", glob("launch/*.launch.py")),
        (f"{share_dir}/config/scenarios", glob("config/scenarios/*.yaml")),
        (f"{share_dir}/config/mappings", glob("config/mappings/*.yaml")),
        (f"{share_dir}/config/observations", glob("config/observations/*.yaml")),
        (f"{share_dir}/config/nav2", glob("config/nav2/*.yaml")),
    ],
    scripts=["scripts/in_sim_domain.sh"],
    install_requires=["setuptools"],
    tests_require=["pytest"],
    zip_safe=False,
    maintainer="Luis Prieto López",
    maintainer_email="lpriel00@estudiantes.unileon.es",
    description="GeoZigZag field scenarios and Wildboar simulation in Gazebo Classic.",
    license="NOASSERTION",
    entry_points={
        "console_scripts": [
            "depth_noise = geozigzag_gazebo.description_overlay:depth_noise_main",
            "observation_runner = geozigzag_gazebo.observation_runner:main",
        ],
    },
)
