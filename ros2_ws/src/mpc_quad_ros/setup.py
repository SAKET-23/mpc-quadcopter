from setuptools import find_packages, setup

setup(
    name="mpc_quad_ros", version="0.1.0", packages=find_packages(),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/mpc_quad_ros"]),
        ("share/mpc_quad_ros", ["package.xml"]),
        ("share/mpc_quad_ros/launch", ["launch/experiment.launch.py"]),
        ("share/mpc_quad_ros/config", ["config/x500_lpv.yaml", "config/x500_nmpc.yaml", "config/px4_sitl.params"]),
    ],
    install_requires=["setuptools"], zip_safe=True,
    entry_points={"console_scripts": ["lpv_mpc_node = mpc_quad_ros.lpv_mpc_node:main",
                                         "nmpc_node = mpc_quad_ros.nmpc_node:main"]},
)
