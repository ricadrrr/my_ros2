from setuptools import find_packages, setup

package_name = "py_pkg"

setup(
    name=package_name,
    version="0.0.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="rica",
    maintainer_email="rica@todo.todo",
    description="TODO: Package description",
    license="TODO: License declaration",
    extras_require={
        "test": [
            "pytest",
        ],
    },
    entry_points={
        "console_scripts": [
            "py_node=py_pkg.my_first_node:main",
            "pub_test=py_pkg.pub_test:main",
            "sub_test=py_pkg.sub_test:main",
            "add_two_ints_server=py_pkg.add_two_ints_server:main",
            "add_two_ints_client=py_pkg.add_two_ints_client:main",
            "trajectory_test=py_pkg.trajectory_test:main",
            "benben_publisher=py_pkg.benben_publisher:main",
            "safe_joint_test=py_pkg.safe_joint_test:main",
            "benben_safe_joint_test=py_pkg.safe_joint_test:main",
            "goto_named_pose=py_pkg.goto_named_pose:main",
        ],
    },
)
