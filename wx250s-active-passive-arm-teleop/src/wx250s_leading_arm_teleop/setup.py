from setuptools import find_packages, setup

package_name = 'wx250s_leading_arm_teleop'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='jingjing',
    maintainer_email='jjgongjj@gmail.com',
    description='TODO: Package description',
    license='TODO: License declaration',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'joint_group_publisher = wx250s_leading_arm_teleop.joint_group_publisher:main',
            'joint_calibration = wx250s_leading_arm_teleop.joint_calibration:main',
            'ee_pose_reader = wx250s_leading_arm_teleop.ee_pose_reader:main',
        ],
    },
)
