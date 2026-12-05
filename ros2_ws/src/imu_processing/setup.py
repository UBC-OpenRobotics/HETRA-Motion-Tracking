from setuptools import setup

package_name = 'imu_processing'

setup(
    name=package_name,
    version='0.0.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', ['launch/wrist_imu.launch.py']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    entry_points={
        'console_scripts': [
            'imu_listener = imu_processing.imu_listener:main',
            'imu_bias_corrector = imu_processing.imu_bias_corrector:main',
        ],
    },
)
