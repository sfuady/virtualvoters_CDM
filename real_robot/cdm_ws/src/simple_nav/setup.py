from setuptools import find_packages, setup

package_name = 'simple_nav'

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
    maintainer='tb6',
    maintainer_email='tb6@todo.todo',
    description='TODO: Package description',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
		'simple_nav = simple_nav.simple_nav_node:main',
        'random_walk = simple_nav.random_walk:main',
        'simple_nav_safety = simple_nav.simple_nav_safety:main',
        'e_stop = simple_nav.e_stop:main',
        'return_to_zero = simple_nav.return_to_zero:main',
        ],
    },
)
