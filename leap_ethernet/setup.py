from setuptools import setup
from catkin_pkg.python_setup import generate_distutils_setup

d = generate_distutils_setup(
    py_modules=['client', 'relative_wrist_servo'],
    package_dir={'': 'src'}
)

setup(**d)
