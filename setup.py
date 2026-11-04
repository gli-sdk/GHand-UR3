from setuptools import setup
import os

dir_path = os.path.abspath(os.path.dirname(__file__))


def fetch_version():
    with open(os.path.join(dir_path, 'src', 'ur3_ghand', 'hand', 'version.py')) as f:
        ns = {}
        exec(f.read(), ns)
        return ns


ver = fetch_version()['__version__']

# Package version follows the retained Python hand package, not C++ SDK 3.1.0.
# Lite1 examples/bridge/config remain repository resources, outside this wheel.
# Read all configuration from setup.cfg
setup(version=ver)
