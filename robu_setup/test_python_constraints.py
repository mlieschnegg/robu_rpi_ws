"""Check that pip fallbacks retain APT's numerical stack and single cv2 provider."""

from types import SimpleNamespace
import unittest
from unittest.mock import patch

from write_python_constraints import constraints


class ConstraintTests(unittest.TestCase):
    def test_numeric_and_requested_apt_packages_are_protected(self):
        distributions = [
            SimpleNamespace(metadata={'Name': 'numpy'}, version='1.26.4'),
            SimpleNamespace(metadata={'Name': 'matplotlib'}, version='3.6.3'),
            SimpleNamespace(metadata={'Name': 'ipykernel'}, version='6.29.3'),
            SimpleNamespace(metadata={'Name': 'jsonschema'}, version='4.10.3'),
            SimpleNamespace(metadata={'Name': None}, version='0.0.0'),
            SimpleNamespace(metadata={'Name': 'SciPy'}, version='invalid-debian-version'),
        ]
        with patch('write_python_constraints.importlib.metadata.distributions', return_value=distributions), \
             patch('write_python_constraints.importlib.util.find_spec', return_value=SimpleNamespace(
                 origin='/usr/lib/python3/dist-packages/cv2.so')):
            result = constraints(['ipykernel'])
        self.assertIn('numpy==1.26.4', result)
        self.assertIn('numpy<2', result)
        self.assertIn('matplotlib==3.6.3', result)
        self.assertIn('ipykernel==6.29.3', result)
        self.assertIn('opencv-python<0', result)
        self.assertIn('opencv-contrib-python<0', result)
        self.assertFalse(any('jsonschema' in line or 'SciPy' in line for line in result))

    def test_missing_apt_opencv_permits_numpy_1_compatible_fallback(self):
        with patch('write_python_constraints.importlib.metadata.distributions', return_value=[]), \
             patch('write_python_constraints.importlib.util.find_spec', return_value=None):
            result = constraints()
        self.assertIn('opencv-contrib-python<4.12', result)
        self.assertNotIn('opencv-contrib-python<0', result)


if __name__ == '__main__':
    unittest.main()
