#!/usr/bin/env python3
"""Check the actual NumPy/OpenCV imports, ABI and selected interpreter."""

import argparse
import importlib.metadata
import sys


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--ml', action='store_true', help='Also check the ML package policy')
    args = parser.parse_args()
    print(f'[ROBU] Python stack: {sys.executable}', flush=True)
    import numpy as np

    print(f'[ROBU] NumPy {np.__version__}: {np.__file__}', flush=True)
    import cv2

    print(f'[ROBU] OpenCV {cv2.__version__}: {cv2.__file__}')
    # An import alone does not prove that the two native extensions interoperate.
    image = np.zeros((2, 2, 3), dtype=np.uint8)
    result = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
    if result.shape != (2, 2) or result.dtype != np.uint8:
        raise RuntimeError('OpenCV/NumPy image conversion failed')
    if args.ml:
        variants = {'opencv-python', 'opencv-contrib-python',
                    'opencv-python-headless', 'opencv-contrib-python-headless'}
        installed = [dist.metadata.get('Name', '').lower()
                     for dist in importlib.metadata.distributions()
                     if (dist.metadata.get('Name') or '').lower() in variants]
        apt_opencv = not installed and cv2.__file__.startswith('/usr/lib/python3/dist-packages/')
        if (not apt_opencv and installed != ['opencv-contrib-python']) or not np.__version__.startswith('1.'):
            raise RuntimeError(f'Incompatible or duplicate ML NumPy/OpenCV stack: {installed}')
    print('[ROBU] NumPy/OpenCV interoperability OK.')


if __name__ == '__main__':
    main()
