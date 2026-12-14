#!/usr/bin/env python3
"""Protect APT's numerical stack and explicitly selected APT packages from pip."""

import importlib.metadata
import importlib.util
from pathlib import Path
import re
import sys

from packaging.version import InvalidVersion, Version


def constraints(protected=()):
    result = {'numpy<2'}
    canonical = lambda name: re.sub(r'[-_.]+', '-', name).lower()
    protected = {canonical(name) for name in (
        'numpy', 'scipy', 'matplotlib', 'scikit-learn', 'pandas', 'Pillow', 'PyQt5',
        *protected,
    )}
    for distribution in importlib.metadata.distributions(path=['/usr/lib/python3/dist-packages']):
        name = distribution.metadata.get('Name') or ''
        if canonical(name) not in protected or not re.fullmatch(r'[A-Za-z0-9][A-Za-z0-9._-]*', name):
            continue
        try:
            version = str(Version(distribution.version))
        except InvalidVersion:
            continue
        result.add(f'{name}=={version}')
    opencv = importlib.util.find_spec('cv2')
    if opencv and (opencv.origin or '').startswith('/usr/lib/python3/dist-packages/'):
        # APT's cv2 has no opencv-contrib-python metadata. Never install a second cv2 over it.
        for variant in ('opencv-python', 'opencv-contrib-python',
                        'opencv-python-headless', 'opencv-contrib-python-headless'):
            result.add(f'{variant}<0')
    else:
        result.add('opencv-contrib-python<4.12')
    return sorted(result, key=str.lower)


if __name__ == '__main__':
    Path(sys.argv[1]).write_text('\n'.join(constraints(sys.argv[2:])) + '\n')
