#!/usr/bin/env python3
"""Configure MAX98357A I2S audio without replacing other Raspberry Pi boot settings."""

import argparse
import os
from pathlib import Path
import re
import shutil
import stat
import tempfile


BASE_START = '# >>> ROBU I2S base >>>'
BASE_END = '# <<< ROBU I2S base <<<'
DAC_START = '# >>> ROBU MAX98357A >>>'
DAC_END = '# <<< ROBU MAX98357A <<<'


def render_audio_config(original):
    if not original.strip():
        raise ValueError('Empty boot configuration; refusing to replace it')
    lines = []
    end_marker = None
    blocks = {BASE_START: BASE_END, DAC_START: DAC_END}
    for line in original.splitlines():
        stripped = line.strip()
        if stripped in blocks:
            if end_marker is not None:
                raise ValueError('Nested ROBU audio blocks')
            end_marker = blocks[stripped]
            continue
        if stripped in blocks.values():
            if stripped != end_marker:
                raise ValueError('Incomplete ROBU audio block')
            end_marker = None
            continue
        if end_marker is not None:
            continue
        parameter = re.fullmatch(r'(\s*)dtparam\s*=\s*([^#]*)(#.*)?', line)
        if parameter:
            values = [value.strip() for value in parameter[2].split(',')]
            kept = [value for value in values if value.split('=', 1)[0].strip() != 'audio']
            if len(kept) != len(values):
                if kept:
                    lines.append(parameter[1] + 'dtparam=' + ','.join(kept)
                                 + (' ' + parameter[3] if parameter[3] else ''))
                continue
        overlay = re.fullmatch(r'\s*dtoverlay\s*=\s*([^,#\s]+)([^#]*)(?:#.*)?', line)
        if overlay:
            name = overlay[1]
            if name == 'hifiberry-dac':
                if overlay[2].strip():
                    raise ValueError('Existing hifiberry-dac parameters need manual review')
                continue
            if name.startswith(('hifiberry-', 'iqaudio-', 'max98357')):
                raise ValueError(f'Another audio overlay is configured: {name}')
        lines.append(line)
    if end_marker is not None:
        raise ValueError('Incomplete ROBU audio block')
    body = '\n'.join(lines).strip('\n')
    # Base parameters precede overlays; the DAC overlay applies to all Pi/CM models.
    return (f'{BASE_START}\n[all]\ndtparam=audio=off\n{BASE_END}\n\n'
            f'{body}\n\n{DAC_START}\n[all]\ndtoverlay=hifiberry-dac\n{DAC_END}\n')


def preserve_owner(path, metadata):
    current = path.stat()
    if (current.st_uid, current.st_gid) != (metadata.st_uid, metadata.st_gid):
        os.chown(path, metadata.st_uid, metadata.st_gid)


def configure_audio(config, overlay_dir):
    if not (overlay_dir / 'hifiberry-dac.dtbo').is_file():
        raise FileNotFoundError(f'Missing overlay: {overlay_dir / "hifiberry-dac.dtbo"}')
    target = config.resolve(strict=True)
    original = target.read_text()
    updated = render_audio_config(original)
    if updated == original:
        print(f'[ROBU] I2S configuration already current: {config}')
        return None
    metadata = target.stat()
    with tempfile.NamedTemporaryFile(dir=target.parent, prefix=target.name + '.before-i2s-',
                                     delete=False) as handle:
        backup = Path(handle.name)
    shutil.copy2(target, backup)
    preserve_owner(backup, metadata)
    temporary = None
    try:
        with tempfile.NamedTemporaryFile(mode='w', dir=target.parent,
                                         prefix=target.name + '.i2s-', delete=False) as handle:
            temporary = Path(handle.name)
            handle.write(updated)
            handle.flush()
            os.fchmod(handle.fileno(), stat.S_IMODE(metadata.st_mode))
            preserve_owner(temporary, metadata)
            os.fsync(handle.fileno())
        if target.read_text() != original:
            raise RuntimeError('Boot configuration changed concurrently; please retry')
        os.replace(temporary, target)
    finally:
        if temporary is not None:
            temporary.unlink(missing_ok=True)
    print(f'[ROBU] Configured MAX98357A I2S audio. Backup: {backup}')
    return backup


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--config', type=Path, default=Path('/boot/firmware/config.txt'))
    parser.add_argument('--overlay-dir', type=Path, default=Path('/boot/firmware/overlays'))
    args = parser.parse_args()
    try:
        configure_audio(args.config, args.overlay_dir)
    except (OSError, ValueError, RuntimeError) as error:
        parser.exit(1, f'[ROBU] I2S configuration failed: {error}\n')


if __name__ == '__main__':
    main()
