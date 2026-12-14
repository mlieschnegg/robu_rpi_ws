"""Check audio boot configuration on temporary files without root or audio playback."""

from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

from setup_i2s_audio import configure_audio, render_audio_config


class AudioConfigurationTests(unittest.TestCase):
    def setUp(self):
        directory = tempfile.TemporaryDirectory()
        self.addCleanup(directory.cleanup)
        self.root = Path(directory.name)
        self.config = self.root / 'config.txt'
        self.overlays = self.root / 'overlays'
        self.overlays.mkdir()
        (self.overlays / 'hifiberry-dac.dtbo').write_bytes(b'test overlay marker')
        self.original = ('[all]\narm_64bit=1\ndtparam=audio=on\n'
                         'dtparam=i2c_arm=on\ndtoverlay=vc4-kms-v3d\n'
                         '[cm5]\ndtoverlay=uart2-pi5\ndtparam=pciex1_gen=3\n')
        self.config.write_text(self.original)
        self.config.chmod(0o640)

    def test_audio_settings_apply_globally_without_changing_other_interfaces(self):
        updated = render_audio_config(self.original)
        for line in ('arm_64bit=1', 'dtparam=i2c_arm=on', 'dtoverlay=vc4-kms-v3d',
                     '[cm5]', 'dtoverlay=uart2-pi5', 'dtparam=pciex1_gen=3'):
            self.assertIn(line, updated.splitlines())
        self.assertNotIn('dtparam=audio=on', updated)
        self.assertLess(updated.index('dtparam=audio=off'), updated.index('dtoverlay='))
        self.assertIn('[all]\ndtoverlay=hifiberry-dac', updated)
        self.assertEqual(render_audio_config(updated), updated)

    def test_existing_overlay_and_combined_base_parameters_are_normalized(self):
        original = self.original.replace('dtparam=audio=on', 'dtparam=audio=on,i2c_arm=on')
        original += 'dtoverlay=hifiberry-dac # old conditional setting\n'
        updated = render_audio_config(original)
        self.assertEqual(updated.count('dtoverlay=hifiberry-dac'), 1)
        self.assertIn('dtparam=i2c_arm=on', updated)
        self.assertNotIn('audio=on', updated)

    def test_update_preserves_original_backup_metadata_and_symlink(self):
        metadata = self.config.stat()
        alias = self.root / 'boot-config-link.txt'
        alias.symlink_to(self.config)
        backup = configure_audio(alias, self.overlays)
        self.assertEqual(backup.read_text(), self.original)
        self.assertTrue(alias.is_symlink())
        self.assertFalse(backup.is_symlink())
        for file in (self.config, backup):
            self.assertEqual(file.stat().st_mode, metadata.st_mode)
            self.assertEqual(file.stat().st_uid, metadata.st_uid)
            self.assertEqual(file.stat().st_gid, metadata.st_gid)
        modified = self.config.stat().st_mtime_ns
        self.assertIsNone(configure_audio(alias, self.overlays))
        self.assertEqual(self.config.stat().st_mtime_ns, modified)
        self.assertEqual(len(list(self.root.glob('*.before-i2s-*'))), 1)

    def test_missing_overlay_or_conflicting_audio_never_changes_boot_file(self):
        (self.overlays / 'hifiberry-dac.dtbo').unlink()
        with self.assertRaises(FileNotFoundError):
            configure_audio(self.config, self.overlays)
        self.assertEqual(self.config.read_text(), self.original)
        (self.overlays / 'hifiberry-dac.dtbo').touch()
        for overlay in ('max98357a', 'hifiberry-dacplus'):
            original = self.original + f'dtoverlay={overlay}\n'
            self.config.write_text(original)
            with self.assertRaises(ValueError):
                configure_audio(self.config, self.overlays)
            self.assertEqual(self.config.read_text(), original)
        self.assertFalse(list(self.root.glob('*.before-i2s-*')))

    def test_failed_publication_keeps_original_and_cleans_temporary_file(self):
        with patch('setup_i2s_audio.os.replace', side_effect=OSError('simulated failure')):
            with self.assertRaises(OSError):
                configure_audio(self.config, self.overlays)
        self.assertEqual(self.config.read_text(), self.original)
        self.assertFalse(list(self.root.glob('config.txt.i2s-*')))
        backup = next(self.root.glob('*.before-i2s-*'))
        self.assertEqual(backup.read_text(), self.original)

    def test_repository_configuration_enables_one_global_dac(self):
        config = Path(__file__).resolve().parents[1] / 'config' / 'config.txt'
        contents = config.read_text()
        for model in ('pi4', 'cm4', 'cm5'):
            with self.subTest(model=model):
                section = 'all'
                active = []
                for line in contents.splitlines():
                    line = line.split('#', 1)[0].strip()
                    if line.startswith('[') and line.endswith(']'):
                        section = line[1:-1]
                    elif section in ('all', model):
                        active.append(line)
                self.assertEqual(active.count('dtoverlay=hifiberry-dac'), 1)
                self.assertIn('dtparam=audio=off', active)
                self.assertNotIn('dtparam=audio=on', active)


if __name__ == '__main__':
    unittest.main()
