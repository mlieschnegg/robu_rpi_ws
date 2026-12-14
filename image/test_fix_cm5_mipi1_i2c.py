"""Exercise the DTB fix on temporary trees; never modify boot files or sudoers."""

import os
from pathlib import Path
import shlex
import shutil
import subprocess
import tempfile
import unittest


SCRIPT = Path(__file__).with_name('fix_cm5_mipi1_i2c.sh')
WRONG = '/axi/pcie@120000/rp1/i2c@88000'
CORRECT = '/axi/pcie@120000/rp1/i2c@70000'


@unittest.skipUnless(all(shutil.which(tool) for tool in ('dtc', 'fdtget', 'fdtput')),
                     'device-tree-compiler required for DTB integration checks')
class CM5FixChecks(unittest.TestCase):
    def setUp(self):
        self.temporary = tempfile.TemporaryDirectory()
        self.addCleanup(self.temporary.cleanup)
        self.root = Path(self.temporary.name)
        self.dtb = self.root / 'cm5.dtb'
        self.installed = self.root / 'system' / 'sbin' / 'robu-fix-cm5-mipi1-i2c'
        self.hook = self.root / 'system' / 'apt.conf.d' / '99-robu-cm5-mipi1-i2c-fix'
        self.log = self.root / 'privileged-commands'
        self.make_dtb()

    def make_dtb(self, symbol=WRONG, reference=CORRECT, with_target=True):
        dts = self.root / 'cm5.dts'
        cam1 = 'i2c@70000 { status = "disabled"; };' if with_target else ''
        dts.write_text(f'''/dts-v1/;
/ {{
    model = "Raspberry Pi Compute Module 5 Lite";
    __symbols__ {{
        i2c_csi_dsi = "{symbol}";
        i2c_csi_dsi0 = "{WRONG}";
        i2c_csi_dsi1 = "{reference}";
    }};
    axi {{
        pcie@120000 {{
            preserve-pcie-setting = <0x12345678>;
            rp1 {{
                i2c@88000 {{ status = "okay"; }};
                {cam1}
            }};
        }};
    }};
}};
''')
        subprocess.run(['dtc', '-q', '-I', 'dts', '-O', 'dtb', '-o', str(self.dtb), str(dts)],
                       check=True, capture_output=True)
        self.dtb.chmod(0o640)

    def run_fix(self, *args, script=SCRIPT, target=None, model='Raspberry Pi Compute Module 5 Lite',
                extra=''):
        body = f'''
            source {shlex.quote(str(script))}
            set -Eeuo pipefail
            trap cleanup EXIT
            DTB_PATH={shlex.quote(str(target or self.dtb))}
            INSTALLED_SCRIPT={shlex.quote(str(self.installed))}
            APT_HOOK_PATH={shlex.quote(str(self.hook))}
            read_model() {{ printf '%s\\n' {shlex.quote(model)}; }}
            prepare_sudo() {{ SUDO=(sudo); }}
            sudo() {{
                printf 'sudo' >> "$TEST_LOG"
                printf ' <%s>' "$@" >> "$TEST_LOG"
                printf '\\n' >> "$TEST_LOG"
                if [[ "$1" == fdtput && "${{TEST_FAIL_WRITE:-}}" == yes ]]; then return 9; fi
                if [[ "$1" == install ]]; then
                    shift
                    local -a options=()
                    while (( $# )); do
                        case "$1" in
                            -o|-g) shift 2 ;;
                            *) options+=("$1"); shift ;;
                        esac
                    done
                    # Preserve the requested modes, but do not require root in tests.
                    command install "${{options[@]}}"
                else
                    command "$@"
                fi
            }}
            {extra}
            main {shlex.join(args)}
        '''
        return subprocess.run(['bash', '-c', body], text=True, capture_output=True,
                              env=dict(os.environ, TEST_LOG=str(self.log), TMPDIR=str(self.root)))

    def get_symbol(self, name='i2c_csi_dsi'):
        return subprocess.check_output(
            ['fdtget', '-t', 's', str(self.dtb), '/__symbols__', name], text=True).strip()

    def decompile(self):
        return subprocess.check_output(
            ['dtc', '-q', '-s', '-I', 'dtb', '-O', 'dts', str(self.dtb)], text=True)

    def test_only_wrong_symbol_changes_and_original_metadata_is_preserved(self):
        original = self.dtb.read_bytes()
        original_dts = self.decompile()
        metadata = self.dtb.stat()
        result = self.run_fix('--apply-only')
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertEqual(self.get_symbol(), CORRECT)
        self.assertEqual(self.get_symbol('i2c_csi_dsi0'), WRONG)
        self.assertEqual(self.decompile(), original_dts.replace(
            f'i2c_csi_dsi = "{WRONG}";', f'i2c_csi_dsi = "{CORRECT}";'))
        backups = list(self.root.glob('cm5.dtb.before-mipi1-fix.*'))
        self.assertEqual(len(backups), 1)
        self.assertEqual(backups[0].read_bytes(), original)
        self.assertEqual(self.dtb.stat().st_mode, metadata.st_mode)
        self.assertEqual(self.dtb.stat().st_uid, metadata.st_uid)
        self.assertEqual(self.dtb.stat().st_gid, metadata.st_gid)
        self.assertFalse(self.installed.exists())
        self.assertFalse(list(self.root.glob('*.mipi1-fix.*')))
        self.assertIn('sudo <fdtput>', self.log.read_text())

    def test_already_fixed_tree_is_unchanged(self):
        self.make_dtb(symbol=CORRECT)
        original = self.dtb.read_bytes()
        modified = self.dtb.stat().st_mtime_ns
        result = self.run_fix('--apply-only')
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertEqual(self.dtb.read_bytes(), original)
        self.assertEqual(self.dtb.stat().st_mtime_ns, modified)
        self.assertFalse(list(self.root.glob('*.before-mipi1-fix.*')))
        self.assertNotIn('<fdtput>', self.log.read_text())

    def test_unknown_tree_is_not_modified(self):
        for options in ({'symbol': '/unknown/bus'}, {'reference': WRONG}, {'with_target': False}):
            with self.subTest(options=options):
                self.make_dtb(**options)
                original = self.dtb.read_bytes()
                result = self.run_fix('--apply-only')
                self.assertNotEqual(result.returncode, 0)
                self.assertEqual(self.dtb.read_bytes(), original)
                self.assertFalse(list(self.root.glob('*.before-mipi1-fix.*')))

    def test_symlink_to_packaged_tree_survives(self):
        alias = self.root / 'boot-firmware.dtb'
        alias.symlink_to(self.dtb)
        result = self.run_fix('--apply-only', target=alias)
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertTrue(alias.is_symlink())
        self.assertEqual(self.get_symbol(), CORRECT)
        backup = next(self.root.glob('*.before-mipi1-fix.*'))
        self.assertFalse(backup.is_symlink())

    def test_root_owned_hook_copy_reapplies_fix_after_simulated_update(self):
        original = self.dtb.read_bytes()
        result = self.run_fix()
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertEqual(self.installed.read_bytes(), SCRIPT.read_bytes())
        self.assertEqual(self.installed.stat().st_mode & 0o777, 0o755)
        self.assertEqual(self.hook.stat().st_mode & 0o777, 0o644)
        self.assertIn(f'DPkg::Post-Invoke {{ "{self.installed} --apply-only"; }};',
                      self.hook.read_text())
        self.assertIn('<install> <-o> <root> <-g> <root> <-m> <0755>', self.log.read_text())
        self.assertIn('<install> <-o> <root> <-g> <root> <-m> <0644>', self.log.read_text())
        if shutil.which('apt-config'):
            parsed = subprocess.run(['apt-config', '-c', str(self.hook), 'dump'],
                                    text=True, capture_output=True)
            self.assertEqual(parsed.returncode, 0, parsed.stderr)
            self.assertIn(f'{self.installed} --apply-only', parsed.stdout)
        # A package update replaces the DTB; run the independent hook copy afterwards.
        self.dtb.write_bytes(original)
        result = self.run_fix('--apply-only', script=self.installed)
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertEqual(self.get_symbol(), CORRECT)
        self.assertEqual(len(list(self.root.glob('*.before-mipi1-fix.*'))), 2)

    def test_failed_write_preserves_original_and_removes_staging_file(self):
        original = self.dtb.read_bytes()
        result = self.run_fix(extra='TEST_FAIL_WRITE=yes')
        self.assertNotEqual(result.returncode, 0)
        self.assertEqual(self.dtb.read_bytes(), original)
        self.assertFalse(list(self.root.glob('*.mipi1-fix.*')))
        self.assertFalse(self.hook.exists())

    def test_other_pi_models_are_skipped_before_privileged_operations(self):
        original = self.dtb.read_bytes()
        result = self.run_fix(model='Raspberry Pi 5 Model B')
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertFalse(self.log.exists())
        self.assertEqual(self.dtb.read_bytes(), original)

    def test_hook_does_not_install_missing_dependencies(self):
        result = self.run_fix('--apply-only', extra='''
            command() {
                if [[ "$1" == -v && "$2" == fdtget ]]; then return 1; fi
                builtin command "$@"
            }
        ''')
        self.assertNotEqual(result.returncode, 0)
        self.assertIn('fdtget/fdtput fehlen', result.stderr)
        self.assertFalse(self.log.exists())


if __name__ == '__main__':
    unittest.main()
