"""Test setup failures with fake installers; never run apt, sudo or real pip."""

from pathlib import Path
import shlex
import subprocess
import tempfile
import unittest


SETUP_DIR = Path(__file__).resolve().parent


class InstallationTests(unittest.TestCase):
    def setUp(self):
        self.directory = tempfile.TemporaryDirectory()
        self.addCleanup(self.directory.cleanup)
        self.root = Path(self.directory.name)

    def shell(self, body):
        return subprocess.run(['bash', '-c', body], text=True, capture_output=True, check=False)

    def source(self, filename='setup_common.sh'):
        body = f'source {shlex.quote(str(SETUP_DIR / filename))}\n'
        if filename == 'microros_setup.sh':
            body += 'apt_candidate_version() { return 1; }\n'
        return body

    def test_public_robu_clones_always_and_rescue_maze_requires_read_access(self):
        cases = (
            ('not authenticated', 1, 'true', 0, 0, False),
            ('no read access', 0, 'false', 0, 0, False),
            ('access check failed', 0, 'true', 1, 0, False),
            ('credential setup failed', 0, 'true', 0, 1, False),
            ('authorized', 0, 'true', 0, 0, True),
        )
        for label, auth_status, permission, api_status, setup_status, should_clone in cases:
            with self.subTest(case=label):
                target = self.root / 'work with spaces' / 'rcj-rescue-maze'
                robu_target = self.root / 'work with spaces' / '.robu'
                result = self.shell(self.source('git_setup.sh') + f'''
                    ROBU_RPI_WS={shlex.quote(str(robu_target))}
                    RESCUE_MAZE_DIR={shlex.quote(str(target))}
                    ensure_github_auth() {{ return {auth_status}; }}
                    gh() {{
                        if [ "$1" = api ]; then
                            printf '%s\\n' {shlex.quote(permission)}
                            return {api_status}
                        fi
                        if [ "$1 $2" = "auth setup-git" ]; then
                            return {setup_status}
                        fi
                        return 99
                    }}
                    mkdir() {{ return 0; }}
                    git() {{ printf 'git:'; printf ' <%s>' "$@"; printf '\\n'; }}
                    clone_repositories
                    echo "later step executed"
                    if robu_setup_report; then exit 0; else exit 1; fi
                ''')
                self.assertEqual(result.returncode, 1 if setup_status else 0)
                self.assertIn('later step executed', result.stdout)
                clones = [line for line in result.stdout.splitlines()
                          if line.startswith('git:')]
                expected_clones = [
                    'git: <clone> <https://github.com/mlieschnegg/robu_rpi_ws>'
                    f' <{robu_target}>',
                ]
                if should_clone:
                    expected_clones.append(
                        'git: <clone> <https://github.com/mlieschnegg/rcj-rescue-maze.git>'
                        f' <{target}>'
                    )
                self.assertEqual(clones, expected_clones)

    def test_existing_robu_and_rescue_maze_checkouts_are_not_cloned_again(self):
        target = self.root / 'rcj-rescue-maze'
        robu_target = self.root / '.robu'
        (target / '.git').mkdir(parents=True)
        (robu_target / '.git').mkdir(parents=True)
        result = self.shell(self.source('git_setup.sh') + f'''
            ROBU_RPI_WS={shlex.quote(str(robu_target))}
            RESCUE_MAZE_DIR={shlex.quote(str(target))}
            mkdir() {{ return 0; }}
            gh() {{ echo "UNEXPECTED GITHUB CALL"; return 1; }}
            git() {{ echo "UNEXPECTED GIT CALL"; return 1; }}
            clone_repositories
            if robu_setup_report; then exit 0; else exit 1; fi
        ''')
        self.assertEqual(result.returncode, 0)
        self.assertNotIn('UNEXPECTED', result.stdout)

    def test_failure_inside_function_does_not_stop_remaining_commands(self):
        result = self.shell(self.source() + '''
            failing_step() { /bin/false; echo "remaining command executed"; }
            failing_step
            echo "next step executed"
            if robu_setup_report; then exit 0; else exit 1; fi
        ''')
        self.assertEqual(result.returncode, 1)
        self.assertIn('remaining command executed', result.stdout)
        self.assertIn('next step executed', result.stdout)
        self.assertIn('exit 1', result.stderr)

    def test_success_has_successful_exit_and_empty_error_summary(self):
        result = self.shell(self.source() + '''
            echo "all work completed"
            if robu_setup_report; then exit 0; else exit 1; fi
        ''')
        self.assertEqual(result.returncode, 0)
        self.assertIn('completed successfully', result.stdout)
        self.assertEqual(result.stderr, '')

    def test_one_failed_extension_does_not_block_the_rest(self):
        result = self.shell(self.source() + f'''
            SCRIPT_DIR={shlex.quote(str(SETUP_DIR))}
            code() {{
                echo "extension: $2"
                if [ "$2" = "charliermarsh.ruff" ]; then return 9; fi
                return 0
            }}
            install_vscode_extensions
            echo "after extensions"
            if robu_setup_report; then exit 0; else exit 1; fi
        ''')
        self.assertEqual(result.returncode, 1)
        extensions = [line.split(': ', 1)[1] for line in result.stdout.splitlines()
                      if line.startswith('extension: ')]
        self.assertIn('charliermarsh.ruff', extensions)
        self.assertIn('pdconsec.vscode-print', extensions)
        self.assertEqual(len(extensions), len(set(extensions)))
        self.assertNotIn('Ranch-Hand-Robotics.rde-pack', extensions)
        self.assertIn('after extensions', result.stdout)

    def test_missing_venv_cannot_install_into_system_python(self):
        result = self.shell(self.source() + f'''
            VENV_DIR={shlex.quote(str(self.root / 'missing venv'))}
            python() {{ echo "SYSTEM PYTHON CALLED"; }}
            python3() {{ echo "SYSTEM PYTHON CALLED"; }}
            install_python_dev_tools
            echo "later step"
            if robu_setup_report; then exit 0; else exit 1; fi
        ''')
        self.assertEqual(result.returncode, 1)
        self.assertNotIn('SYSTEM PYTHON CALLED', result.stdout)
        self.assertIn('later step', result.stdout)

    def test_exact_ruff_requirement_is_installed_even_when_old_version_exists(self):
        venv = self.root / 'venv with spaces'
        (venv / 'bin').mkdir(parents=True)
        interpreter = venv / 'bin' / 'python'
        interpreter.write_text('#!/bin/bash\nprintf "pip:"\nprintf " <%s>" "$@"\nprintf "\\n"\nexit 6\n')
        interpreter.chmod(0o755)
        ruff = venv / 'bin' / 'ruff'
        ruff.write_text('#!/bin/bash\necho "ruff 0.16.10"\n')
        ruff.chmod(0o755)
        result = self.shell(self.source() + f'''
            VENV_DIR={shlex.quote(str(venv))}
            SCRIPT_DIR={shlex.quote(str(SETUP_DIR))}
            is_raspberry_pi() {{ return 1; }}
            apt_candidate_version() {{ return 1; }}
            install_python_dev_tools
            echo "after tools"
            if robu_setup_report; then exit 0; else exit 1; fi
        ''')
        self.assertEqual(result.returncode, 1)
        self.assertIn('<ruff==0.17.0>', result.stdout)
        self.assertIn('<clang-format==19.1.7>', result.stdout)
        self.assertIn('after tools', result.stdout)

    def test_pi_avoids_building_unsupported_clang_format_package(self):
        venv = self.root / 'pi-venv'
        (venv / 'bin').mkdir(parents=True)
        for name, body in (('python', 'printf "%s\\n" "$@"'), ('ruff', 'echo "ruff 0.17.0"')):
            executable = venv / 'bin' / name
            executable.write_text('#!/bin/bash\n' + body + '\n')
            executable.chmod(0o755)
        result = self.shell(self.source() + f'''
            VENV_DIR={shlex.quote(str(venv))}
            SCRIPT_DIR={shlex.quote(str(SETUP_DIR))}
            is_raspberry_pi() {{ return 0; }}
            apt_candidate_version() {{ return 1; }}
            install_python_dev_tools
            if robu_setup_report; then exit 0; else exit 1; fi
        ''')
        self.assertEqual(result.returncode, 0)
        self.assertIn('ruff==0.17.0', result.stdout)
        self.assertNotIn('clang-format', result.stdout)

    def test_ubuntu_server_continues_after_child_exits_and_uses_isolated_shell(self):
        children = self.root / 'children'
        children.mkdir()
        (children / 'robu_setup.sh').write_text('exit 7\n')
        (children / 'rpi_setup.sh').write_text('echo "following child executed"\n')
        result = self.shell(self.source('ubuntu_server_setup.sh') + f'''
            SCRIPT_DIR={shlex.quote(str(children))}
            run_sub_setup_scripts
            echo "parent continued"
            if robu_setup_report; then exit 0; else exit 1; fi
        ''')
        self.assertEqual(result.returncode, 1)
        self.assertIn('following child executed', result.stdout)
        self.assertIn('parent continued', result.stdout)

    def test_optional_venv_packages_never_fall_back_to_system_python(self):
        for filename in ('robu_setup.sh', 'rpi_setup.sh'):
            with self.subTest(script=filename):
                result = self.shell(self.source(filename) + f'''
                    VENV_DIR={shlex.quote(str(self.root / 'missing venv'))}
                    python() {{ echo "SYSTEM PYTHON CALLED"; }}
                    install_venv_python_pkg_if_missing pytest
                    echo "later step"
                    if robu_setup_report; then exit 0; else exit 1; fi
                ''')
                self.assertEqual(result.returncode, 1)
                self.assertNotIn('SYSTEM PYTHON CALLED', result.stdout)
                self.assertIn('later step', result.stdout)

    def test_python_packages_prefer_apt_and_only_fall_back_when_unavailable(self):
        interpreter = self.root / 'fake-python'
        interpreter.write_text('''#!/bin/bash
if [[ "$1" == -c ]]; then exit "$TEST_IMPORT_STATUS"; fi
printf 'python:'; printf ' <%s>' "$@"; echo
''')
        interpreter.chmod(0o755)
        cases = (
            ('apt available', '1.0', 0, 0, 0, False, False),
            ('apt unavailable', '(none)', 0, 0, 1, True, False),
            ('apt installation failed', '1.0', 0, 100, 1, False, True),
            ('apt catalogue error', '', 2, 0, 1, False, True),
        )
        for label, candidate, query_status, install_status, import_status, pip_expected, error in cases:
            with self.subTest(case=label):
                result = self.shell(self.source() + f'''
                    SYS_PYTHON={shlex.quote(str(interpreter))}
                    export TEST_IMPORT_STATUS={import_status}
                    apt-cache() {{ echo '  Candidate: {candidate}'; return {query_status}; }}
                    sudo() {{
                        if [ "$1" = apt-get ]; then
                            printf 'apt:'; printf ' <%s>' "$@"; echo
                            return {install_status}
                        fi
                        if [ "$1" = -H ]; then shift; fi
                        "$@"
                    }}
                    write_python_constraints() {{ echo 'numpy<2' > "$1"; }}
                    install_system_python_pkg_if_missing example example-pypi python3-example
                    echo "later step"
                    if robu_setup_report; then exit 0; else exit 1; fi
                ''')
                self.assertEqual(result.returncode, 1 if error else 0, result.stderr)
                self.assertEqual('python: <-m> <pip> <install>' in result.stdout, pip_expected)
                self.assertIn('later step', result.stdout)
                if label == 'apt available':
                    self.assertIn('apt: <apt-get> <install> <-y> <python3-example>', result.stdout)
                if pip_expected:
                    self.assertIn('<-c>', result.stdout)
                    self.assertIn('<example-pypi>', result.stdout)

    def test_development_tools_use_compatible_apt_versions_without_pip(self):
        venv = self.root / 'apt tools'
        (venv / 'bin').mkdir(parents=True)
        ruff = venv / 'bin' / 'ruff'
        ruff.write_text('#!/bin/bash\necho "ruff 0.17.1"\n')
        ruff.chmod(0o755)
        (venv / 'bin' / 'python').symlink_to('/usr/bin/python3')
        result = self.shell(self.source() + f'''
            VENV_DIR={shlex.quote(str(venv))}
            SCRIPT_DIR={shlex.quote(str(SETUP_DIR))}
            is_raspberry_pi() {{ return 1; }}
            apt_candidate_version() {{
                if [ "$1" = ruff ]; then echo 0.17.1; else echo 19.1.1; fi
            }}
            sudo() {{ printf 'apt:'; printf ' <%s>' "$@"; echo; }}
            ln() {{ echo "linked APT tool: $2"; }}
            install_python_dev_tools
            if robu_setup_report; then exit 0; else exit 1; fi
        ''')
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertIn('<apt-get> <install> <-y> <ruff>', result.stdout)
        self.assertIn('<apt-get> <install> <-y> <clang-format-19>', result.stdout)
        self.assertIn('linked APT tool: /usr/bin/ruff', result.stdout)
        self.assertNotIn('<pip>', result.stdout)

    def test_unavailable_pishrink_directory_does_not_exit_setup(self):
        result = self.shell(self.source('robu_setup.sh') + f'''
            WORK_DIR={shlex.quote(str(self.root / 'missing work'))}
            wget() {{ echo "DOWNLOAD SHOULD NOT RUN"; }}
            install_pishrink
            echo "later step"
            if robu_setup_report; then exit 0; else exit 1; fi
        ''')
        self.assertEqual(result.returncode, 1)
        self.assertNotIn('DOWNLOAD SHOULD NOT RUN', result.stdout)
        self.assertIn('later step', result.stdout)

    def test_robu_main_runs_later_steps_after_failed_base_installation(self):
        functions = ('setup_passwordless_sudo', 'setup_tool_paths', 'setup_keyboard',
                     'install_exaloop', 'setup_python_venv',
                     'setup_venv_auto_activate', 'install_python_dev_tools',
                     'setup_formatting_configs',
                     'install_python_packages', 'install_pc_tools', 'run_sub_setup_scripts',
                     'check_python_packages',
                     'setup_shell_and_permissions', 'apply_runtime_device_permissions',
                     'print_runtime_checks')
        stubs = '\n'.join(f'{name}() {{ echo "step: {name}"; }}' for name in functions)
        result = self.shell(self.source('robu_setup.sh') + f'''
            WORK_DIR={shlex.quote(str(self.root / 'work'))}
            {stubs}
            robu_os_info() {{ printf '%s\\n' ubuntu 24.04 'Ubuntu 24.04 LTS'; }}
            is_raspberry_pi() {{ return 1; }}
            install_base_packages() {{ /bin/false; }}
            main
            if robu_setup_report; then exit 0; else exit 1; fi
        ''')
        self.assertEqual(result.returncode, 1)
        self.assertIn('step: install_pc_tools', result.stdout)
        self.assertIn('step: setup_shell_and_permissions', result.stdout)
        self.assertLess(result.stdout.index('step: setup_passwordless_sudo'),
                        result.stdout.index('step: setup_tool_paths'))
        self.assertLess(result.stdout.index('step: setup_passwordless_sudo'),
                        result.stdout.index('step: setup_keyboard'))
        self.assertLess(result.stdout.index('step: run_sub_setup_scripts'),
                        result.stdout.index('step: check_python_packages'))

    def test_final_robu_summary_includes_child_failures_and_continues_after_exit(self):
        children = self.root / 'children'
        children.mkdir()
        (children / 'git_setup.sh').write_text(self.source() + '''
            broken_clone() { return 17; }
            broken_clone
            echo "git continued after failure"
            if robu_setup_report; then exit 0; else exit 1; fi
        ''')
        # A later successful command must not hide an earlier pipeline failure.
        (children / 'ros_setup.sh').write_text(self.source() + '''
            /bin/false | /bin/true
            echo "ros continued after failure"
        ''')
        (children / 'microros_setup.sh').write_text('echo "micro-ROS distro: $ROS_DISTRO"\nexit 23\n')
        (children / 'machine_learning_setup.sh').write_text('echo "last child executed"\n')
        result = self.shell(self.source('robu_setup.sh') + f'''
            TMPDIR={shlex.quote(str(self.root))}
            SCRIPT_DIR={shlex.quote(str(children))}
            is_raspberry_pi() {{ return 1; }}
            source_ros_environment() {{ export ROS_DISTRO=jazzy; echo "ROS environment loaded"; }}
            robu_setup_start_report
            run_sub_setup_scripts
            echo "parent continued"
            if robu_setup_report; then exit 0; else exit 1; fi
        ''')
        self.assertEqual(result.returncode, 1)
        for marker in ('git continued after failure', 'ros continued after failure',
                       'last child executed', 'parent continued'):
            self.assertIn(marker, result.stdout)
        summary = result.stderr.rsplit('[ROBU] Setup finished', 1)[1]
        self.assertIn('git_setup.sh:', summary)
        self.assertIn('exit 17', summary)
        self.assertIn('ros_setup.sh:', summary)
        self.assertIn('exit 1', summary)
        self.assertIn('microros_setup.sh: Setup script failed (exit 23)', summary)
        self.assertIn('micro-ROS distro: jazzy', result.stdout)
        self.assertLess(result.stdout.index('ros continued after failure'),
                        result.stdout.index('ROS environment loaded'))
        self.assertLess(result.stdout.index('ROS environment loaded'),
                        result.stdout.index('micro-ROS distro: jazzy'))
        self.assertEqual(list(self.root.glob('robu-setup-failures.*')), [])

    def test_ros_install_loads_matching_distribution_without_sourcing_bashrc(self):
        for ubuntu in ('22.04', '24.04'):
            with self.subTest(ubuntu=ubuntu):
                result = self.shell(self.source('ros_setup.sh') + f'''
                    robu_os_info() {{ printf '%s\\n' ubuntu {shlex.quote(ubuntu)} 'Ubuntu test'; }}
                    is_raspberry_pi() {{ return 1; }}
                    sudo() {{ echo "installation: $*"; }}
                    append_once() {{ return 0; }}
                    source_ros_environment() {{ echo "loaded ROS: $1"; }}
                    install_ros_distribution
                    if robu_setup_report; then exit 0; else exit 1; fi
                ''')
                self.assertEqual(result.returncode, 0 if ubuntu == '24.04' else 1, result.stderr)
                if ubuntu == '24.04':
                    self.assertIn('loaded ROS: jazzy', result.stdout)
                    self.assertIn('installation: apt install -y ros-jazzy-desktop-full', result.stdout)
                else:
                    self.assertNotIn('installation:', result.stdout)
                    self.assertIn('STOPP! FALSCHES BETRIEBSSYSTEM!', result.stderr)

    def test_only_ubuntu_2404_is_accepted_including_point_releases(self):
        cases = (
            ('ubuntu', '24.04', 'Ubuntu 24.04.3 LTS', True),
            ('ubuntu', '22.04', 'Ubuntu 22.04 LTS', False),
            ('ubuntu', '24.10', 'Ubuntu 24.10', False),
            ('ubuntu', '26.04', 'Ubuntu 26.04 LTS', False),
            ('linuxmint', '24.04', 'Linux Mint', False),
            ('debian', '12', 'Debian', False),
            ('', '', 'Unknown OS', False),
        )
        for os_id, version, name, accepted in cases:
            with self.subTest(os_id=os_id, version=version):
                result = self.shell(self.source() + f'''
                    robu_os_info() {{ printf '%s\\n' {shlex.join((os_id, version, name))}; }}
                    require_ubuntu_2404
                    echo "platform accepted"
                ''')
                self.assertEqual(result.returncode, 0 if accepted else 1)
                if accepted:
                    self.assertIn('platform accepted', result.stdout)
                    self.assertEqual(result.stderr, '')
                else:
                    self.assertNotIn('platform accepted', result.stdout)
                    self.assertIn('STOPP! FALSCHES BETRIEBSSYSTEM!', result.stderr)
                    self.assertIn('NUR UBUNTU 24.04 LTS + ROS 2 JAZZY LTS', result.stderr)
                    self.assertIn(name, result.stderr)

    def test_wrong_os_stops_all_ros_entry_points_before_installation_or_sudo(self):
        scripts = ('robu_setup.sh', 'ros_setup.sh', 'microros_setup.sh',
                   'turtlebot_setup.sh', 'rpi_camera_setup.sh', 'ubuntu_server_setup.sh',
                   'rpi_setup.sh')
        setup_dir = self.root / 'robu_setup'
        setup_dir.mkdir()
        shell_dir = self.root / 'config' / 'shell'
        shell_dir.mkdir(parents=True)
        (shell_dir / 'tool_paths.sh').write_text('')
        (setup_dir / 'rpi_detect.sh').write_text('')
        common = (SETUP_DIR / 'setup_common.sh').read_text() + '''
robu_os_info() { printf '%s\\n' ubuntu 22.04 'Ubuntu 22.04 LTS'; }
sudo() { echo "UNEXPECTED INSTALLATION"; exit 99; }
'''
        (setup_dir / 'setup_common.sh').write_text(common)
        for filename in scripts:
            with self.subTest(script=filename):
                target = setup_dir / filename
                target.write_text((SETUP_DIR / filename).read_text())
                result = subprocess.run(['bash', str(target)], text=True, capture_output=True)
                self.assertEqual(result.returncode, 1, result.stderr)
                self.assertIn('STOPP! FALSCHES BETRIEBSSYSTEM!', result.stderr)
                self.assertNotIn('UNEXPECTED INSTALLATION', result.stdout)
                self.assertNotIn('completed successfully', result.stdout)

    def test_failed_ros_apt_install_is_reported_despite_later_successful_steps(self):
        sudo = self.root / 'sudo'
        sudo.write_text('#!/bin/bash\nexit 100\n')
        sudo.chmod(0o755)
        result = self.shell(self.source('ros_setup.sh') + f'''
            export PATH={shlex.quote(str(self.root))}:"$PATH"
        ''' + '''
            robu_os_info() { printf '%s\\n' ubuntu 24.04 'Ubuntu 24.04 LTS'; }
            install_locale() { return 0; }
            setup_ros_repository() { return 0; }
            install_ros_packages() { return 0; }
            setup_paths() { return 0; }
            install_optional_pc_setup() { echo "following step executed"; }
            source_ros_environment() { return 0; }
            append_once() { return 0; }
            is_raspberry_pi() { return 1; }
            main
            if robu_setup_report; then exit 0; else exit 1; fi
        ''')
        self.assertEqual(result.returncode, 1)
        self.assertIn('following step executed', result.stdout)
        self.assertIn('ros-jazzy-desktop-full', result.stderr)
        self.assertIn('exit 100', result.stderr)
        self.assertNotIn('completed successfully', result.stdout)

    def test_additional_ros_packages_are_filtered_for_raspberry_pi(self):
        common = {'ros-jazzy-dynamixel-hardware-interface', 'ros-jazzy-canopen-ros2-control',
                  'ros-jazzy-moveit-py'}
        desktop_control = {'ros-jazzy-gz-ros2-control', 'ros-jazzy-synapticon-ros2-control'}
        gui_packages = {'ros-jazzy-ros-gz', 'ros-jazzy-moveit', 'ros-jazzy-navigation2',
                        'ros-jazzy-nav2-bringup', 'ros-jazzy-joint-state-publisher-gui',
                        'ros-jazzy-rqt-image-view'}
        for pi_status, desktop, topic_available in ((0, False, False), (0, False, True),
                                                    (0, True, True), (1, False, True)):
            with self.subTest(raspberry_pi=pi_status == 0, desktop=desktop,
                              topic_available=topic_available):
                result = self.shell(self.source('ros_setup.sh') + f'''
                    export ROS_DISTRO=jazzy
                    check_ros_environment() {{ return 0; }}
                    is_raspberry_pi() {{ return {pi_status}; }}
                    ubuntu_desktop_is_installed() {{ {'return 0' if desktop else 'return 1'}; }}
                    apt_candidate_version() {{
                        if [ "$1" != ros-jazzy-topic-based-ros2-control ] || {'true' if topic_available else 'false'}; then
                            echo 0.3.0; return 0
                        fi
                        return 1
                    }}
                    sudo() {{ printf '%s\\n' "$@"; }}
                    install_ros_packages
                    if robu_setup_report; then exit 0; else exit 1; fi
                ''')
                self.assertEqual(result.returncode, 0, result.stderr)
                packages = set(result.stdout.splitlines())
                self.assertTrue(common <= packages)
                if pi_status == 0:
                    self.assertNotIn('ros-jazzy-webots-ros2-control', packages)
                else:
                    self.assertIn('ros-jazzy-webots-ros2-control', packages)
                if desktop or pi_status != 0:
                    self.assertTrue(desktop_control <= packages)
                    self.assertTrue(gui_packages <= packages)
                else:
                    self.assertFalse(desktop_control & packages)
                    self.assertFalse(gui_packages & packages)
                    self.assertTrue({'ros-jazzy-nav2-amcl', 'ros-jazzy-nav2-bt-navigator',
                                     'ros-jazzy-nav2-controller', 'ros-jazzy-nav2-planner',
                                     'ros-jazzy-moveit-planners', 'ros-jazzy-moveit-plugins'} <= packages)
                    self.assertIn('--no-install-recommends', packages)
                if topic_available:
                    self.assertIn('ros-jazzy-topic-based-ros2-control', packages)
                else:
                    self.assertNotIn('ros-jazzy-topic-based-ros2-control', packages)
                    self.assertIn('no APT candidate for this Raspberry Pi', result.stdout)
                self.assertFalse(any('scara' in package.lower() for package in packages))

    def test_pi_ros_base_selection_depends_on_installed_ubuntu_desktop(self):
        for desktop in (False, True):
            with self.subTest(ubuntu_desktop=desktop):
                result = self.shell(self.source('ros_setup.sh') + f'''
                    robu_os_info() {{ printf '%s\\n' ubuntu 24.04 'Ubuntu 24.04 LTS'; }}
                    is_raspberry_pi() {{ return 0; }}
                    ubuntu_desktop_is_installed() {{ {'return 0' if desktop else 'return 1'}; }}
                    sudo() {{ printf '%s\\n' "$@"; }}
                    append_once() {{ return 0; }}
                    source_ros_environment() {{ return 0; }}
                    install_ros_distribution
                    if robu_setup_report; then exit 0; else exit 1; fi
                ''')
                self.assertEqual(result.returncode, 0, result.stderr)
                packages = result.stdout.splitlines()
                self.assertIn('ros-jazzy-desktop' if desktop else 'ros-jazzy-ros-base', packages)
                self.assertNotIn('ros-jazzy-ros-base' if desktop else 'ros-jazzy-desktop', packages)

    def test_desktop_detection_uses_installed_packages_not_display(self):
        cases = (
            (('ubuntu-desktop',), '', True),
            (('ubuntu-desktop-minimal',), '', True),
            (('ubuntu-desktop-raspi',), '', True),
            (('ubuntu-session', 'gnome-shell'), '', True),
            (('gnome-shell',), ':0', False),
            (('ros-jazzy-desktop',), ':0', False),
            ((), ':0', False),
        )
        for installed, display, expected in cases:
            with self.subTest(installed=installed, display=display):
                result = self.shell(self.source() + f'''
                    export DISPLAY={shlex.quote(display)}
                    installed={shlex.quote(' '.join(installed))}
                    dpkg-query() {{
                        case " $installed " in
                            *" $3 "*) printf installed; return 0 ;;
                            *) printf config-files; return 0 ;;
                        esac
                    }}
                    if ubuntu_desktop_is_installed; then echo DESKTOP; else echo SERVER; fi
                ''')
                self.assertEqual(result.returncode, 0, result.stderr)
                self.assertEqual(result.stdout.strip(), 'DESKTOP' if expected else 'SERVER')
                self.assertEqual(result.stderr, '')

    def test_rpi_audio_packages_and_device_group_are_configured_without_playback(self):
        result = self.shell(self.source('rpi_setup.sh') + '''
            sudo() { printf 'sudo:'; printf ' <%s>' "$@"; echo; }
            install_system_python_pkg_if_missing() { printf 'python package:'; printf ' <%s>' "$@"; echo; }
            ensure_group_and_membership() { echo "device group: $1"; }
            install_apt_packages
            install_python_packages
            setup_groups
            if robu_setup_report; then exit 0; else exit 1; fi
        ''')
        self.assertEqual(result.returncode, 0, result.stderr)
        for name in ('alsa-utils', 'libportaudio2', 'libsndfile1', 'python3-cffi', 'ffmpeg', 'mpg123'):
            self.assertIn(f'<{name}>', result.stdout)
        self.assertIn('python package: <sounddevice> <sounddevice> <python3-sounddevice>', result.stdout)
        self.assertIn('python package: <soundfile> <soundfile> <python3-soundfile>', result.stdout)
        self.assertIn('device group: audio', result.stdout)
        self.assertNotIn('speaker-test', result.stdout)

    def test_rpi_audio_boot_update_uses_sudo_and_reports_failure(self):
        for failure in (False, True):
            with self.subTest(failure=failure):
                result = self.shell(self.source('rpi_setup.sh') + f'''
                    sudo() {{
                        printf 'sudo:'; printf ' <%s>' "$@"; echo
                        if [ "$1" = /usr/bin/python3 ]; then return {1 if failure else 0}; fi
                        return 0
                    }}
                    setup_i2s_audio
                    echo "later step"
                    if robu_setup_report; then exit 0; else exit 1; fi
                ''')
                self.assertEqual(result.returncode, 1 if failure else 0, result.stderr)
                self.assertIn('sudo: </usr/bin/python3>', result.stdout)
                self.assertIn('<--config> </boot/firmware/config.txt>', result.stdout)
                self.assertIn('later step', result.stdout)
                if failure:
                    self.assertIn('I2S audio: Boot configuration failed', result.stderr)
                    self.assertNotIn('sudo: <sync>', result.stdout)
                else:
                    self.assertIn('sudo: <sync> </boot/firmware/config.txt>', result.stdout)

    def test_ml_uses_its_own_python_and_one_dependency_resolution(self):
        venv = self.root / 'isolated ml venv'
        (venv / 'bin').mkdir(parents=True)
        (venv / 'pyvenv.cfg').write_text('include-system-site-packages = true\n')
        interpreter = venv / 'bin' / 'python'
        interpreter.write_text('''#!/bin/bash
if [[ -n "${PYTHONPATH:-}" || -n "${PYTHONHOME:-}" || "${PYTHONNOUSERSITE:-}" != 1 ]]; then
    echo "PYTHON ENVIRONMENT LEAKED"; exit 8
fi
printf 'ml-python:'; printf ' <%s>' "$@"; printf '\\n'
if [[ "$*" == *tensorflow* && "${TEST_INSTALL_FAILURE:-}" == yes ]]; then exit 24; fi
''')
        interpreter.chmod(0o755)
        for fails in (False, True):
            with self.subTest(installation_fails=fails):
                result = self.shell(self.source('machine_learning_setup.sh') + f'''
                    ML_VENV_DIR={shlex.quote(str(venv))}
                    export PYTHONPATH=/opt/ros/jazzy/lib/python3.12/site-packages
                    export PYTHONHOME=/an/unrelated/python
                    export TEST_INSTALL_FAILURE={'yes' if fails else 'no'}
                    apt_candidate_version() {{
                        case "$1" in
                            python3-numpy|python3-opencv|python3-matplotlib|python3-scipy|python3-sklearn|python3-pyqt5|python3-ipykernel)
                                echo 1.0; return 0 ;;
                            *) return 1 ;;
                        esac
                    }}
                    sudo() {{ printf 'APT:'; printf ' <%s>' "$@"; echo; }}
                    write_python_constraints() {{ echo 'numpy==1.26.4' > "$1"; }}
                    pip() {{ echo "WRONG PIP"; return 90; }}
                    install_ml_packages
                    echo "later step"
                    if robu_setup_report; then exit 0; else exit 1; fi
                ''')
                self.assertEqual(result.returncode, 1 if fails else 0, result.stderr)
                self.assertNotIn('WRONG PIP', result.stdout)
                self.assertNotIn('PYTHON ENVIRONMENT LEAKED', result.stdout)
                self.assertNotIn('--break-system-packages', result.stdout)
                self.assertIn('APT: <apt-get> <install> <-y> <python3-opencv>', result.stdout)
                self.assertIn('APT: <apt-get> <install> <-y> <python3-matplotlib>', result.stdout)
                pip_installs = [line for line in result.stdout.splitlines()
                                if line.startswith('ml-python: <-m> <pip> <install>')]
                self.assertEqual(len(pip_installs), 1)
                self.assertIn('<install> <--require-virtualenv> <-c>', pip_installs[0])
                self.assertIn('<tensorflow>', pip_installs[0])
                self.assertNotIn('<numpy==1.26.4>', pip_installs[0])
                self.assertNotIn('<opencv-contrib-python==4.11.0.86>', pip_installs[0])
                self.assertIn('later step', result.stdout)
                if fails:
                    self.assertIn('pip fallbacks conflict with APT versions or installation failed (exit 24)', result.stderr)
                    self.assertNotIn('<-m> <ipykernel> <install>', result.stdout)
                else:
                    self.assertIn('<pip> <check>', result.stdout)
                    self.assertIn('<ipykernel> <install> <--user> <--name> <robu-ml>', result.stdout)
                    self.assertIn('<--env> <PYTHONPATH> <> <--env> <PYTHONHOME> <>', result.stdout)
                    self.assertIn('<--env> <PYTHONNOUSERSITE> <1>', result.stdout)

    def test_ml_keeps_apt_enabled_venv_and_preserves_old_isolated_venv(self):
        for shared in (False, True):
            with self.subTest(system_site_packages=shared):
                venv = self.root / ('shared' if shared else 'isolated')
                command = ['/usr/bin/python3', '-m', 'venv', '--without-pip']
                if shared:
                    command.append('--system-site-packages')
                subprocess.run([*command, str(venv)], check=True, capture_output=True)
                (venv / 'keep-me').write_text('original environment data')
                result = self.shell(self.source('machine_learning_setup.sh') + f'''
                    ML_VENV_DIR={shlex.quote(str(venv))}
                    setup_ml_venv
                    if robu_setup_report; then exit 0; else exit 1; fi
                ''')
                self.assertEqual(result.returncode, 0, result.stderr)
                self.assertIn('include-system-site-packages = true', (venv / 'pyvenv.cfg').read_text())
                backups = list(self.root.glob(venv.name + '.before-apt-*'))
                if shared:
                    self.assertEqual(backups, [])
                    self.assertTrue((venv / 'keep-me').exists())
                else:
                    self.assertEqual(len(backups), 1)
                    self.assertEqual((backups[0] / 'keep-me').read_text(), 'original environment data')

    def test_failed_ml_apt_installation_never_turns_into_pip_dependency(self):
        result = self.shell(self.source('machine_learning_setup.sh') + '''
            apt_candidate_version() { echo 1.0; }
            sudo() {
                if [[ "$*" == *'install -y python3-numpy'* ]]; then return 100; fi
                return 0
            }
            setup_ml_venv() { echo "ENVIRONMENT SHOULD NOT CHANGE"; }
            ml_python() { echo "PIP SHOULD NOT RUN"; }
            install_ml_packages
            echo "later step"
            if robu_setup_report; then exit 0; else exit 1; fi
        ''')
        self.assertEqual(result.returncode, 1)
        self.assertIn('python3-numpy; no pip fallback', result.stderr)
        self.assertNotIn('PIP SHOULD NOT RUN', result.stdout)
        self.assertNotIn('ENVIRONMENT SHOULD NOT CHANGE', result.stdout)
        self.assertIn('later step', result.stdout)

    def test_failed_apt_platformio_installation_never_runs_external_installer(self):
        result = self.shell(self.source('microros_setup.sh') + '''
            apt_candidate_version() { echo 6.1.0; }
            sudo() { return 100; }
            curl() { echo "INSTALLER SHOULD NOT RUN"; }
            install_platformio
            echo "later step"
            if robu_setup_report; then exit 0; else exit 1; fi
        ''')
        self.assertEqual(result.returncode, 1)
        self.assertIn('APT installation failed; no installer fallback', result.stderr)
        self.assertNotIn('INSTALLER SHOULD NOT RUN', result.stdout)
        self.assertIn('later step', result.stdout)

    def test_summary_retains_failures_from_command_substitutions(self):
        result = self.shell(self.source() + f'''
            TMPDIR={shlex.quote(str(self.root))}
            robu_setup_start_report
            value=$(/bin/false; echo "recovered")
            echo "result: $value"
            if robu_setup_report; then exit 0; else exit 1; fi
        ''')
        self.assertEqual(result.returncode, 1)
        self.assertIn('result: recovered', result.stdout)
        summary = result.stderr.rsplit('[ROBU] Setup finished', 1)[1]
        self.assertIn('/bin/false (exit 1)', summary)
        self.assertEqual(list(self.root.glob('robu-setup-failures.*')), [])

    def test_failed_exaloop_download_is_reported_without_running_partial_installer(self):
        result = self.shell(self.source('robu_setup.sh') + '''
            curl() { echo 'echo INCOMPLETE_INSTALLER_EXECUTED'; return 22; }
            install_exaloop
            echo "later step executed"
            if robu_setup_report; then exit 0; else exit 1; fi
        ''')
        self.assertEqual(result.returncode, 1)
        self.assertIn('later step executed', result.stdout)
        self.assertNotIn('INCOMPLETE_INSTALLER_EXECUTED', result.stdout)
        self.assertIn('Exaloop: Installer download failed (exit 22)', result.stderr)

    def test_exaloop_profile_prompt_is_answered_without_user_input(self):
        installer = self.root / 'fake-exaloop-installer.sh'
        installer.write_text('''
            set -e
            read -r -n 1 -p "Update PATH? [y/n] " answer
            [ "$answer" = n ]
            echo "profile edit declined automatically"
        ''')
        result = self.shell(self.source('robu_setup.sh') + f'''
            curl() {{ cat {shlex.quote(str(installer))}; }}
            install_exaloop
            if robu_setup_report; then exit 0; else exit 1; fi
        ''')
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertIn('profile edit declined automatically', result.stdout)

    def test_snippet_linker_failure_keeps_pc_setup_and_parent_running(self):
        children = self.root / 'helpers'
        children.mkdir()
        (children / 'link_vsc_snippets.sh').write_text('set -e\nexit 5\n')
        result = self.shell(self.source('robu_setup.sh') + f'''
            SCRIPT_DIR={shlex.quote(str(children))}
            SYS_PYTHON=fake_python
            fake_python() {{ return 0; }}
            sudo() {{ return 0; }}
            mkdir() {{ echo "desktop step executed"; }}
            cp() {{ return 0; }}
            is_raspberry_pi() {{ return 1; }}
            install_vscode_extensions() {{ return 0; }}
            install_pc_tools
            echo "parent continued"
            if robu_setup_report; then exit 0; else exit 1; fi
        ''')
        self.assertEqual(result.returncode, 1)
        self.assertIn('desktop step executed', result.stdout)
        self.assertIn('parent continued', result.stdout)

    def test_working_platformio_is_reused_on_pc_and_pi(self):
        core = self.root / 'core with spaces' / 'bin'
        core.mkdir(parents=True)
        for name in ('pio', 'platformio'):
            command = core / name
            command.write_text('#!/bin/bash\necho "PlatformIO Core test"\n')
            command.chmod(0o755)
        for pi_status in (0, 1):
            with self.subTest(pi_status=pi_status):
                result = self.shell(self.source('microros_setup.sh') + f'''
                    PLATFORMIO_BIN={shlex.quote(str(core))}
                    is_raspberry_pi() {{ return {pi_status}; }}
                    curl() {{ echo "UNNECESSARY DOWNLOAD"; return 7; }}
                    setup_tool_paths() {{ printf 'links:'; printf ' <%s>' "$@"; echo; }}
                    install_platformio
                    if robu_setup_report; then exit 0; else exit 1; fi
                ''')
                self.assertEqual(result.returncode, 0, result.stderr)
                self.assertNotIn('UNNECESSARY DOWNLOAD', result.stdout)
                self.assertIn('<--link-platformio>', result.stdout)
                self.assertIn('PlatformIO Core test', result.stdout)

    def test_failed_platformio_download_skips_execution_and_keeps_next_step(self):
        result = self.shell(self.source('microros_setup.sh') + f'''
            PLATFORMIO_BIN={shlex.quote(str(self.root / 'missing core'))}
            TMPDIR={shlex.quote(str(self.root))}
            curl() {{ return 22; }}
            SYS_PYTHON=fake_python
            fake_python() {{ echo "INCOMPLETE INSTALLER EXECUTED"; }}
            setup_tool_paths() {{ echo "LINKS SHOULD NOT RUN"; }}
            install_platformio
            echo "next step"
            if robu_setup_report; then exit 0; else exit 1; fi
        ''')
        self.assertEqual(result.returncode, 1)
        self.assertIn('exit 22', result.stderr)
        self.assertIn('next step', result.stdout)
        self.assertNotIn('INSTALLER EXECUTED', result.stdout)
        self.assertNotIn('LINKS SHOULD NOT RUN', result.stdout)
        self.assertEqual(list(self.root.glob('robu-platformio.*.py')), [])

    def test_platformio_installer_uses_explicit_system_python(self):
        core = self.root / 'core' / 'bin'
        fixture = self.root / 'fake-installer.py'
        fixture.write_text(f'''
import sys
from pathlib import Path
print("installer interpreter:", sys.executable)
core = Path({str(core)!r})
core.mkdir(parents=True)
for name in ("pio", "platformio"):
    executable = core / name
    executable.write_text("#!/bin/bash\\necho 'PlatformIO Core test'\\n")
    executable.chmod(0o755)
''')
        result = self.shell(self.source('microros_setup.sh') + f'''
            PLATFORMIO_BIN={shlex.quote(str(core))}
            TMPDIR={shlex.quote(str(self.root))}
            curl() {{ cp {shlex.quote(str(fixture))} "$3"; }}
            python3() {{ echo "PATH PYTHON CALLED"; return 9; }}
            setup_tool_paths() {{ echo "links installed"; }}
            install_platformio
            if robu_setup_report; then exit 0; else exit 1; fi
        ''')
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertIn('installer interpreter: /usr/bin/python3', result.stdout)
        self.assertIn('links installed', result.stdout)
        self.assertNotIn('PATH PYTHON CALLED', result.stdout)
        self.assertEqual(list(self.root.glob('robu-platformio.*.py')), [])

    def test_failed_platformio_installer_does_not_block_following_steps(self):
        result = self.shell(self.source('microros_setup.sh') + f'''
            PLATFORMIO_BIN={shlex.quote(str(self.root / 'missing core'))}
            TMPDIR={shlex.quote(str(self.root))}
            curl() {{ return 0; }}
            SYS_PYTHON=fake_python
            fake_python() {{ return 6; }}
            setup_tool_paths() {{ echo "LINKS SHOULD NOT RUN"; }}
            install_platformio
            echo "next step"
            if robu_setup_report; then exit 0; else exit 1; fi
        ''')
        self.assertEqual(result.returncode, 1)
        self.assertIn('Core installer failed (exit 6)', result.stderr)
        self.assertIn('next step', result.stdout)
        self.assertNotIn('LINKS SHOULD NOT RUN', result.stdout)
        self.assertEqual(list(self.root.glob('robu-platformio.*.py')), [])

    def test_platformio_setup_precedes_ros_check(self):
        result = self.shell(self.source('microros_setup.sh') + f'''
            WORK_DIR={shlex.quote(str(self.root / 'work'))}
            setup_tool_paths() {{ echo "tool paths"; }}
            install_base_packages() {{ return 0; }}
            install_platformio() {{ echo "PlatformIO setup"; }}
            install_teensy_rules() {{ return 0; }}
            install_raspberry_pi_tools() {{ return 0; }}
            require_ros() {{ echo "ROS unavailable"; exit 1; }}
            robu_os_info() {{ printf '%s\\n' ubuntu 24.04 'Ubuntu 24.04 LTS'; }}
            main
        ''')
        self.assertEqual(result.returncode, 1)
        self.assertLess(result.stdout.index('PlatformIO setup'), result.stdout.index('ROS unavailable'))

    def test_failed_pi_loader_clone_keeps_other_setup_steps_running(self):
        result = self.shell(self.source('microros_setup.sh') + f'''
            WORK_DIR={shlex.quote(str(self.root))}
            is_raspberry_pi() {{ return 0; }}
            append_once() {{ return 0; }}
            git() {{ return 7; }}
            make() {{ echo "MAKE SHOULD NOT RUN"; }}
            sudo() {{ echo "INSTALL SHOULD NOT RUN"; }}
            install_raspberry_pi_tools
            echo "next step"
            if robu_setup_report; then exit 0; else exit 1; fi
        ''')
        self.assertEqual(result.returncode, 1)
        self.assertIn('next step', result.stdout)
        self.assertNotIn('SHOULD NOT RUN', result.stdout)


if __name__ == '__main__':
    unittest.main()
