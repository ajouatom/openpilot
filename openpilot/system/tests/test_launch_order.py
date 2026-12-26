import ast
import os
from pathlib import Path
import shutil
import subprocess
from unittest.mock import Mock

import pytest

from openpilot.common.basedir import BASEDIR
from openpilot.common.startup_display import migrate_display_modes


@pytest.mark.parametrize('present,success', [(False, True), (True, True), (True, False)])
def test_selected_egpu_delivery_precedes_build_and_manager(tmp_path, present, success):
  bash = shutil.which('bash')
  if bash is None:
    pytest.skip('bash is unavailable')
  source = (Path(BASEDIR) / 'launch_chffrplus.sh').read_text(encoding='utf-8')
  prepare = source[source.index('function prepare_big_model_if_needed {'):source.index('function start_big_model_update {')]
  launch = source[source.index('function launch {'):]
  prepare_call = launch.index('  prepare_big_model_if_needed\n')
  assert prepare_call < launch.index('  invalidate_modeld_build_if_needed\n') < launch.index('run_startup_command ./build.py')
  assert launch.index('run_startup_command ./build.py') < launch.index('run_startup_command start_manager')
  # Execute the real shell function. A background delivery would return before
  # the marker is written, so an old-model startup race fails this test.
  harness = '''
set -eu
export CARROT_BIG_MODEL_STARTUP_FAILED=1
python3() {
  if [ "$1" = '-c' ]; then return "$PRESENT_RC"; fi
  if [ "$*" = '-m openpilot.selfdrive.modeld.big_model --active-sha' ]; then
    test -f delivery-finished
    echo selected-sha
  else
    test "$*" = '-m openpilot.selfdrive.modeld.big_model --prepare-for-startup --retry-network'
    sleep 0.1
    touch delivery-finished
    return "$DELIVERY_RC"
  fi
}
flock() { test "$1" = /tmp/big_model_update.lock; shift; "$@"; }
''' + prepare + '''
prepare_big_model_if_needed
echo "sha=$BIG_MODEL_SHA"
echo "failed=${CARROT_BIG_MODEL_STARTUP_FAILED-unset}"
'''
  env = {**os.environ, 'PRESENT_RC': str(int(not present)), 'DELIVERY_RC': str(int(not success))}
  result = subprocess.run([bash, '-c', harness], cwd=tmp_path, env=env, capture_output=True, text=True, timeout=5)
  assert result.returncode == 0, result.stderr
  assert result.stdout.splitlines()[-2:] == [f'sha={"selected-sha" if present and success else ""}',
                                            f'failed={"1" if present and not success else "unset"}']
  assert (tmp_path / 'delivery-finished').exists() is present


def test_git_maintenance_policy_reaches_nested_services(tmp_path: Path) -> None:
  bash = shutil.which("bash")
  if bash is None:
    pytest.skip("bash is unavailable")
  source = (Path(BASEDIR) / "launch_chffrplus.sh").read_text(encoding="utf-8")
  policy = source[source.index("function disable_automatic_git_maintenance {"):source.index("function cleanup_stale_git_lfs_hooks {")]
  assert source.index("disable_automatic_git_maintenance\n") < source.index("function launch {")
  env = {**os.environ, "GIT_CONFIG_GLOBAL": os.devnull, "GIT_CONFIG_NOSYSTEM": "1", "GIT_CONFIG_COUNT": "2",
         "GIT_CONFIG_KEY_0": "test.preserved", "GIT_CONFIG_VALUE_0": "keep",
         "GIT_CONFIG_KEY_1": "gc.auto", "GIT_CONFIG_VALUE_1": "1"}
  # A second shell models a web/recovery service starting its own Git child.
  probe = "bash -c 'for key in gc.auto gc.autoDetach maintenance.auto test.preserved; do git config --get \"$key\"; done'"
  result = subprocess.run([bash, "-c", policy + probe], cwd=tmp_path, env=env, capture_output=True, text=True, timeout=5)
  assert result.returncode == 0, result.stdout + result.stderr
  assert result.stdout.splitlines() == ["0", "false", "false", "keep"]


@pytest.mark.parametrize("external, expected", [(None, "1"), ("", "1"), ("0", "0"), ("1", "1")])
def test_web_mode_reaches_manager_without_inheriting_boot_lock(tmp_path: Path, external: str | None, expected: str) -> None:
  bash = shutil.which("bash")
  if bash is None:
    pytest.skip("bash is unavailable")

  source = (Path(BASEDIR) / "launch_chffrplus.sh").read_text(encoding="utf-8")
  launch = source[source.index("function launch {"):]
  web_startup = launch[launch.index("  # Build Params"):launch.index("  FORCE_REBUILD=0")]
  for entry in ("AGNOS", "TICI", "data/carrot/state"):
    web_startup = web_startup.replace("/" + entry, "./" + entry)
  env = os.environ.copy()
  env.pop("CARROT_WEB_EXTERNAL", None)
  if external is not None:
    env["CARROT_WEB_EXTERNAL"] = external

  # Run the real startup call site, with service/build stubs. The manager probe
  # is a new process, so a shell-local assignment cannot accidentally pass.
  harness = r'''
set -eu
DIR="$PWD"
mkdir -p scripts data/carrot/state
: > AGNOS
: > TICI
printf ': > params-ready\n' > scripts/ensure_params_build.sh
python3() {
  test -f params-ready
  test "$1 $2" = "-m openpilot.common.startup_display"
  test ! -e "$3"
  : > "$3"
}
exec 9>boot.lock
export CARROT_BOOT_LOCK_FD=9
run_startup_command() { "$@"; }
start_carrot_web() {
  test -f data/carrot/state/modern-display-v1.done
  command bash -c 'printf "web=%s\n" "${CARROT_WEB_EXTERNAL-unset}"'
  if { true >&9; } 2>/dev/null; then
    echo 'web inherited boot lock' >&2
    exit 1
  fi
  test "${CARROT_BOOT_LOCK_FD-unset}" = unset
}
run_web_startup() {
''' + web_startup + r'''
}
run_web_startup
command bash -c 'printf "manager=%s\n" "${CARROT_WEB_EXTERNAL-unset}"'
test "$CARROT_BOOT_LOCK_FD" = 9
true >&9
'''
  result = subprocess.run([bash, "-c", harness], cwd=tmp_path, env=env, capture_output=True, text=True, timeout=5, check=False)
  assert result.returncode == 0, result.stdout + result.stderr
  assert result.stdout.splitlines() == [f"web={expected}", f"manager={expected}"]


@pytest.mark.parametrize("web", [None, 0, 1])
@pytest.mark.parametrize("ui", [None, 0, 1])
def test_display_upgrade_once(tmp_path, web, ui):
  marker = tmp_path / "state" / "modern-display-v1.done"
  values = {"CarrotWebMode": web, "CarrotUiRenderer": ui}
  params = Mock()
  params.get.side_effect = values.get
  params.put_int.side_effect = values.__setitem__
  migrate_display_modes(params, marker)
  assert values == {"CarrotWebMode": 1, "CarrotUiRenderer": 1}
  assert marker.is_file()
  assert params.put_int.call_count == (web != 1) + (ui != 1)

  params.reset_mock()
  for selected_web, selected_ui in [(0, 1), (1, 0), (0, 0), (1, 1)]:
    values.update(CarrotWebMode=selected_web, CarrotUiRenderer=selected_ui)
    migrate_display_modes(params, marker)
    assert values == {"CarrotWebMode": selected_web, "CarrotUiRenderer": selected_ui}
  params.put_int.assert_not_called()


def test_display_upgrade_retries_incomplete_write(tmp_path):
  marker = tmp_path / "done"
  values = {"CarrotWebMode": 0, "CarrotUiRenderer": 0}
  params = Mock()
  params.get.side_effect = values.get

  # Params.put_int does not return a write status.
  def write(key, value):
    if key == "CarrotWebMode":
      values[key] = value

  params.put_int.side_effect = write
  with pytest.raises(OSError, match="CarrotUiRenderer"):
    migrate_display_modes(params, marker)
  assert not marker.exists()
  params.reset_mock()
  params.put_int.side_effect = values.__setitem__
  migrate_display_modes(params, marker)
  params.put_int.assert_called_once_with("CarrotUiRenderer", 1)
  assert marker.is_file()


def test_recovery_and_agnos_precede_params_build() -> None:
  launcher = Path(BASEDIR) / "launch_chffrplus.sh"
  source = launcher.read_text(encoding="utf-8")
  launch = source[source.index("function launch {"):]

  pythonpath = launch.index('export PYTHONPATH=')
  ssh_access = launch.index("/data/params/d/SshEnabled")
  recovery = launch.index("  start_carrot_recovery", ssh_access)
  updater_dependency = launch.index("run_startup_command ensure_python_package serial pyserial 1")
  agnos_update = launch.index("    if ! agnos_init; then")
  clock_floor = launch.index('python3 "$DIR/openpilot/common/build_time.py"')
  dependencies = launch.index("  if ! run_startup_command bootstrap_runtime_dependencies; then")
  params_build = launch.index('bash "$DIR/scripts/ensure_params_build.sh"')
  display = launch.index("python3 -m openpilot.common.startup_display")
  web = launch.index("  start_carrot_web")
  build = launch.index("    if ! run_startup_command ./build.py; then")
  manager = launch.index("  if ! run_startup_command start_manager; then")

  assert pythonpath < ssh_access < recovery < updater_dependency < agnos_update < clock_floor < dependencies < params_build < display < web < build < manager


def test_usbpd_kernel_is_supplied_only_by_the_agnos_manifest() -> None:
  launcher = Path(BASEDIR) / "launch_chffrplus.sh"
  source = launcher.read_text(encoding="utf-8")
  agnos = (Path(BASEDIR) / "openpilot/system/hardware/tici/agnos.py").read_text(encoding="utf-8")

  assert "install_usbpd_kernel_at_boot" not in source
  assert "start_usbpd_kernel_confirmation" not in source
  assert "AGNOS_POST_FLASH_HOOK" not in source
  assert "AGNOS_POST_FLASH_HOOK" not in agnos


def test_restart_drops_stale_agnos_version_before_new_tmux() -> None:
  restart = Path(BASEDIR) / "restart.sh"
  source = restart.read_text(encoding="utf-8")

  assert source.index("unset AGNOS_VERSION") < source.index("tmux new -s comma")


def test_restart_defers_params_build_to_dependency_aware_launcher() -> None:
  restart = Path(BASEDIR) / "restart.sh"
  source = restart.read_text(encoding="utf-8")

  assert "ensure_params_build.sh" not in source
  assert "launch_openpilot.sh" in source


def test_agnos_ui_failure_never_auto_installs_and_shows_recovery_status() -> None:
  launcher = Path(BASEDIR) / "launch_chffrplus.sh"
  source = launcher.read_text(encoding="utf-8")
  agnos_init = source[source.index("function agnos_init {"):source.index("function start_carrot_recovery {")]

  assert 'python3 "$AGNOS_PY" --swap "$MANIFEST"' not in agnos_init
  assert "$DIR/openpilot/system/hardware/tici/updater" not in source
  assert "for attempt in 1 2 3" in agnos_init
  assert "show_agnos_update_failure" in source
  assert "/data/agnos-updater-ui.log" in source
  assert "--timeout 15 --retries 2 jeepney" in agnos_init
  assert 'rm -f "$AGNOS_UPDATE_CONFIRMATION_FILE"' in agnos_init
  assert "if ! agnos_init; then" in source
  assert source.index("if ! agnos_init; then") < source.index('bash "$DIR/scripts/ensure_params_build.sh"')


def test_agnos_update_ui_dispatch_uses_only_the_selected_device_ui() -> None:
  updater = Path(BASEDIR) / "openpilot/system/ui/updater.py"
  tree = ast.parse(updater.read_text(encoding="utf-8"))
  module_imports = [node for node in tree.body if isinstance(node, (ast.Import, ast.ImportFrom))]
  imported_modules = " ".join(ast.unparse(node) for node in module_imports)

  assert "tici_updater" not in imported_modules
  assert "mici_updater" not in imported_modules
