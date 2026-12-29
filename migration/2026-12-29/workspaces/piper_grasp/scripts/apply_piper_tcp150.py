#!/usr/bin/env python3
"""Conservative installer: move piper_umi_nominal_tcp to +Z 0.150m in the source URDF.

- Does not change hardware geometry or send CAN commands.
- Keeps the existing GraspGen-X target offset (+Z 0.177m) intentionally.
- As a result, if original TCP was +0.177m in the SAME gripper-base frame,
  this advances the physical gripper by +27mm in that frame when grasping.
- Refuses to modify an unknown URDF frame relationship. A diagnostic is printed.
- Appends dedicated gripper torque-off after a successful existing torque_off.py.
- Uses backups and atomic writes. Re-running after a successful patch is safe.

Run --inspect to review. Run --apply to make changes.
"""
import argparse
import ast
import os
import re
import shutil
import sys
import tempfile
from datetime import datetime
from pathlib import Path

ROOT = Path.home() / 'piper_grasp'
WS = Path.home() / 'piper_ros2_ws'
TARGET = 'piper_umi_nominal_tcp'
BASE = 'piper_gripper_base'
STAMP = datetime.now().strftime('%Y%m%d_%H%M%S')
JOINT_PATTERN = re.compile(r'<joint\b[^>]*>.*?</joint\s*>', re.DOTALL)
CHILD_PATTERN = re.compile(r'<child\s+link\s*=\s*["\']' + re.escape(TARGET) + r'["\']\s*/?>')
PARENT_PATTERN = re.compile(r'<parent\s+link\s*=\s*["\']([^"\']+)["\']\s*/?>')
ORIGIN_PATTERN = re.compile(r'(<origin\b[^>]*\bxyz\s*=\s*["\'])([^"\']+)(["\'])', re.DOTALL)
JOINT_KIND_PATTERN = re.compile(r'\btype\s*=\s*["\']([^"\']+)["\']')


def atomic_write(path, data):
    tmp = path.with_name(path.name + '.tmp_tcp150')
    tmp.write_text(data)
    os.chmod(tmp, path.stat().st_mode)
    os.replace(tmp, path)


def back_up(path):
    bp = path.with_name(path.name + '.before_tcp150_' + STAMP)
    shutil.copy2(path, bp)
    print(f'[BACKUP] {bp}')


def discover_joint():
    if not WS.exists():
        raise RuntimeError(f'Missing ROS workspace: {WS}')
    candidates = []
    mentions = []
    for p in (WS/'src').rglob('*'):
        if not p.is_file() or not (p.name.endswith('.urdf') or p.name.endswith('.xacro') or p.name.endswith('.urdf.xacro')):
            continue
        try:
            s = p.read_text()
        except (OSError, UnicodeError):
            continue
        if TARGET not in s:
            continue
        mentions.append(p)
        for m in JOINT_PATTERN.finditer(s):
            if CHILD_PATTERN.search(m.group(0)):
                candidates.append((p, s, m))
    return candidates, mentions


def configure_geometry(inspect_only):
    matches, mentions = discover_joint()
    print(f'[URDF] Files mentioning {TARGET}:')
    for p in mentions:
        print('   ', p)
    if len(matches) != 1:
        raise RuntimeError(f'Expected EXACTLY ONE fixed joint with child={TARGET} in ROS source; found {len(matches)}. '
                           'Cannot infer the 150mm TCP transform safely.')
    p, full, m = matches[0]
    joint = m.group(0)
    parent = PARENT_PATTERN.search(joint)
    kind = JOINT_KIND_PATTERN.search(joint[:joint.find('>')+1])
    origin = ORIGIN_PATTERN.search(joint)
    print(f'[URDF] TCP definition: {p}')
    print(joint[:750])
    if not parent or parent.group(1) != BASE or not kind or kind.group(1) != 'fixed' or not origin:
        raise RuntimeError(f'TCP frame is NOT a direct fixed child of {BASE}. '
                           'Refusing to write a guessed 150mm offset.')
    try:
        xyz = list(map(float, origin.group(2).split()))
    except ValueError as e:
        raise RuntimeError('TCP origin uses xacro expressions; needs explicit numeric geometry check') from e
    if len(xyz) != 3 or abs(xyz[0]) > 0.00001 or abs(xyz[1]) > 0.00001:
        raise RuntimeError('TCP has non-zero X/Y origin; changing only Z may not mean UMI-base +Z.')
    rpy = re.search(r'\brpy\s*=\s*["\']([^"\']+)["\']', joint)
    if rpy:
        try:
            rotations = list(map(float, rpy.group(1).split()))
        except ValueError:
            raise RuntimeError('TCP has expression-based orientation. Inspect manually.')
        if len(rotations) != 3 or any(abs(a) > 1e-6 for a in rotations):
            raise RuntimeError('TCP local axes differ from gripper base; do not assume +Z.')
    z = xyz[2]
    print(f'[URDF] Detected {BASE} -> {TARGET} = (0, 0, {z:.6f})m')
    if abs(z - 0.150) < 1e-6:
        print('[URDF] Already set to 150mm, no change.')
        return False
    if abs(z - 0.177) > 1e-4:
        raise RuntimeError(f'Current TCP Z = {1000*z:.2f}mm, NOT 177mm. '
                           'Do not overwrite until the actual frame chain is confirmed.')
    if inspect_only:
        print('[DRY RUN] Would change 177mm -> 150mm, without changing GraspGen-X target.')
        return True
    new_joint = joint[:origin.start(2)] + '0 0 0.150' + joint[origin.end(2):]
    new_src = full[:m.start()] + new_joint + full[m.end():]
    back_up(p)
    atomic_write(p, new_src)
    print(f'[UPDATED] TCP URDF source: {p} (+Z 150mm)')
    return True


def gripper_off_integration(inspect_only):
    off = ROOT/'scripts/torque_off.py'
    if not off.exists():
        raise RuntimeError(f'Missing {off}. Cannot modify existing torque-off workflow.')
    s = off.read_text()
    try:
        ast.parse(s)
    except SyntaxError as e:
        raise RuntimeError(f'Existing torque_off.py invalid Python: {e}')
    token = '# PiPER_GRIPPER_TORQUE_OFF_INTEGRATION_V1'
    if token in s:
        print('[TORQUE] Existing torque_off.py already calls gripper_torque_off.py')
        return
    if re.search(r'\b(exec\s*\(|os\._exit\s*\(|sys\.exit\s*\(|raise\s+SystemExit)', s):
        raise RuntimeError('torque_off.py contains explicit termination; cannot safely append a post-hook.')
    suffix = '''\n\n''' + token + '''\n# Only reached after the original arm torque-off code completes successfully.\nimport subprocess as _subprocess_tcp150\nimport sys as _sys_tcp150\nfrom pathlib import Path as _Path_tcp150\n_subprocess_tcp150.run(\n    [_sys_tcp150.executable, str(_Path_tcp150(__file__).with_name('gripper_torque_off.py')), '--disable'],\n    check=True,\n)\n'''
    if inspect_only:
        print('[DRY RUN] Would add verified gripper motor OFF after torque_off.py.')
        return
    script = ROOT/'scripts/gripper_torque_off.py'
    if not script.exists():
        raise RuntimeError(f'Missing {script}. Copy gripper_torque_off.py there first.')
    back_up(off)
    atomic_write(off, s + suffix)
    print(f'[UPDATED] Torque OFF script: {off}')


def patch_return(inspect_only):
    ret = ROOT/'scripts/return_piper.sh'
    if not ret.exists():
        raise RuntimeError(f'Missing {ret}')
    s = ret.read_text()
    if 'PiPER_GRIPPER_RETURN_TORQUE_OFF_V1' in s:
        print('[RETURN] Already patched for verified return + torque off.')
        return
    if 'torque_off.py' in s:
        print('[RETURN] Calls torque_off.py; new gripper post-hook will also be called.')
        return
    if 'execute_return.py' not in s:
        raise RuntimeError('Unknown return_piper.sh layout. Refusing to add torque-off blindly.')
    if 'set -e' not in s and 'set -o errexit' not in s:
        raise RuntimeError('Return wrapper does not use bash errexit; refusing to add torque off on possible failure.')
    # `exec` would prevent the code following it from ever running.
    normalized = re.sub(r'\bexec(?=\s+["\']?\$ROOT/\.venv/bin/python)', '', s)
    normalized = re.sub(r'\bexec(?=\s+["\']?\$PY["\']?)', '', normalized)
    if re.search(r'\bexec\s+', normalized):
        raise RuntimeError('Unrecognized exec in return_piper.sh; could bypass appended torque-off checks.')
    suffix = r'''

# PiPER_GRIPPER_RETURN_TORQUE_OFF_V1
# The following steps execute only if existing return completed successfully (set -e).
ROOT="$HOME/piper_grasp"
"$ROOT/.venv/bin/python" -u "$ROOT/scripts/capture_live_piper_state.py"
"$ROOT/.venv/bin/python" - <<'PY_RETURN_VERIFY_150'
import json, math
from pathlib import Path
home = Path.home() / 'piper_grasp'
config = json.loads((home / 'config/robot_poses.json').read_text())
park = config.get('park')
if not park or not park.get('verified_on_real_robot', False):
    raise RuntimeError('No verified Park configuration; NOT disabling motors')
state = json.loads((home / 'captures/latest/robot_state_live.json').read_text())
q = state.get('q_capture_estimated_rad')
if not isinstance(q, list) or len(q) != 6:
    raise RuntimeError('Missing fresh robot joints; NOT disabling motors')
actual = [math.degrees(float(x)) for x in q]
goal = [float(x) for x in park['joints_deg']]
error = max(abs(a-b) for a, b in zip(actual, goal))
print(f'[RETURN VERIFY] max joint error {error:.3f} deg')
if error > 1.0:
    raise RuntimeError('Park pose verification failed; NOT disabling motors')
PY_RETURN_VERIFY_150
"$ROOT/.venv/bin/python" -u "$ROOT/scripts/torque_off.py"
echo '[RETURN] Arm + gripper torque-off sequence completed.'
'''
    if inspect_only:
        print('[DRY RUN] Would append verified Park check -> torque_off.py to return_piper.sh')
        return
    back_up(ret)
    atomic_write(ret, normalized + suffix)
    print(f'[UPDATED] Return pipeline: {ret}')


def audit_grasp_target():
    print('[GRASP] These source files still need to be checked for the separate 177mm target offset:')
    files = [ROOT/'scripts'/n for n in ('infer_graspgenx_remote.py', 'compute_captured_grasp_fk.py',
                    'check_grasp_candidates.py', 'plan_live_grasp.py', 'execute_grasp_real.py')]
    found = 0
    for p in files:
        if p.exists():
            lines = p.read_text(errors='replace').splitlines()
            for i, line in enumerate(lines, start=1):
                if re.search(r'(?<![0-9])0\.177(?![0-9])|\b177\s*mm\b', line, re.I):
                    print(f'    {p.name}:{i}  {line.strip()[:150]}')
                    found += 1
    if not found:
        print('    No 0.177 literal found in selected files (might be configured elsewhere).')
    print('[IMPORTANT] Deliberately NOT replacing the GraspGen-X target offset: '
          'changing both offsets can cancel the actual gripper displacement.')


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    mode = ap.add_mutually_exclusive_group(required=True)
    mode.add_argument('--inspect', action='store_true')
    mode.add_argument('--apply', action='store_true')
    args = ap.parse_args()
    inspect = not args.apply
    print('[MODE]', 'READ ONLY INSPECTION' if inspect else 'APPLY WITH BACKUPS')
    # Stage zero: validate every prerequisite BEFORE ANY edit.
    configure_geometry(True)
    gripper_off_integration(True)
    patch_return(True)
    if not inspect:
        configure_geometry(False)
        gripper_off_integration(False)
        patch_return(False)
    audit_grasp_target()
    print('[NEXT] Rebuild the package defining the URDF and restart MoveIt/RViz before planning anew.')
    print('[NEXT] Old grasp IK results and trajectories must NOT be executed after TCP change.')


if __name__ == '__main__':
    try:
        main()
    except Exception as e:
        print(f'[STOP] {e}', file=sys.stderr)
        sys.exit(1)
