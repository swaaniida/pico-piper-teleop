#!/usr/bin/env python3
"""RViz2: render REAL PiPER URDF at saved joints, ghost IK robot, and UMI grasp ghost.

Data are read from ~/piper_grasp/captures/latest.  Never opens CAN; no motor commands.
Run with /usr/bin/python3 after sourcing ROS2 Humble and the PiPER workspace.

Markers (in piper_base_link):
  gray: full URDF at latest captured/live joint state
  translucent cyan: full URDF at selected Grasp IK joint goal, if available
  cyan: IK-goal gripper geometry from the loaded PiPER URDF (native URDF coordinates)
  orange: OPTIONAL detached gripper geometry aligned to predicted UMI Grasp Base;
          only meaningful when --gripper-link is the actual Franka-UMI base frame
  red: predicted UMI Grasp Base; blue: predicted base +Z 150 mm (target candidate)
  ORANGE/YELLOW: non-highlighted gray CURRENT gripper Base +Z 183.8517 / 175 mm
  green: original current URDF nominal TCP; magenta: saved IK FK TCP

The orange/yellow markers compare old and new *URDF* TCP offsets, not contact geometry.
The CURRENT-gripper point uses piper_gripper_base +Z and only matches a real
UMI base +Z if the frames have been verified to coincide.
For a correct test, --gripper-link must name a URDF link whose origin truly is
Franka-UMI gripper base. Never align an arbitrary 'tcp' link as if it were UMI base.
"""
import argparse
import json
import math
import subprocess
import sys
import time
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np

BASE_LINK = 'piper_base_link'
JOINTS = [f'piper_joint{i}' for i in range(1, 7)]


def get_json(p):
    if not p.is_file():
        raise FileNotFoundError(f'Missing {p}')
    return json.loads(p.read_text(encoding='utf-8'))


def hom(x):
    T = np.asarray(x, dtype=float)
    if T.shape != (4, 4) or not np.isfinite(T).all() or not np.allclose(T[3], [0, 0, 0, 1]):
        raise ValueError('Invalid 4x4 transform')
    return T


def vec(s, default='0 0 0'):
    x = [float(y) for y in (s or default).split()]
    if len(x) != 3 or not np.isfinite(x).all():
        raise ValueError(f'Invalid 3-vector: {s!r}')
    return np.asarray(x)


def pose(xyz=(0, 0, 0), rpy=(0, 0, 0)):
    r, p, y = rpy
    cr, sr = np.cos(r), np.sin(r)
    cp, sp = np.cos(p), np.sin(p)
    cy, sy = np.cos(y), np.sin(y)
    R = np.array([
        [cy*cp, cy*sp*sr-sy*cr, cy*sp*cr+sy*sr],
        [sy*cp, sy*sp*sr+cy*cr, sy*sp*cr-cy*sr],
        [-sp, cp*sr, cp*cr],
    ])
    T = np.eye(4)
    T[:3, :3] = R
    T[:3, 3] = xyz
    return T


def origin(elem):
    if elem is None:
        return np.eye(4)
    return pose(vec(elem.get('xyz')), vec(elem.get('rpy')))


def joint_rotation(axis, angle):
    a = axis / np.linalg.norm(axis)
    K = np.array([[0, -a[2], a[1]], [a[2], 0, -a[0]], [-a[1], a[0], 0]])
    R = np.eye(3) + math.sin(angle)*K + (1-math.cos(angle))*(K @ K)
    T = np.eye(4)
    T[:3, :3] = R
    return T


def joint_translation(axis, length):
    T = np.eye(4)
    T[:3, 3] = axis * length
    return T


def quat(R):
    """[x,y,z,w] unit quaternion from a rotation matrix."""
    R = np.asarray(R, dtype=float)
    tr = np.trace(R)
    if tr > 0:
        s = math.sqrt(tr+1.0)*2
        q = [(R[2,1]-R[1,2])/s, (R[0,2]-R[2,0])/s,
             (R[1,0]-R[0,1])/s, s/4]
    else:
        i = int(np.argmax(np.diag(R)))
        if i == 0:
            s = math.sqrt(max(0., 1+R[0,0]-R[1,1]-R[2,2]))*2
            q = [s/4, (R[0,1]+R[1,0])/s, (R[0,2]+R[2,0])/s,
                 (R[2,1]-R[1,2])/s]
        elif i == 1:
            s = math.sqrt(max(0., 1+R[1,1]-R[0,0]-R[2,2]))*2
            q = [(R[0,1]+R[1,0])/s, s/4, (R[1,2]+R[2,1])/s,
                 (R[0,2]-R[2,0])/s]
        else:
            s = math.sqrt(max(0., 1+R[2,2]-R[0,0]-R[1,1]))*2
            q = [(R[0,2]+R[2,0])/s, (R[1,2]+R[2,1])/s,
                 s/4, (R[1,0]-R[0,1])/s]
    q = np.asarray(q)
    return q / np.linalg.norm(q)


def pose_message(P, T):
    m = P()
    m.position.x, m.position.y, m.position.z = [float(v) for v in T[:3, 3]]
    m.orientation.x, m.orientation.y, m.orientation.z, m.orientation.w = [float(v) for v in quat(T[:3,:3])]
    return m


class RobotURDF:
    def __init__(self, xml):
        root = ET.fromstring(xml)
        if root.tag != 'robot':
            raise ValueError('robot_description does not contain <robot>')
        self.links = {x.get('name'): x for x in root.findall('link')}
        self.joints = []
        self.children = {}
        child_links = set()
        for node in root.findall('joint'):
            parent = node.find('parent')
            child = node.find('child')
            if parent is None or child is None:
                continue
            pn, cn = parent.get('link'), child.get('link')
            axis = vec(node.find('axis').get('xyz'), '1 0 0') if node.find('axis') is not None else vec('1 0 0')
            mimic = node.find('mimic')
            joint = dict(name=node.get('name'), kind=node.get('type'), parent=pn, child=cn,
                         origin=origin(node.find('origin')), axis=axis, mimic=mimic)
            self.joints.append(joint)
            self.children.setdefault(pn, []).append(joint)
            child_links.add(cn)
        self.roots = [n for n in self.links if n not in child_links]

    def frames(self, q, base=BASE_LINK):
        frames = {}
        def visit(link, T):
            frames[link] = T
            for j in self.children.get(link, []):
                amount = q.get(j['name'], 0.)
                if j['mimic'] is not None:
                    e = j['mimic']
                    amount = (float(e.get('multiplier', '1'))*q.get(e.get('joint'), 0.)
                              + float(e.get('offset', '0')))
                M = j['origin']
                if j['kind'] in ('revolute', 'continuous'):
                    M = M @ joint_rotation(j['axis'], amount)
                elif j['kind'] == 'prismatic':
                    M = M @ joint_translation(j['axis'], amount)
                visit(j['child'], T @ M)
        for n in self.roots:
            visit(n, np.eye(4))
        if base not in frames:
            raise RuntimeError(f'Base link {base} disconnected from URDF roots')
        inv_base = np.linalg.inv(frames[base])
        return {key: inv_base @ value for key, value in frames.items()}

    def subtree(self, link):
        children = [link]
        for j in self.children.get(link, []):
            children.extend(self.subtree(j['child']))
        return children

    def visuals(self, link):
        node = self.links[link]
        for vis in node.findall('visual'):
            geom = vis.find('geometry')
            if geom is None or len(geom) == 0:
                continue
            yield origin(vis.find('origin')), geom[0]


def joint_values_from_state(data):
    names = data.get('joint_names', JOINTS)
    q = data.get('q_capture_estimated_rad')
    if q is None:
        raise ValueError('State JSON lacks q_capture_estimated_rad')
    if isinstance(q, dict):
        return {str(k): float(v) for k, v in q.items()}
    if len(names) != len(q):
        raise ValueError('State joint_names and q_capture_estimated_rad length mismatch')
    return dict(zip(names, map(float, q)))


def get_ik_joint_values(item):
    for field in ('q_goal_rad', 'joint_positions_rad', 'ik_joint_positions_rad', 'solution_rad'):
        if field not in item:
            continue
        q = item[field]
        if isinstance(q, dict):
            return {str(k): float(v) for k, v in q.items()}
        if len(q) == len(JOINTS):
            return dict(zip(JOINTS, map(float, q)))
    return None


def select_candidate(latest, args):
    grasps = get_json(latest/'grasp_result.json')['candidates']
    ikfile = latest/'grasp_ik_results.json'
    successes = []
    if ikfile.exists():
        ik = get_json(ikfile)
        successes = [c for c in ik['candidate_results'] if c.get('ik_success')]
    if args.rank is not None:
        rank = args.rank
    elif successes:
        rank = int(min(successes, key=lambda c: c.get('total_joint_travel_deg', float('inf')))['rank'])
    else:
        rank = 1
    matching = [c for c in grasps if int(c['rank']) == rank]
    if len(matching) != 1:
        raise ValueError(f'Grasp rank {rank} missing or duplicated')
    ik_item = next((c for c in successes if int(c['rank']) == rank), None)
    return rank, matching[0], ik_item


def load_description(node, path, timeout):
    if path:
        if path.suffix == '.xacro':
            return subprocess.check_output(['xacro', str(path)], text=True)
        return path.read_text(encoding='utf-8')
    from std_msgs.msg import String
    from rclpy.qos import QoSProfile, QoSDurabilityPolicy, QoSReliabilityPolicy
    msg = {'description': None}
    qos = QoSProfile(depth=1, durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
                     reliability=QoSReliabilityPolicy.RELIABLE)
    sub = node.create_subscription(String, '/robot_description',
                                   lambda x: msg.__setitem__('description', x.data), qos)
    import rclpy
    deadline = time.monotonic() + timeout
    while msg['description'] is None and time.monotonic() < deadline and rclpy.ok():
        rclpy.spin_once(node, timeout_sec=0.25)
    node.destroy_subscription(sub)
    if msg['description'] is None:
        raise RuntimeError('No /robot_description received. Start MoveIt demo.launch.py, '
                           'or pass --urdf /path/to/expanded.urdf (or .xacro).')
    return msg['description']


class MarkerPainter:
    def __init__(self, base):
        from visualization_msgs.msg import Marker, MarkerArray
        from geometry_msgs.msg import Pose, Point
        self.Marker = Marker
        self.MarkerArray = MarkerArray
        self.Pose = Pose
        self.Point = Point
        self.base = base
        self.array = MarkerArray()
        self.ids = {}

    def new(self, ns, kind):
        m = self.Marker()
        m.header.frame_id = self.base
        m.ns = ns
        m.id = self.ids.get(ns, 0)
        self.ids[ns] = m.id+1
        m.type = kind
        m.action = self.Marker.ADD
        m.pose.orientation.w = 1.
        self.array.markers.append(m)
        return m

    @staticmethod
    def color(m, rgba):
        m.color.r, m.color.g, m.color.b, m.color.a = map(float, rgba)

    def point(self, xyz):
        p = self.Point()
        p.x, p.y, p.z = map(float, xyz)
        return p

    def geometry(self, ns, T, geom, color):
        typ = geom.tag
        if typ == 'mesh':
            mesh = geom.get('filename') or geom.get('url')
            if not mesh:
                return False
            m = self.new(ns, self.Marker.MESH_RESOURCE)
            if mesh.startswith('/'):
                mesh = 'file://' + mesh
            m.mesh_resource = mesh
            m.mesh_use_embedded_materials = False
            dims = vec(geom.get('scale'), '1 1 1')
        elif typ in ('box', 'cylinder', 'sphere'):
            types = {'box': self.Marker.CUBE, 'cylinder': self.Marker.CYLINDER,
                     'sphere': self.Marker.SPHERE}
            m = self.new(ns, types[typ])
            if typ == 'box':
                dims = vec(geom.get('size'))
            elif typ == 'sphere':
                d = 2*float(geom.get('radius'))
                dims = [d,d,d]
            else:
                d = 2*float(geom.get('radius'))
                dims = [d,d,float(geom.get('length'))]
        else:
            return False
        m.pose = pose_message(self.Pose, T)
        m.scale.x, m.scale.y, m.scale.z = map(float, dims)
        self.color(m, color)
        return True

    def robot(self, robot, frames, ns, color, links=None, relative=None, root_pose=None):
        count = 0
        for link in (links if links is not None else robot.links.keys()):
            if link not in frames:
                continue
            T_link = frames[link]
            if relative is not None:
                T_link = root_pose @ relative @ T_link
            for T_visual, geom in robot.visuals(link):
                count += int(self.geometry(ns, T_link @ T_visual, geom, color))
        return count

    def sphere(self, xyz, label, rgba, diameter=0.017):
        T = np.eye(4)
        T[:3,3] = xyz
        m = self.new('frame_points', self.Marker.SPHERE)
        m.pose = pose_message(self.Pose, T)
        m.scale.x = m.scale.y = m.scale.z = diameter
        self.color(m, rgba)
        # No on-screen text labels: keep colored markers only.

    def triad(self, T, label, size=.06):
        origin = T[:3,3]
        for idx, c in enumerate(((1.,.1,.1,1.), (.12,1.,.15,1.), (.12,.3,1.,1.))):
            end = origin + size*T[:3,idx]
            m = self.new(f'axes_{label}', self.Marker.ARROW)
            m.points = [self.point(origin), self.point(end)]
            m.scale.x, m.scale.y, m.scale.z = .003, .007, .012
            self.color(m, c)

    def segment(self, a, b, rgba):
        m = self.new('grasp_offset', self.Marker.LINE_STRIP)
        m.points = [self.point(a), self.point(b)]
        m.scale.x = .004
        self.color(m, rgba)


def rot_deg(T1, T2):
    R = T1[:3,:3].T @ T2[:3,:3]
    return math.degrees(math.acos(float(np.clip((np.trace(R)-1)/2, -1, 1))))


def main():
    a = argparse.ArgumentParser(description=__doc__)
    a.add_argument('--latest', type=Path, default=Path.home()/'piper_grasp/captures/latest')
    a.add_argument('--current-state', type=Path, help='Default: latest/robot_state_live.json if present, otherwise robot_state.json')
    a.add_argument('--rank', type=int, help='Grasp rank. Default: IK success minimum joint travel')
    a.add_argument('--offset-mm', type=float, default=177.,
                   help='Predicted UMI grasp-base marker offset (mm); default 177; independent of physical TCP')
    a.add_argument('--old-tcp-mm', type=float, default=183.851719307, help='Original URDF TCP, defaults to measured 183.851719307 mm')
    a.add_argument('--new-tcp-mm', type=float, default=170., help='New URDF TCP, default 170 mm')
    a.add_argument('--gripper-link', help='URDF link whose origin equals the UMI Gripper Base. Do not guess this frame.')
    a.add_argument('--umi-urdf', type=Path, help='Optional separate UMI gripper URDF/xacro with real mesh geometry, if robot_description lacks it')
    a.add_argument('--tcp-link', default='piper_umi_nominal_tcp', help='Current/IK TCP link in URDF')
    a.add_argument('--urdf', type=Path, help='Expanded URDF or xacro; otherwise subscribe to /robot_description')
    a.add_argument('--description-timeout', type=float, default=8.)
    a.add_argument('--no-full-robot', action='store_true', help='Deprecated alias for --view gripper')
    a.add_argument('--view', choices=('gripper', 'full'), default='gripper',
                   help='gripper: focus on actual URDF fingers at IK goal (default); full: render full arm + fingers')
    args = a.parse_args()
    if not (0 < args.old_tcp_mm < 500 and 0 < args.new_tcp_mm < 500):
        raise ValueError('Old/new TCP offsets must be 0..500 mm')
    if not 0 < args.offset_mm < 500:
        raise ValueError('Offset must be between 0 and 500mm')
    latest = args.latest.expanduser()
    rank, candidate, ik = select_candidate(latest, args)
    fk = get_json(latest/'grasp_base_frame.json')
    T_base_camera = hom(fk['T_base_camera_at_capture'])
    T_cam_grasp = hom(candidate['T_camera_grasp_base'])
    T_grasp = T_base_camera @ T_cam_grasp
    T_off = np.eye(4)
    T_off[2,3] = args.offset_mm/1000.
    T_guess_tip = T_grasp @ T_off

    statepath = args.current_state or (latest/'robot_state_live.json' if (latest/'robot_state_live.json').exists() else latest/'robot_state.json')
    state = get_json(statepath)
    q_current = joint_values_from_state(state)
    missing = [j for j in JOINTS if j not in q_current]
    if missing:
        raise ValueError(f'Current state missing joints: {missing}')
    age_s = time.time()-statepath.stat().st_mtime
    print(f'[DATA] Current joint snapshot: {statepath} (age {age_s:.1f}s)')
    if age_s > 30:
        print('[WARNING] Not live! Refresh with capture_live_piper_state.py first.')
    print(f'[DATA] Selected Grasp rank #{rank}, confidence={candidate["confidence"]:.3f}')

    import rclpy
    from rclpy.node import Node
    from rclpy.qos import QoSProfile, QoSDurabilityPolicy, QoSReliabilityPolicy
    rclpy.init()
    node = Node('visualize_grasp_urdf_rviz')
    try:
        urdf = RobotURDF(load_description(node, args.urdf, args.description_timeout))
        frames_current = urdf.frames(q_current)
        painter = MarkerPainter(BASE_LINK)
        view_full = (args.view == 'full' and not args.no_full_robot)
        gripper_root_in_robot = ('piper_gripper_base' if 'piper_gripper_base' in urdf.links
                                 else next((link for link in urdf.links if 'gripper_base' in link), None))
        gripper_links = urdf.subtree(gripper_root_in_robot) if gripper_root_in_robot else []
        if view_full:
            count_current = painter.robot(urdf, frames_current, 'urdf_current_robot', (.72,.72,.75,.43))
            print(f'[URDF] Current full arm visuals: {count_current}')
        elif gripper_links:
            count_current = painter.robot(urdf, frames_current, 'urdf_current_gripper', (.70,.70,.73,.40),
                                          links=gripper_links)
            print(f'[URDF] Current gripper visuals (gray): {count_current}, root={gripper_root_in_robot}')
        else:
            count_current = 0
            print('[WARNING] No gripper root found in robot URDF; only frame markers can be rendered.')

        # Predicted UMI base + proposed visual offset; independent of saved IK goal.
        painter.sphere(T_grasp[:3,3], f'Grasp #{rank}: UMI base', (1.,.25,.15,1.))
        painter.sphere(T_guess_tip[:3,3], f'PREDICTED UMI base +Z {args.offset_mm:g} mm', (.12,.50,1.,1.), diameter=.014)
        painter.segment(T_grasp[:3,3], T_guess_tip[:3,3], (1.,.8,0.,1.))
        painter.triad(T_grasp, 'grasp_umi_base')
        painter.triad(T_guess_tip, 'grasp_offset_candidate', size=.043)

        # Keep the actual currently configured GraspGen-X IK target visible.
        # Changing the physical URDF TCP to 150mm while keeping the original
        # Target pose remains configured independently of the physical TCP offset.
        T_active_ik_target = T_grasp @ pose((0., 0., .177))
        painter.sphere(T_active_ik_target[:3, 3],
                       'ACTIVE GRASP IK TARGET (UMI base +Z 177mm)',
                       (.98, .10, .75, 1.), diameter=.012)
        painter.segment(T_guess_tip[:3, 3], T_active_ik_target[:3, 3],
                        (.98, .10, .75, 1.))

        # Compare original (~184mm) and CURRENT (170mm) TCP ON THE SAME GRAY GRIPPER.
        # Markers are attached in piper_gripper_base coordinates, not at GraspGen-X base.
        if gripper_root_in_robot and gripper_root_in_robot in frames_current:
            T_root = frames_current[gripper_root_in_robot]
            old_z = args.old_tcp_mm / 1000.0
            new_z = args.new_tcp_mm / 1000.0
            T_old = T_root @ pose((0., 0., old_z))
            T_new = T_root @ pose((0., 0., new_z))
            painter.sphere(T_old[:3, 3],
                           f'OLD TCP +Z {args.old_tcp_mm:g} mm (GRAY gripper)',
                           (1.0, 0.62, 0.06, 1.0), diameter=.013)
            painter.sphere(T_new[:3, 3],
                           f'NEW TCP +Z {args.new_tcp_mm:g} mm (GRAY gripper)',
                           (0.98, 0.93, 0.05, 1.0), diameter=.019)
            painter.triad(T_new, 'new_tcp_on_gray', size=.029)
            painter.segment(T_old[:3, 3], T_new[:3, 3], (1., .95, .15, 1.))
            print(f'[TCP COMPARE / GRAY] OLD {args.old_tcp_mm:g} mm vs NEW '
                  f'{args.new_tcp_mm:g} mm, distance '
                  f'{1000*np.linalg.norm(T_old[:3,3]-T_new[:3,3]):.2f} mm')
        else:
            print('[WARNING] Cannot compare TCPs; piper_gripper_base frame not found.')

        if args.tcp_link in frames_current:
            T_current_tcp = frames_current[args.tcp_link]
            painter.sphere(T_current_tcp[:3,3], 'CURRENT URDF NOMINAL TCP (joint snapshot)', (.13,1.,.40,1.))
            painter.triad(T_current_tcp, 'current_tcp', size=.04)
            if gripper_root_in_robot and gripper_root_in_robot in frames_current:
                T_new = frames_current[gripper_root_in_robot] @ pose((0., 0., args.new_tcp_mm/1000.))
                gap_mm = 1000. * np.linalg.norm(T_new[:3,3] - T_current_tcp[:3,3])
                print(f'[COMPARE] NEW yellow marker vs loaded URDF TCP: {gap_mm:.2f} mm')
                if gap_mm > 0.5:
                    print('[WARNING] /robot_description is likely stale. Restart MoveIt/RViz after rebuilding URDF.')
        else:
            print(f'[WARNING] TCP link {args.tcp_link!r} absent from URDF!')
            print('Available TCP-like links:', [x for x in urdf.links if 'tcp' in x.lower()])
            # Explicit fallback is FK stored at camera capture, NOT current state.
            if 'T_base_tcp_at_capture' in fk:
                T_tcp_capture = hom(fk['T_base_tcp_at_capture'])
                painter.sphere(T_tcp_capture[:3,3], 'CAPTURE TCP (FK JSON, not live)', (.13,1.,.40,1.))
                painter.triad(T_tcp_capture, 'captured_tcp', size=.04)

        ik_q = get_ik_joint_values(ik) if ik else None
        if ik_q:
            frames_ik = urdf.frames(ik_q)
            if view_full:
                count_ghost = painter.robot(urdf, frames_ik, 'urdf_grasp_ik_ghost', (.07,.85,.95,.24))
                print(f'[URDF] IK-goal full robot visuals: {count_ghost}')
            if gripper_links:
                count_goal_jaws = painter.robot(urdf, frames_ik, 'ik_goal_gripper_geometry',
                                                (.00,.89,1.00,.93), links=gripper_links)
                print(f'[URDF] IK-goal gripper geometry (CYAN): {count_goal_jaws} visuals, '
                      f'root={gripper_root_in_robot}')
                T_robot_gripper = frames_ik[gripper_root_in_robot]
                painter.sphere(T_robot_gripper[:3,3], 'PiPER URDF gripper root (IK)',
                               (.15,.90,.95,.98), diameter=.010)
                if args.tcp_link in frames_ik:
                    T_gripper_to_tcp = np.linalg.inv(T_robot_gripper) @ frames_ik[args.tcp_link]
                    xyz_mm = np.round(T_gripper_to_tcp[:3,3]*1000, 1)
                    print(f'[COMPARE] URDF gripper-root -> nominal TCP translation (in gripper root): '
                          f'{xyz_mm.tolist()} mm')
                    print('[NOTE] Do not compare this vector directly to the offset unless '
                          'the gripper-root frame has been verified equal to Franka UMI base.')
            if args.tcp_link in frames_ik:
                T_ik_tcp = frames_ik[args.tcp_link]
                painter.sphere(T_ik_tcp[:3,3], 'IK goal URDF TCP', (1.,.15,.85,1.))
                painter.triad(T_ik_tcp, 'ik_tcp', size=.045)
                print(f'[COMPARE] Existing saved IK URDF TCP vs predicted UMI +Z {args.offset_mm:g} mm point:')
                print(f'           position diff = {1000*np.linalg.norm(T_ik_tcp[:3,3]-T_guess_tip[:3,3]):.2f} mm')
                print(f'           rotation diff = {rot_deg(T_ik_tcp, T_guess_tip):.2f} deg')
        else:
            print('[INFO] No q_goal_rad in successful IK candidate: IK ghost is omitted.')

        # Do NOT silently make up a UMI geometry. Only render genuine URDF meshes.
        gripper_robot = urdf
        gripper_frames = None
        if args.umi_urdf is not None:
            if args.umi_urdf.suffix == '.xacro':
                xml_umi = subprocess.check_output(['xacro', str(args.umi_urdf)], text=True)
            else:
                xml_umi = args.umi_urdf.read_text(encoding='utf-8')
            gripper_robot = RobotURDF(xml_umi)
            print(f'[URDF] Loaded separate UMI model: {args.umi_urdf}')

        gripper_root = args.gripper_link
        if gripper_root is None and 'franka_umi_gripper_base' in gripper_robot.links:
            gripper_root = 'franka_umi_gripper_base'
        if gripper_root is None and args.umi_urdf is not None and len(gripper_robot.roots) == 1:
            gripper_root = gripper_robot.roots[0]
            print(f'[WARNING] Assuming separate UMI URDF root {gripper_root!r} is GraspGen-X Gripper Base.')
            print('          Verify frame origin against CAD before drawing conclusions about offset.')
        if gripper_root:
            if gripper_root in ('piper_gripper_base', 'piper_gripper_link1', 'piper_gripper_link2'):
                print('[UNVERIFIED GEOMETRY ALIGNMENT] Aligning an existing PiPER URDF link to '
                      'GraspGen-X Franka-UMI base for a VISUAL HYPOTHESIS ONLY.')
                print('This is NOT a calibrated UMI base transform; orange mesh placement is '
                      'not physical evidence that the offset is the true grasp center.')
            if gripper_root not in gripper_robot.links:
                raise ValueError(f'--gripper-link {gripper_root!r} absent. Candidate URDF links: '
                                 f'{[x for x in gripper_robot.links if "umi" in x.lower() or "gripper" in x.lower()]}')
            links = gripper_robot.subtree(gripper_root)
            if gripper_robot is urdf:
                gripper_frames = urdf.frames(ik_q if ik_q else q_current)
                T_inv_gripper = np.linalg.inv(gripper_frames[gripper_root])
            else:
                gripper_frames = gripper_robot.frames({}, base=gripper_root)
                T_inv_gripper = np.eye(4)
            count = painter.robot(gripper_robot, gripper_frames, 'umi_mesh_at_grasp_base',
                                  (1.,.50,.10,.82), links=links, relative=T_inv_gripper,
                                  root_pose=T_grasp)
            if count:
                print(f'[URDF] UMI gripper geometry root={gripper_root}: {count} visuals, placed at predicted Grasp Base')
            else:
                print('[WARNING] Gripper root found, but NO renderable URDF visual geometry in its subtree.')
        else:
            print('[INFO] No detached UMI ghost: no verified franka_umi_gripper_base link is available.')
            print('[INFO] The CYAN IK-goal gripper uses actual URDF geometry, so you can compare '
                  f'finger placement to the {args.offset_mm:g}mm blue point without inventing a base alignment.')
            print('          Candidate links:', [x for x in gripper_robot.links if 'umi' in x.lower() or 'gripper' in x.lower()])
            print('          If gripper geometry exists, use --gripper-link ACTUAL_UMI_BASE_LINK.')
            print('          Otherwise provide --umi-urdf /path/to/real_UMI_gripper.urdf (or .xacro).')

        qos = QoSProfile(depth=1, durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
                         reliability=QoSReliabilityPolicy.RELIABLE)
        publisher = node.create_publisher(painter.MarkerArray, '/grasp_urdf_visualization', qos)
        print('\n[RVIZ] Fixed Frame: piper_base_link')
        print('[RVIZ] Add -> By topic -> /grasp_urdf_visualization -> MarkerArray')
        print('[RVIZ] GRIPPER MODE: gray=current URDF gripper, cyan=IK goal URDF gripper')
        print('[RVIZ] Orange=detached UMI/proxy only when explicitly requested via --gripper-link or --umi-urdf')
        print('[RVIZ] To show full robot: rerun with --view full')
        print(f'[RVIZ] GRAY gripper: orange OLD +Z {args.old_tcp_mm:g}mm; yellow NEW +Z {args.new_tcp_mm:g}mm; green=loaded URDF TCP')
        print(f'[RVIZ] Red=predicted UMI base; blue=predicted +Z {args.offset_mm:g}mm')
        print('[RVIZ] Purple/pink = IK goal TCP. Mouse drag to rotate, scroll to zoom.')
        print('[NOTE] Saved IK ghost was computed before the URDF TCP edit: replan before robot execution.')
        print('[SAFETY] TCP comparison is visualization only; no robot commands are sent.')
        print('[SAFETY] No CAN connection or motor commands. Ctrl+C to stop.')
        while rclpy.ok():
            stamp = node.get_clock().now().to_msg()
            for m in painter.array.markers:
                m.header.stamp = stamp
            publisher.publish(painter.array)
            rclpy.spin_once(node, timeout_sec=0.5)
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    try:
        main()
    except KeyboardInterrupt:
        pass
    except Exception as e:
        print(f'[ERROR] {e}', file=sys.stderr)
        raise
