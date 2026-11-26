import os
import sys

HEADER = """<?xml version="1.0"?>
<sdf version="1.9">
  <world name="{name}">
    <physics name="1ms" type="ignored">
      <max_step_size>0.001</max_step_size>
      <real_time_factor>1.0</real_time_factor>
    </physics>
    <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
    <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
    <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
    <plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors">
      <render_engine>ogre2</render_engine>
    </plugin>
    <plugin filename="gz-sim-imu-system" name="gz::sim::systems::Imu"/>
    <plugin filename="gz-sim-contact-system" name="gz::sim::systems::Contact"/>
    <scene>
      <ambient>0.6 0.6 0.6 1</ambient>
      <background>0.8 0.8 0.8 1</background>
      <shadows>false</shadows>
    </scene>
    <light type="directional" name="sun">
      <cast_shadows>false</cast_shadows>
      <pose>0 0 10 0 0 0</pose>
      <diffuse>0.9 0.9 0.9 1</diffuse>
      <direction>-0.5 0.1 -0.9</direction>
    </light>
    <gui fullscreen="0">
      <camera name="user_camera">
        <pose>0 0 9 0 1.5707 0</pose>
      </camera>
    </gui>
    <model name="ground_plane">
      <static>true</static>
      <link name="link">
        <collision name="collision">
          <geometry><plane><normal>0 0 1</normal><size>20 20</size></plane></geometry>
        </collision>
        <visual name="visual">
          <geometry><plane><normal>0 0 1</normal><size>20 20</size></plane></geometry>
          <material><ambient>0.7 0.7 0.7 1</ambient><diffuse>0.7 0.7 0.7 1</diffuse></material>
        </visual>
      </link>
    </model>
"""

FOOTER = """  </world>
</sdf>
"""

BOX = """    <model name="{name}">
      <static>true</static>
      <pose>{x} {y} {h2} 0 0 {yaw}</pose>
      <link name="link">
        <collision name="collision"><geometry><box><size>{sx} {sy} {h}</size></box></geometry></collision>
        <visual name="visual">
          <geometry><box><size>{sx} {sy} {h}</size></box></geometry>
          <material><ambient>{c}</ambient><diffuse>{c}</diffuse></material>
        </visual>
      </link>
    </model>
"""

CYL = """    <model name="{name}">
      <static>true</static>
      <pose>{x} {y} {h2} 0 0 0</pose>
      <link name="link">
        <collision name="collision"><geometry><cylinder><radius>{r}</radius><length>{h}</length></cylinder></geometry></collision>
        <visual name="visual">
          <geometry><cylinder><radius>{r}</radius><length>{h}</length></cylinder></geometry>
          <material><ambient>0.8 0.3 0.2 1</ambient><diffuse>0.8 0.3 0.2 1</diffuse></material>
        </visual>
      </link>
    </model>
"""

MARK = """    <model name="{name}">
      <static>true</static>
      <pose>{x} {y} 0.6 0 0 0</pose>
      <link name="link">
        <visual name="visual">
          <geometry><sphere><radius>0.08</radius></sphere></geometry>
          <material><ambient>{c}</ambient><diffuse>{c}</diffuse></material>
        </visual>
      </link>
    </model>
"""

WALL_C = '0.4 0.4 0.5 1'
H = 0.5


def box(name, x, y, sx, sy, yaw=0.0, c=WALL_C, h=H):
    return BOX.format(name=name, x=x, y=y, sx=sx, sy=sy, h=h, h2=h / 2, yaw=yaw, c=c)


def cyl(name, x, y, r=0.15):
    return CYL.format(name=name, x=x, y=y, r=r, h=H, h2=H / 2)


def seg(name, x1, y1, x2, y2, t=0.06, h=H, c=WALL_C):
    import math
    return box(name, (x1 + x2) / 2, (y1 + y2) / 2, math.hypot(x2 - x1, y2 - y1) + t, t,
               yaw=math.atan2(y2 - y1, x2 - x1), c=c, h=h)


def table(name, x, y, sx, sy, top=0.72, leg=0.04):
    c = '0.6 0.45 0.3 1'
    out = box(name + '_top', x, y, sx, sy, c=c, h=0.03).replace(
        f'<pose>{x} {y} 0.015 ', f'<pose>{x} {y} {top} ')
    for i, (dx, dy) in enumerate([(1, 1), (1, -1), (-1, 1), (-1, -1)]):
        out += box(f'{name}_leg{i}', x + dx * (sx / 2 - leg), y + dy * (sy / 2 - leg),
                   leg, leg, c=c, h=top)
    return out


OFFICE_WALLS = [
    (-3.30, 2.00, 3.14, 2.00), (-3.30, -2.28, -3.30, 2.00), (3.14, -2.28, 3.14, 2.00),
    (-3.30, -2.28, -2.17, -2.28), (-1.32, -2.28, 3.14, -2.28),
    (-3.30, 1.30, -2.78, 1.30), (-3.30, 1.30, -3.30, 0.48),
    (-2.28, 1.30, -1.80, 1.30),
    (-1.52, 1.30, -1.08, 1.30), (-1.08, 1.30, -1.08, 2.00),
    (-0.48, 1.30, 0.00, 1.30),
    (0.70, 2.00, 0.70, 0.58), (1.06, 2.00, 1.06, 0.58),
    (-0.02, 0.60, -0.02, 0.24), (-0.02, 0.24, 1.82, 0.24),
    (-1.68, 0.60, -1.68, -0.44), (-2.04, -0.44, -1.68, -0.44),
    (-2.17, -1.88, -2.17, -2.28), (-3.30, -1.88, -2.17, -1.88),
]


def office():
    out = ''.join(seg(f'wall_{i}', *w) for i, w in enumerate(OFFICE_WALLS))
    cab = '0.35 0.55 0.75 1'
    out += box('cabinet_bl', -2.75, -2.06, 1.0, 0.36, c=cab, h=1.0)
    out += box('cabinet_left', -3.13, -1.25, 0.26, 0.9, c=cab, h=1.0)
    out += box('cabinet_tr', 2.80, 1.75, 0.6, 0.4, c=cab, h=1.0)
    out += box('bed', -2.44, 0.04, 1.5, 0.9, c='0.8 0.75 0.6 1', h=0.45)
    out += table('desk', 2.74, -0.37, 0.7, 0.95)
    return out


SEGMENTS = {
    '0': 'abcdef', '1': 'bc', '2': 'abged', '3': 'abgcd', '4': 'fgbc',
    '5': 'afgcd', '6': 'afgedc', '7': 'abc', '8': 'abcdefg', '9': 'abfgcd',
}


def label(name, text, x, y, z=0.62, w=0.16, h=0.3, t=0.04, gap=0.24, c='0.75 0.1 0.1 1'):
    geo = {
        'a': (0, h / 2, w, t), 'd': (0, -h / 2, w, t), 'g': (0, 0, w, t),
        'b': (w / 2, h / 4, t, h / 2), 'c': (w / 2, -h / 4, t, h / 2),
        'e': (-w / 2, -h / 4, t, h / 2), 'f': (-w / 2, h / 4, t, h / 2),
    }
    visuals = ''
    for k, ch in enumerate(text):
        ox = (k - (len(text) - 1) / 2) * gap
        for sname in SEGMENTS[ch]:
            sx, sy, lx, ly = geo[sname]
            visuals += (f'        <visual name="d{k}{sname}"><pose>{round(ox + sx, 3)} {round(sy, 3)} 0 0 0 0</pose>'
                        f'<geometry><box><size>{lx} {ly} 0.01</size></box></geometry>'
                        f'<material><ambient>{c}</ambient><diffuse>{c}</diffuse></material></visual>' + chr(10))
    return (f'    <model name="{name}"><static>true</static>'
            f'<pose>{round(x, 3)} {round(y, 3)} {z} 0 0 0</pose><link name="link">' + chr(10)
            + visuals + '      </link></model>' + chr(10))


def topo():
    import importlib.util
    spec = importlib.util.spec_from_file_location(
        'topo_map', os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'tb3_nav_eval', 'topo_map.py'))
    tm = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(tm)
    out = ''
    for i, (x1, y1, x2, y2) in enumerate(tm.WALLS):
        out += seg(f'wall_{i}', *tm.to_world(x1, y1), *tm.to_world(x2, y2), t=0.08)
    for i, (x1, y1, x2, y2) in enumerate(tm.DOORS):
        out += seg(f'door_{i}', *tm.to_world(x1, y1), *tm.to_world(x2, y2), t=0.04,
                   c='0.25 0.2 0.15 1', h=0.8)
    import math
    for i, (x1, y1, x2, y2, deg) in enumerate(tm.FURNITURE):
        cx, cy = tm.to_world((x1 + x2) / 2, (y1 + y2) / 2)
        out += box(f'cabinet_{i}', round(cx, 3), round(cy, 3), round((x2 - x1) * tm.SCALE, 3),
                   round((y2 - y1) * tm.SCALE, 3), yaw=round(math.radians(deg), 3),
                   c='0.35 0.55 0.75 1', h=1.0)
    for n in tm.NODES:
        x, y = tm.node_xy(n)
        out += MARK.format(name=f'node_{n}', x=round(x, 3), y=round(y, 3), c='0.9 0.9 0.2 1').replace(
            '<sphere><radius>0.08</radius></sphere>', '<sphere><radius>0.06</radius></sphere>')
        out += label(f'label_{n}', str(n), x + 0.12 + 0.12 * len(str(n)), y + 0.25)
    return out


def house():
    return ('    <include><uri>model://turtlebot3_house</uri><name>turtlebot3_house</name>'
            '<static>true</static><pose>0 0 0 0 0 0</pose></include>' + chr(10))


def maze():
    with open(os.path.join(os.path.dirname(os.path.abspath(__file__)), 'tb4_maze.sdf')) as f:
        src = f.read()
    start = src.index("<model name='border'>")
    end = src.rindex('</model>', start, src.index('</world>')) + len('</model>')
    return '        ' + src[start:end] + chr(10)


def arena(half=3.0, t=0.1):
    L = 2 * half + t
    return (box('wall_n', 0, half, L, t) + box('wall_s', 0, -half, L, t)
            + box('wall_e', half, 0, t, L) + box('wall_w', -half, 0, t, L))


def markers(start, goal):
    return (MARK.format(name='start_marker', x=start[0], y=start[1], c='0.2 0.4 0.9 1')
            + MARK.format(name='goal_marker', x=goal[0], y=goal[1], c='0.1 0.8 0.2 1'))


WORLDS = {
    'open': ((-2.0, -2.0), (2.0, 2.0), ''),
    'cluttered': ((-2.0, -2.0), (2.0, 2.0), ''.join([
        cyl('obs_1', -1.0, -1.0), cyl('obs_2', 0.0, -1.6), cyl('obs_3', 1.0, -0.6),
        cyl('obs_4', -0.6, 0.5), cyl('obs_5', 0.9, 1.0), cyl('obs_6', 1.9, 0.4),
        cyl('obs_7', -1.6, 1.2), cyl('obs_8', 0.2, 0.0, 0.2), cyl('obs_9', 1.2, 2.1),
        box('block_1', -1.8, -0.2, 0.6, 0.3, c='0.3 0.6 0.8 1'),
        box('block_2', 0.4, 1.9, 0.3, 0.8, c='0.3 0.6 0.8 1'),
    ])),
    'lowwall': ((-2.0, 0.0), (2.0, 0.0), ''.join([
        box('low_wall', 0.0, 0.0, 0.1, 2.0, c='0.9 0.6 0.1 1', h=0.10),
        box('tall_wall', 0.0, 2.0, 0.1, 1.9),
        box('tall_wall_2', 0.0, -2.0, 0.1, 1.9),
    ])),
    'office': ((2.2, -1.5), (-0.6, 1.65), None),
    'topo': ((0.0, -3.48), (-8.36, 2.02), None),
    'house': ((-2.0, -0.5), (1.25, 1.9), None),
    'maze': ((0.0, 0.0), (5.0, -7.0), None),
    'trap': ((-2.0, 0.0), (2.0, 0.0), ''.join([
        box('trap_back', 0.5, 0.0, 0.1, 2.1),
        box('trap_left', -0.15, 1.0, 1.4, 0.1),
        box('trap_right', -0.15, -1.0, 1.4, 0.1),
    ])),
}


def main(out_dir):
    os.makedirs(out_dir, exist_ok=True)
    for name, (start, goal, body) in WORLDS.items():
        walls = {'office': office, 'topo': topo, 'house': house, 'maze': maze}.get(name, lambda: arena() + body)()
        sdf = HEADER.format(name=name) + walls + ('' if name == 'topo' else markers(start, goal)) + FOOTER
        with open(os.path.join(out_dir, f'{name}.sdf'), 'w') as f:
            f.write(sdf)


if __name__ == '__main__':
    main(sys.argv[1] if len(sys.argv) > 1 else os.path.join(os.path.dirname(__file__), '..', 'worlds'))
