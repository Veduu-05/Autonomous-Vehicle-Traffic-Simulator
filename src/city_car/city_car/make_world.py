"""Builds the Webots worlds from maps.py:
    python3 -m city_car.make_world worlds
    CITY_MAP=town python3 -m city_car.make_world worlds
"""
import math
import os
import sys

from city_car.city_map import EDGES, LAMP_Z, LANE, LIGHTS, NODES, START, light_xy
from city_car.maps import CITY, MAP, N, W
from city_car.vision import CAM_X, CAM_Z, HEIGHT, HFOV, PITCH, WIDTH

PEDESTRIAN = ('https://raw.githubusercontent.com/cyberbotics/webots/R2025a/'
              'projects/humans/pedestrian/protos/Pedestrian.proto')


def look(colour, glow=None, name=''):
    r, g, b = colour
    glow = f' emissiveColor {glow[0]} {glow[1]} {glow[2]}' if glow else ''
    return (f'{name}PBRAppearance {{ baseColor {r} {g} {b} roughness 1 metalness 0{glow} }}')


def box(x, y, z, sx, sy, sz, colour, glow=None):
    return (f'Pose {{ translation {x:g} {y:g} {z:g} children [ Shape {{ appearance {look(colour, glow)} '
            f'geometry Box {{ size {sx:g} {sy:g} {sz:g} }} }} ] }}\n')


def solid(name, x, y, sx, sy, sz, colour):
    return (f'Solid {{ translation {x:g} {y:g} {sz / 2:g} name "{name}" children [ DEF B_{name} Shape {{ '
            f'appearance {look(colour)} geometry Box {{ size {sx:g} {sy:g} {sz:g} }} }} ] '
            f'boundingObject Box {{ size {sx:g} {sy:g} {sz:g} }} }}\n')


def roads():
    out = 'Solid { name "roads" children [\n'
    grey, white, yellow = (0.12, 0.12, 0.13), (0.9, 0.9, 0.9), (0.9, 0.7, 0)
    for x, y in NODES.values():
        out += box(x, y, 0.005, 8, 8, 0.01, grey)
    for a, b in EDGES:
        (x1, y1), (x2, y2) = NODES[a], NODES[b]
        x, y, length = (x1 + x2) / 2, (y1 + y2) / 2, math.dist((x1, y1), (x2, y2)) - 8
        along = (length, 0) if y1 == y2 else (0, length)

        def strip(offset, width, z, colour, glow=None):
            if y1 == y2:
                return box(x, y + offset, z, along[0], width, 0.01, colour, glow)
            return box(x + offset, y, z, width, along[1], 0.01, colour, glow)
        out += strip(0, 8, 0.005, grey)
        out += strip(0, 0.15, 0.012, yellow, (0.6, 0.45, 0))
        out += strip(3.85, 0.15, 0.012, white, (0.6, 0.6, 0.6)) + strip(-3.85, 0.15, 0.012, white, (0.6, 0.6, 0.6))
    for junction, h in LIGHTS:       # stop lines
        jx, jy = NODES[junction]
        c, s = round(math.cos(h)), round(math.sin(h))
        x, y = jx - 4.8 * c - LANE * s, jy - 4.8 * s + LANE * c
        out += box(x, y, 0.013, 0.3 if c else 3.4, 3.4 if c else 0.3, 0.01, white)
    for x, y in ((x, (y0 + y1) / 2) for x, y0, y1, _ in MAP.CROSSINGS):      # zebra crossings
        for k in (-3, -1, 1, 3):
            out += box(x, y + k, 0.0115, 2, 0.6, 0.01, (0.5, 0.5, 0.5))
    return out + '] }\n'


def lights():
    out = ''
    for i, (junction, h) in enumerate(LIGHTS):
        x, y = light_xy(junction, h)
        lamps = ''
        for c, z in LAMP_Z.items():
            lamps += (f'Pose {{ translation -0.18 0 {z} children [ Shape {{ appearance '
                      f'{look((0.05, 0.05, 0.05), (0, 0, 0), f"DEF LAMP{i}_{c} ")} '
                      f'geometry Sphere {{ radius 0.22 }} }} ] }}\n')
        out += (f'Solid {{ translation {x:g} {y:g} 0 rotation 0 0 1 {h:.4f} name "light{i}" children [\n'
                + box(0, 0, 1.0, 0.12, 0.12, 2.0, (0.3, 0.3, 0.3))
                + box(0, 0, 2.9, 0.25, 0.6, 1.7, (0.03, 0.03, 0.03)) + lamps
                + '] boundingObject Pose { translation 0 0 1 children [ Box { size 0.12 0.12 2 } ] } }\n')
    return out


def wheel(name, x, y, front):
    tyre = ('Pose { rotation 1 0 0 1.5708 children [ %s ] }')
    shape = (f'Shape {{ appearance {look((0.03, 0.03, 0.03))} geometry Cylinder {{ radius 0.3 height 0.2 }} }}')
    end = (f'endPoint Solid {{ translation {x} {y} 0 name "wheel_{name}" children [ {tyre % shape} ] '
           f'boundingObject {tyre % "Cylinder { radius 0.3 height 0.2 }"} '
           'physics Physics { density -1 mass 12 } }')
    if front:
        return (f'Hinge2Joint {{ jointParameters HingeJointParameters {{ axis 0 0 1 anchor {x} {y} 0 }} '
                'jointParameters2 JointParameters { axis 0 1 0 } '
                f'device [ RotationalMotor {{ name "steer_{name[6:]}" maxVelocity 2 maxTorque 500 '
                f'minPosition -0.9 maxPosition 0.9 }} ] {end} }}\n')
    return (f'HingeJoint {{ jointParameters HingeJointParameters {{ axis 0 1 0 anchor {x} {y} 0 }} '
            f'device [ RotationalMotor {{ name "drive_{name[5:]}" maxVelocity 40 maxTorque 400 }} ] {end} }}\n')


def car():
    """Origin: middle of the rear axle, 0.3 m above the ground."""
    a, b, along = START
    x, y = NODES[a][0] + along, NODES[a][1] + LANE
    return (f'DEF CAR Robot {{ translation {x:g} {y:g} 0.32 name "car" controller "<extern>" supervisor FALSE children [\n'
            + box(0.8, 0, 0.2, 2.4, 0.8, 0.4, (0.1, 0.25, 0.8)) + box(0.5, 0, 0.5, 1.2, 0.75, 0.3, (0.7, 0.8, 0.9))
            + wheel('rear_left', 0, 0.55, False) + wheel('rear_right', 0, -0.55, False)
            + wheel('front_left', 1.6, 0.55, True) + wheel('front_right', 1.6, -0.55, True)
            + f'Camera {{ translation {CAM_X} 0 {CAM_Z - 0.3:g} rotation 0 1 0 {PITCH} name "camera" '
              f'fieldOfView {HFOV} width {WIDTH} height {HEIGHT} near 0.3 }}\n'
            + 'Lidar { translation 2.05 0 0.25 name "lidar" fieldOfView 3.14 horizontalResolution 361 '
              'numberOfLayers 1 near 0.1 minRange 0.2 maxRange 32 }\n'
            + 'GPS { name "gps" }\nInertialUnit { name "imu" }\n'
            + 'TouchSensor { translation 0.8 0 0.25 name "bumper" type "bumper" '
              'boundingObject Box { size 2.46 0.86 0.3 } physics Physics { density -1 mass 0.1 } }\n'
            + '] boundingObject Pose { translation 0.8 0 0.2 children [ Box { size 2.4 0.8 0.4 } ] } '
              'physics Physics { density -1 mass 300 centerOfMass [ 0.8 0 0 ] } }\n')


def vehicle(name, x, y, yaw, colour):
    return (f'DEF {name} Solid {{ translation {x:g} {y:g} 0 rotation 0 0 1 {yaw:.4f} name "{name}" children [\n'
            + box(0, 0, 0.6, 3.6, 1.5, 0.7, colour) + box(-0.2, 0, 1.15, 1.9, 1.3, 0.5, (0.2, 0.2, 0.25))
            + '] boundingObject Pose { translation 0 0 0.6 children [ Box { size 3.6 1.5 0.7 } ] } }\n')


def cow(name, x, y, yaw):
    hide, dark = (0.75, 0.68, 0.58), (0.25, 0.18, 0.14)
    legs = ''.join(box(fx, fy, 0.3, 0.14, 0.14, 0.6, dark) for fx in (-0.6, 0.6) for fy in (-0.2, 0.2))
    # The belly is at 0.45 m, so the distance sensor (0.55 m high) sees the body
    return (f'DEF {name} Solid {{ translation {x:g} {y:g} 0 rotation 0 0 1 {yaw:.4f} name "{name}" children [\n'
            + box(0, 0, 0.85, 1.6, 0.65, 0.8, hide) + box(1.0, 0, 1.25, 0.5, 0.3, 0.35, hide)
            + box(0.95, 0, 1.5, 0.08, 0.6, 0.08, dark) + legs
            + '] boundingObject Pose { translation 0 0 0.65 children [ Box { size 1.6 0.65 1.3 } ] } }\n')


def person(name, x, y, yaw):
    return (f'DEF {name} Pedestrian {{ translation {x:g} {y:g} 1.27 rotation 0 0 1 {yaw:.4f} name "{name}" '
            'controllerArgs [ ] enableBoundingObject TRUE }\n')


def world(kind):
    sky, sun = {'': ((0.5, 0.7, 0.95), 2.0), '_fog': ((0.7, 0.7, 0.72), 1.3),
                '_night': ((0.02, 0.02, 0.06), 0.25)}[kind]
    x0, y0 = NODES[START[0]][0] + START[2], NODES[START[0]][1] + LANE
    gx, gy = MAP.GROUND
    out = '#VRML_SIM R2025a utf8\n' + f'EXTERNPROTO "{PEDESTRIAN}"\n'
    out += 'WorldInfo { title "Virtual city" basicTimeStep 20 FPS 20 }\n'
    out += 'Viewpoint { orientation -0.2844 0.4201 0.8618 1.3318 position %g %g 60 follow "car" }\n' % (x0, y0 - 52)
    out += 'Background { skyColor [ %g %g %g ] luminosity 0.8 }\n' % sky
    out += f'DirectionalLight {{ direction 0.4 0.3 -1 intensity {sun} ambientIntensity {sun / 3:g} castShadows FALSE }}\n'
    if kind == '_fog':
        out += 'Fog { color 0.7 0.7 0.72 visibilityRange 70 }\n'
    out += ('Solid { name "ground" children [ Pose { translation 0 0 -0.05 children [ DEF GROUND Shape { appearance '
            + look((0.2, 0.35, 0.18)) + f' geometry Box {{ size {gx} {gy} 0.1 }} }} ] }} ] '
              f'boundingObject Pose {{ translation 0 0 -0.05 children [ Box {{ size {gx} {gy} 0.1 }} ] }} }}\n')
    out += roads() + lights()
    tints = [(0.55, 0.45, 0.4), (0.45, 0.5, 0.55), (0.6, 0.55, 0.42), (0.4, 0.42, 0.45)]
    for i, (x, y, h) in enumerate(MAP.BUILDINGS):
        out += solid(f'building{i}', x, y, 10, 10, h, tints[i % 4])
    for block in MAP.BLOCKS:
        out += solid(*block)
    out += vehicle('NPC', *MAP.LOOP[0], W, (0.7, 0.1, 0.1))
    for i, (x, y, _, _) in enumerate(MAP.CROSSINGS, 1):
        out += person(f'PED{i}', x, y, N)
    paint = iter([(0.9, 0.6, 0.1), (0.15, 0.5, 0.3), (0.5, 0.2, 0.55)])
    for name, e in MAP.EVENTS.items():
        x, y = e['start']
        yaw = math.atan2(e['path'][0][1] - y, e['path'][0][0] - x)
        out += (person(name, x, y, yaw) if e['kind'] == 'person' else cow(name, x, y, yaw) if e['kind'] == 'cow'
                else vehicle(name, x, y, yaw, next(paint)))
    out += car()
    out += 'Robot { name "traffic" controller "<extern>" supervisor TRUE }\n'
    return out


def main():
    folder = sys.argv[1] if len(sys.argv) > 1 else 'worlds'
    os.makedirs(folder, exist_ok=True)
    for kind in ('', '_fog', '_night'):
        with open(os.path.join(folder, ('city' if MAP is CITY else 'town') + kind + '.wbt'), 'w') as f:
            f.write(world(kind))


if __name__ == '__main__':
    main()
