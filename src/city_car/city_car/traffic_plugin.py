"""Runs the lights, pedestrians, the other car and the surprises in maps.py. Needs no ROS topics."""
import math

from city_car.city_map import LIGHTS, NODES, wrap
from city_car.maps import MAP

LIT = {'red': [1, 0, 0], 'yellow': [1, 0.75, 0], 'green': [0, 1, 0.1]}
# (seconds, colour for east-west roads, colour for north-south roads)
PHASES = [(12, 'green', 'red'), (2, 'yellow', 'red'), (1, 'red', 'red'),
          (8, 'red', 'green'), (2, 'red', 'yellow'), (1, 'red', 'red')]


def light_colours(t):
    t %= sum(p[0] for p in PHASES)
    for seconds, ew, ns in PHASES:
        if t < seconds:
            return ew, ns
        t -= seconds


def in_front(x, y, yaw, other, reach, half):
    dx, dy = other[0] - x, other[1] - y
    fwd = dx * math.cos(yaw) + dy * math.sin(yaw)
    return 0.5 < fwd < reach and abs(-dx * math.sin(yaw) + dy * math.cos(yaw)) < half


class TrafficPlugin:
    def init(self, webots_node, properties):
        self.robot = webots_node.robot
        self.dt = self.robot.getBasicTimeStep() / 1000
        self.ego = self.robot.getFromDef('CAR')
        self.lamps = [{c: self.robot.getFromDef(f'LAMP{i}_{c}').getField('emissiveColor') for c in LIT}
                      for i in range(len(LIGHTS))]
        self.shown = [None] * len(LIGHTS)
        # x of the crossing, y range, current direction, pause left
        self.peds = [{'node': self.robot.getFromDef(name), 'x': x, 'y': y0, 'range': (y0, y1), 'dir': 1, 'wait': w}
                     for name, (x, y0, y1, w) in ((f'PED{i}', c) for i, c in enumerate(MAP.CROSSINGS, 1))]
        for p in self.peds:
            p['move'] = p['node'].getField('translation')
            p['turn'] = p['node'].getField('rotation')
        npc = self.robot.getFromDef('NPC')
        self.npc_move, self.npc_turn = npc.getField('translation'), npc.getField('rotation')
        self.npc, self.leg = list(MAP.LOOP[0]), 1
        self.actors = []
        for name, e in MAP.EVENTS.items():
            node = self.robot.getFromDef(name)
            self.actors.append({**e, 'pos': list(e['start']), 'leg': None, 'z': 1.27 if e['kind'] == 'person' else 0,
                                'move': node.getField('translation'), 'turn': node.getField('rotation')})

    def step(self):
        ew, ns = light_colours(self.robot.getTime())
        for i, (_, heading) in enumerate(LIGHTS):
            colour = ew if abs(math.sin(heading)) < 0.5 else ns
            if colour != self.shown[i]:
                for name, field in self.lamps[i].items():
                    field.setSFColor(LIT[name] if name == colour else [0, 0, 0])
                self.shown[i] = colour
        ego = self.ego.getPosition()
        for p in self.peds:
            self.walk(p, ego)
        for a in self.actors:
            self.act(a, ego)
        self.drive(ego, ew, ns)

    def walk(self, p, ego):
        if p['wait'] > 0:
            p['wait'] -= self.dt
            return
        if math.dist((p['x'], p['y'] + 1.5 * p['dir']), (ego[0], ego[1])) < 3.5:
            return      # do not walk into the side of the car
        p['y'] += p['dir'] * 1.2 * self.dt
        lo, hi = p['range']
        if not lo <= p['y'] <= hi:
            p['y'], p['dir'], p['wait'] = min(max(p['y'], lo), hi), -p['dir'], 8
        p['move'].setSFVec3f([p['x'], p['y'], 1.27])
        p['turn'].setSFRotation([0, 0, 1, p['dir'] * math.pi / 2])

    def act(self, a, ego):
        if a['leg'] is None:
            x0, x1, y0, y1 = a['trigger']
            soon_green = light_colours(self.robot.getTime() + 1)[1] == 'green'
            if x0 < ego[0] < x1 and y0 < ego[1] < y1 and (soon_green or not a.get('jumps_light')):
                a['leg'] = 0
            return
        if a['leg'] == len(a['path']):
            return
        tx, ty, speed = a['path'][a['leg']]
        x, y = a['pos']
        yaw = math.atan2(ty - y, tx - x)
        if in_front(x, y, yaw, ego, 5.0 if a['kind'] == 'car' else 3.0, 1.5):
            return      # do not drive into the side of a stopped car
        move = speed * self.dt
        if math.dist((x, y), (tx, ty)) <= move:
            a['pos'], a['leg'] = [tx, ty], a['leg'] + 1
        else:
            a['pos'] = [x + move * math.cos(yaw), y + move * math.sin(yaw)]
        a['move'].setSFVec3f([*a['pos'], a['z']])
        a['turn'].setSFRotation([0, 0, 1, yaw])

    def drive(self, ego, ew, ns):
        tx, ty = MAP.LOOP[self.leg]
        x, y = self.npc
        yaw = math.atan2(ty - y, tx - x)
        for junction, heading in LIGHTS:
            dx, dy = NODES[junction][0] - x, NODES[junction][1] - y
            to_line = dx * math.cos(yaw) + dy * math.sin(yaw) - 7
            aside = abs(-dx * math.sin(yaw) + dy * math.cos(yaw))
            colour = ew if abs(math.sin(heading)) < 0.5 else ns
            if colour != 'green' and abs(wrap(heading - yaw)) < 0.1 and aside < 4 and 0 < to_line < 0.5:
                return
        others = [ego] + [(p['x'], p['y']) for p in self.peds] + [a['pos'] for a in self.actors]
        if any(in_front(x, y, yaw, o, 10, 2.0) for o in others):
            return
        move = 3.0 * self.dt
        if math.dist((x, y), (tx, ty)) <= move:
            self.npc, self.leg = [tx, ty], (self.leg + 1) % len(MAP.LOOP)
        else:
            self.npc = [x + move * math.cos(yaw), y + move * math.sin(yaw)]
        self.npc_move.setSFVec3f([*self.npc, 0])
        self.npc_turn.setSFRotation([0, 0, 1, yaw])
