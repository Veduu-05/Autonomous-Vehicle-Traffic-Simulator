"""The two maps. The world name in CITY_MAP (set by the launch file) chooses one: town*.wbt or city*.wbt.

Left-hand traffic, metres. EVENTS are surprises: an actor waits until the car enters its
trigger area (x0, x1, y0, y1), then follows its path of (x, y, speed) and stays at the end.
"""
import math
import os
from types import SimpleNamespace as Map

E, N, W, S = 0.0, math.pi / 2, math.pi, -math.pi / 2

CITY = Map(
    NODES={'SW': (-40, -25), 'S': (0, -25), 'SE': (40, -25),
           'NW': (-40, 25), 'N': (0, 25), 'NE': (40, 25)},
    EDGES=[('SW', 'S'), ('S', 'SE'), ('NW', 'N'), ('N', 'NE'),
           ('SW', 'NW'), ('S', 'N'), ('SE', 'NE')],
    START=('SW', 'S', 10.0),            # on road SW->S, 10 m after SW
    GOALS=['SE', 'NE', 'NW', 'SW'],
    LIGHTS=[('S', E), ('S', W), ('S', S), ('N', E), ('N', W), ('N', N)],
    CROSSINGS=[(20, -31.5, -18.5, 2), (-20, 18.5, 31.5, 6)],       # x, y from, y to, first wait
    LOOP=[(37, -27), (-37, -27), (-40.5, -25.5), (-42, -22), (-42, 22), (-40.5, 25.5), (-37, 27),
          (37, 27), (40.5, 25.5), (42, 22), (42, -22), (40.5, -25.5)],
    EVENTS={},
    GROUND=(130, 100),
    BUILDINGS=[(-28, -10, 9), (-12, -10, 14), (-28, 10, 12), (-12, 10, 8), (12, -10, 11), (28, -10, 7),
               (12, 10, 9), (28, 10, 15), (-25, -40, 10), (0, -42, 13), (25, -40, 8), (-25, 40, 11), (25, 40, 9)],
    BLOCKS=[('barrier', 38, 3, 1, 1.2, 1, (0.9, 0.35, 0.05))],
)

#   A ------ B ------ C
#   |        |        |
#   D ------ X ------ F ---- G        X and F have traffic lights
#            |        |      |
#            H ------ I ---- J
TOWN = Map(
    NODES={'A': (-70, 40), 'B': (-20, 40), 'C': (30, 40),
           'D': (-70, 0), 'X': (-20, 0), 'F': (30, 0), 'G': (70, 0),
           'H': (-20, -40), 'I': (30, -40), 'J': (70, -40)},
    EDGES=[('A', 'B'), ('B', 'C'), ('A', 'D'), ('D', 'X'), ('X', 'F'), ('F', 'G'), ('B', 'X'),
           ('X', 'H'), ('C', 'F'), ('F', 'I'), ('H', 'I'), ('I', 'J'), ('G', 'J')],
    START=('D', 'X', 10.0),
    GOALS=['G', 'J', 'H', 'B', 'A', 'D'],
    LIGHTS=[(j, h) for j in 'XF' for h in (E, W, N, S)],
    CROSSINGS=[(-45, -6.5, 6.5, 1)],
    LOOP=[(64, -2), (36, -2), (33, -3), (32, -6), (32, -34), (33, -37), (36, -38),
          (64, -38), (67, -37), (68, -34), (68, -6), (67, -3)],
    EVENTS={
        'COW': dict(kind='cow', start=(5, 7), path=[(5, -7.5, 1.0)], trigger=(-22, 0, 0, 4)),
        'JAYWALKER': dict(kind='person', start=(55.2, 6.5), path=[(55.2, -6.5, 1.6)], trigger=(37, 50, 0, 4)),
        'BREAKDOWN': dict(kind='car', start=(22, -47), path=[(16, -42, 2.5), (10, -42, 2.5)],
                          trigger=(30, 41, -44, -40)),
        # Waits at the red light, then jumps it just before the car's own light turns green
        'JUMPER': dict(kind='car', start=(-11.2, -2), path=[(-62, -2, 5.0), (-62, -9, 2.0)],
                       trigger=(-24, -20, -19, -6), jumps_light=True),
        'WRONG_SIDE': dict(kind='car', start=(-60, 38), path=[(-42, 38, 4.0), (-35, 42, 4.0), (22, 42, 4.0),
                                                              (24, 50, 2.0)], trigger=(-24, -20, 27, 36)),
    },
    GROUND=(190, 140),
    BUILDINGS=[(-56, 20, 9), (-36, 20, 13), (-6, 24, 8), (16, 24, 14), (-6, -20, 12), (16, -20, 9),
               (42, -20, 11), (58, -20, 7), (46, 20, 10), (62, 20, 8), (-50, -18, 10), (-34, -22, 7),
               (-5, -56, 12), (48, -56, 9), (-45, 56, 11), (0, 58, 8)],
    BLOCKS=[('van', 52, 5.5, 4.5, 1.8, 2.0, (0.85, 0.85, 0.8))],
)

MAP = TOWN if os.environ.get('CITY_MAP', '').startswith('town') else CITY
