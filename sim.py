"""Virtual cube for dry runs: tracks stickers and fakes the camera."""
import random

import numpy as np

from geometry import FACES, face_turn_permutation

# Fake BGR colours, a little noisy, close enough to real ones to test the classifier.
FAKE_BGR = {"U": (235, 235, 235), "R": (40, 30, 200), "F": (60, 170, 30),
            "D": (40, 220, 230), "L": (20, 120, 250), "B": (200, 80, 10)}


class CubeSim:
    def __init__(self, seed=None):
        self.rng = random.Random(seed)
        self.stickers = [f for f in FACES for _ in range(9)]
        self._perm = {(f, q): face_turn_permutation(f, q) for f in FACES for q in (1, -1, 2)}

    def turn(self, face, q):
        new = [None] * 54
        for old, nw in enumerate(self._perm[(face, q)]):
            new[nw] = self.stickers[old]
        self.stickers = new

    def scramble(self, n=25):
        moves = []
        for _ in range(n):
            f, q = self.rng.choice(FACES), self.rng.choice((1, -1, 2))
            self.turn(f, q)
            moves.append(f + {1: "", -1: "'", 2: "2"}[q])
        return moves

    def is_solved(self):
        return all(len(set(self.stickers[i * 9:(i + 1) * 9])) == 1 for i in range(6))

    def view(self, orient, camera_pos="B", hidden=()):
        """Fake photo. Cells in `hidden` (row, col) show a grey gripper."""
        idx = orient.view(camera_pos)
        return [[np.array((90, 90, 90) if (r, c) in hidden else FAKE_BGR[self.stickers[i]])
                 + np.array([self.rng.uniform(-15, 15) for _ in range(3)])
                 for c, i in enumerate(row)] for r, row in enumerate(idx)]
