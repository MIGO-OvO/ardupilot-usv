"""Offline regressions. Run from tests/usv_navigation."""
import unittest

import numpy as np

from calibration import balanced, fit
from field import monitor
from quality import join
from study import project


class StudyTests(unittest.TestCase):
    def test_bench(self):
        rows = [dict(side=side, command=x, force_N=x * gain)
                for side, gain in [('left', 12), ('right', 8)] for x in (-0.4, -0.1, 0, 0.05, 0.4) for _ in range(3)]
        tables = fit(rows, 0.05)
        self.assertEqual(balanced(tables, 0.05), -0.2)
        self.assertEqual(balanced(tables, 0.25), -0.2)
        self.assertIsNone(balanced(tables, 0.5))
        rows[0]['force_N'] = 1
        with self.assertRaises(ValueError):
            fit(rows, 0.05)

    def test_path(self):
        along, error, tangent, length = project([0, 4, 9, 8, 1], [0, 0, 1, 3, 3], [(0, 0), (8, 0), (8, 3), (0, 3)])
        np.testing.assert_allclose(along, [0, 4, 9, 11, 18])
        np.testing.assert_allclose(error, [0, 0, 1, 0, 0])
        self.assertEqual(length, 19)
        self.assertEqual(tangent[-1, 0], -1)

    def test_monitor(self):
        def trial(rate, duration=13, gap=None, advance=0, override=False):
            count = 10 * duration
            t = np.arange(count)*100000
            if gap:
                t[gap:] += 500000
            return monitor(dict(us=t, eligible=np.ones(count), wp=np.ones(count), WpDist=25-advance*t/1e6,
                                WpBrg=(359 + 0.02*np.arange(count)) % 360, rate=[rate]*count, request=[rate]*count,
                                C1=[1750]*count, C3=[1250]*count, Spd=[0.1]*count,
                                speed_limit=[1 if override and i == 60 else 0.1 for i in range(count)],
                                field=[530]*count, SM=[0]*count))['events']

        self.assertEqual(trial(30)[0]['event'], 'spin_right')
        self.assertEqual(trial(-10, 37)[0]['event'], 'spin_left')
        self.assertFalse(trial(15))
        self.assertFalse(trial(30, gap=60))
        self.assertFalse(trial(30, override=True))
        self.assertFalse(trial(30, advance=0.2))

    def test_quality(self):
        key = dict(mission_id='m', sample_id='s', clock_id='test')
        track = [dict(key, received_at_ms=i*100, along_m=i, flags=0, valid='1', leg=1) for i in range(5)]
        event = dict(key, start_ms=200, end_ms=300)

        def read():
            return next(join(track, [event], 60, 40, 150))

        self.assertEqual(read()['along_m'], 1.5)
        track[1]['flags'] = 8
        self.assertFalse(read()['valid'])
        track[2]['valid'] = 'false'
        self.assertEqual(read()['status'], 'position_invalid')
        track[2]['leg'] = 2
        self.assertEqual(read()['status'], 'gap_or_leg_change')
        event.update(start_ms=0, end_ms=10)
        self.assertEqual(read()['status'], 'outside')
        event.update(clock_id='another')
        with self.assertRaises(ValueError):
            read()


if __name__ == '__main__':
    unittest.main()
