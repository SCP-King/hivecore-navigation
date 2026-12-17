import csv
from pathlib import Path
import sys

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'scripts'))
import run_round3_reachability as sim


def test_polygon_clearance():
    trace = np.zeros((2,4))
    gaps = [.01,.03,.2]
    np.testing.assert_allclose([sim.clearance(trace,2,[(sim.L+d,.4,0,.3,0,0)])
                                for d in gaps],gaps)
    # Both endpoints clear, but a translating box crosses the body.
    trace[1,0] = .01
    assert sim.clearance(trace,2,[(0,.1,-1,.1,200,.01)]) == 0


def test_delay_queue():
    paths = [sim.path(.45,.4,.115,rate,side) for rate in (.8,None) for side in (-1,0,1)]
    for path in paths:
        np.testing.assert_array_equal(path[:13], paths[0][:13])
        assert path[12,0] == .115
    assert paths[0][13,3] != paths[2][13,3]


def test_ideal_equivalence():
    for side in (-1,0,1):
        m0 = sim.path(0,.4,0,None,side)
        m1 = sim.path(.45,.4,0,None,side)
        m2 = sim.path(-.45,.4,0,None,side)
        np.testing.assert_allclose(m0,m1,atol=1e-10)
        np.testing.assert_allclose(m1,m2,atol=1e-10)


def test_wheel_lag():
    def outcome(delay,rate):
        return sim.classify([sim.clearance(sim.path(.45,.25,delay,rate,i),1.3,
                             [(1.15,.35,.26,.18,0,0)],i==0) for i in (1,-1,0)])[0]
    assert outcome(0,None) == outcome(.3,None) == 'ESCAPE_OK'
    assert outcome(.3,.8) == 'MUST_BRAKE'


def test_schema():
    with (sim.OUT/'round3_reachability.csv').open() as f:
        rows = list(csv.DictReader(f))
    assert len(rows) == len({tuple(r.values())[:7] for r in rows}) == 2400
    for split in ('dev','held'):
        group = sim.subset(rows,split=split)
        assert len(group) == 1200
        assert {r['gt'] for r in group} == set(sim.LABELS)
    for r in rows:
        for model in ('gt',)+sim.MODELS:
            vals = [float(r[f'{model}_{branch}_m']) for branch in sim.BRANCHES]
            assert all(np.isfinite(vals)) and min(vals)>=0
            assert sim.classify(vals) == (r[model],r[model+'_outcome'],r[model+'_pick'])
