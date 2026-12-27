"""Grasp family selection (R7): context, lookup table, logistic, LinUCB."""
import numpy as np

from grasp_bench import objects as ob
from grasp_bench import r7
from grasp_bench import strategy as st

ARMS = ('a', 'b', 'c')


def test_footprint_of_each_kind():
    can = ob.OBJECTS['can_lying']
    short, long_, h = st.footprint(can)
    assert abs(short - 0.066) < 1e-9 and abs(long_ - 0.121) < 1e-9
    assert abs(h - 0.066) < 1e-9
    up = st.footprint(ob.OBJECTS['can_upright'])
    assert abs(up[2] - 0.121) < 1e-9
    flat = st.footprint(ob.OBJECTS['flat_wrapper'])
    assert flat[0] < flat[1] and abs(flat[2] - 0.004) < 1e-9
    ball = st.footprint(ob.OBJECTS['paper_ball'])
    assert ball[0] == ball[1] == ball[2]


def test_context_noise_is_seeded_and_off_without_rng():
    c0, d0 = st.context_raw('can_lying', 2000, 1)
    c1, d1 = st.context_raw('can_lying', 2000, 1)
    assert c0 == c1 and np.allclose(d0, d1)
    r1 = st.context_raw('can_lying', 2000, 1, rng=np.random.default_rng(3))[1]
    r2 = st.context_raw('can_lying', 2000, 1, rng=np.random.default_rng(3))[1]
    assert np.allclose(r1, r2) and not np.allclose(r1, d0)


def test_features_shape_and_onehot():
    x = st.features(2, (0.06, 0.1, 0.06))
    assert x.shape == (st.N_FEATURES,) and x[0] == 1.0
    assert x[1 + 2] == 1.0 and x[1:1 + len(st.CLASSES)].sum() == 1.0


def test_lookup_table_picks_best_per_class_and_breaks_ties():
    samples = []
    for _ in range(10):
        samples.append((0, {'a': (1, 1, 5.0), 'b': (0, 0, 5.0),
                            'c': (0, 0, 5.0)}))
        samples.append((1, {'a': (0, 0, 5.0), 'b': (1, 1, 5.0),
                            'c': (0, 1, 5.0)}))
        samples.append((2, {'a': (0, 0, 9.0), 'b': (0, 0, 3.0),
                            'c': (0, 0, 6.0)}))
    t = st.LookupTable(ARMS).fit(samples)
    assert t.choose(None, 0) == 'a'
    assert t.choose(None, 1) == 'b'
    assert t.choose(None, 2) == 'b'        # all fail: the quickest
    assert t.choose(None, 5) == 'a'        # unseen class: first arm


def test_logistic_learns_a_linear_rule():
    rng = np.random.default_rng(0)
    n = 300
    X = np.hstack([np.ones((n, 1)), rng.normal(size=(n, 2)),
                   np.zeros((n, st.N_FEATURES - 3))])
    outs = [{'a': (int(x[1] > 0), 0, 1.0), 'b': (int(x[1] <= 0), 0, 1.0),
             'c': (0, 0, 1.0)} for x in X]
    sel = st.LogisticSelector(ARMS, lam=0.1).fit(X, outs)
    right = sum(sel.choose(x, None) == ('a' if x[1] > 0 else 'b') for x in X)
    assert right > 0.9 * n


def test_ridge_logistic_constant_outcome_does_not_blow_up():
    X = np.hstack([np.ones((20, 1)), np.zeros((20, 3))])
    w = st.fit_ridge_logistic(X, np.zeros(20), lam=1.0)
    assert np.all(np.isfinite(w)) and st.sigmoid(X[0] @ w) < 0.1


def test_linucb_finds_the_best_arm_per_context():
    d = st.N_FEATURES
    xs = []
    for i in range(40):
        x = np.zeros(d)
        x[0] = 1.0
        x[1 + (i % 2)] = 1.0
        xs.append([x])
    rewards = [{'a': float(i % 2 == 0), 'b': float(i % 2 == 1), 'c': 0.0}
               for i in range(40)]
    pol, curve = st.train_bandit(ARMS, xs, rewards, 600, 0.3, 1)
    assert pol.choose(xs[0][0]) == 'a' and pol.choose(xs[1][0]) == 'b'
    assert curve[-1][0] == 600 and curve[-1][1] <= curve[-1][2]
    assert sum(pol.pulls.values()) == 600


def test_load_outcomes_and_keys(tmp_path):
    head = 'object,err_cm,seed,obj_mu,attempted,success,lifted,time_s\n'
    for arm, ok in (('a', 1), ('b', 0)):
        (tmp_path / (arm + '.csv')).write_text(
            head + 'can_lying,1,2000,0.3,1,%d,%d,12.5\n' % (ok, ok)
            + 'can_lying,2,2000,0.3,0,0,0,0.0\n')
    t = st.load_outcomes({a: str(tmp_path / (a + '.csv')) for a in 'ab'})
    key = ('can_lying', 1, 2000, 0.3)
    assert t[key]['a'] == (1, 1, 12.5) and t[key]['b'][0] == 0
    assert t[('can_lying', 2, 2000, 0.3)]['a'] == (0, 0, 0.0)
    assert len(st.complete_keys(t, ('a', 'b'))) == 2
    assert st.complete_keys(t, ('a', 'z')) == []


def test_summarize_counts_paired_wins_and_losses():
    res = [(1, 1, 10.0), (0, 0, 0.0), (1, 0, 20.0), (0, 0, 5.0)]
    row = r7.summarize('x', 's', res, [1, 1, 0, 0])
    assert row['success'] == 2 and row['n'] == 4
    assert row['wins_vs_ref'] == 1 and row['losses_vs_ref'] == 1
    assert row['attempted'] == 3 and row['mean_time_s'] == 11.67


def test_pick_lambda_returns_a_listed_value():
    rng = np.random.default_rng(1)
    keys = [('can_lying', 0, 2000 + s, 0.3) for s in range(6) for _ in (0, 1)]
    keys = [(k[0], k[1], k[2], 0.3 + 0.1 * j) for j, k in enumerate(keys)]
    xs = [[np.concatenate([[1.0], rng.normal(size=st.N_FEATURES - 1)])]
          for _ in keys]
    outs = [{'a': (1, 1, 1.0), 'b': (0, 0, 1.0)} for _ in keys]
    lam, score = r7.pick_lambda(('a', 'b'), xs, outs, keys)
    assert lam in r7.LAMBDAS and score == len(keys)
