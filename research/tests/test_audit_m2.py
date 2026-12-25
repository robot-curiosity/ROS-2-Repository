"""M2 audit helpers: variants are well formed and v2 friction holds (fast)."""
import pytest

mujoco = pytest.importorskip('mujoco')

from grasp_bench import audit  # noqa: E402
from grasp_bench import friction_check as fc  # noqa: E402
from grasp_bench import scene  # noqa: E402


def test_variant_attributes_exist_in_scene():
    for name, (_what, attrs, _ep, scale) in audit.VARIANTS.items():
        assert scale > 0, name
        for key in attrs:
            assert hasattr(scene, key), (name, key)


def test_baseline_changes_nothing():
    what, attrs, ep, scale = audit.VARIANTS['baseline']
    assert attrs == {} and ep == {} and scale == 1.0


def test_box_on_slope_holds_below_mu_and_slides_above():
    assert fc.slide_m({}, 0.8) < 0.001
    assert fc.slide_m({}, 1.2) > 0.5


def test_summary_counts_pairs():
    rows = []
    for i, (a, b) in enumerate([(0, 1), (1, 1), (1, 0)]):
        for v, s in (('baseline', a), ('x', b)):
            rows.append({'variant': v, 'object': 'o', 'seed': i, 'mu': 1.0,
                         'attempted': 1, 'success': s, 'lifted': s,
                         'force_n': 1.0})
    audit.VARIANTS['x'] = ('x', {}, {}, 1.0)
    try:
        out = audit.summarize(rows, ['x'])[0]
    finally:
        del audit.VARIANTS['x']
    assert (out['gained_vs_baseline'], out['lost_vs_baseline']) == (1, 1)
