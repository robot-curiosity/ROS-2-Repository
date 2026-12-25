import pytest
from so101_rl.evaluate import ensure_seed_access


def test_audit_hold_blocks_reserved_final_seeds_without_running_an_environment(tmp_path):
    hold=tmp_path/'REWARD_AUDIT_HOLD'
    hold.write_text('confirmed bug')
    with pytest.raises(RuntimeError,match='Reserved final'):
        ensure_seed_access(range(20000,20100),hold)
    ensure_seed_access(range(10000,10010),hold)
