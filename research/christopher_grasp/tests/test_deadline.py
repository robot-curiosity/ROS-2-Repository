import time
from so101_rl.evaluate import evaluate


def test_expired_deadline_counts_no_unfinished_episodes():
    result=evaluate('procedural',range(10000,10003),deadline=time.time()-1)
    assert result['episodes']==0
    assert result['successes']==0
    assert result['requested_episodes']==3
    assert result['deadline_interrupted']
