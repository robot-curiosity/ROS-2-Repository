from so101_rl.train import validation_score


def test_incomplete_validation_cannot_win_checkpoint_selection():
    assert validation_score({'episodes':5,'successes':5,'mean_return':999}) is None
    assert validation_score({'episodes':10,'successes':5,'mean_return':2,'deadline_interrupted':False}) == (5,2)
