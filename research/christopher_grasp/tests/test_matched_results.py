from so101_rl.evaluate import matched_results


def test_partial_comparison_uses_only_common_seeds_and_keeps_raw_rows():
    def row(seed,success,ret):
        return {'seed':seed,'success':success,'return':ret,'reached':success,'failure_type':'success' if success else 'not_reached'}
    raw={'procedural':{'rows':[row(1,True,10),row(2,True,100)],'requested_episodes':2},
         'random':{'rows':[row(1,False,0)],'requested_episodes':2},
         'trained':{'rows':[row(1,False,2),row(2,True,200)],'requested_episodes':2}}
    result,seeds=matched_results(raw)
    assert seeds==[1]
    assert all(x['episodes']==1 for x in result.values())
    assert result['procedural']['mean_return']==10
    assert result['trained']['successes']==0
    assert len(raw['trained']['rows'])==2
