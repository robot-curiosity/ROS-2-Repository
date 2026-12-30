import json,subprocess,sys
from pathlib import Path


def test_finalizer_keeps_only_matched_test_seeds(tmp_path):
    manifest={'source_sha':'abc','model_revision':'xyz','started_at':'2026-12-06T09:00:00-08:00','deadline':1796607324}
    (tmp_path/'manifest.json').write_text(json.dumps(manifest))
    directory=tmp_path/'final_evaluation'
    directory.mkdir()
    def row(seed,success):
        return {'seed':seed,'success':success,'return':10 if success else 0,'failure_type':'success' if success else 'not_reached'}
    result={'checkpoint':'saved.zip','policies':{'procedural':{'rows':[row(1,True),row(2,True)]},'random':{'rows':[row(1,False)]},'trained':{'rows':[row(1,False),row(2,True)]}}}
    (directory/'results.json').write_text(json.dumps(result))
    subprocess.run([sys.executable,str(Path(__file__).resolve().parents[1]/'finalize.py'),'--run',str(tmp_path)],check=True,capture_output=True)
    report=json.loads((directory/'results.json').read_text())
    assert report['common_test_seeds']==[1]
    assert report['matched_summary']['trained']['successes']==0
    assert report['matched_summary']['trained']['episodes']==1
    assert len(report['policies']['trained']['rows'])==2
