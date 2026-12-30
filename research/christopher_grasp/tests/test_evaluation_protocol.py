import json,threading,time
from so101_rl.evaluation_protocol import evaluation_deadline, read_json_ready


def test_offset_evaluation_has_one_thirty_minute_absolute_deadline():
    assert evaluation_deadline(100,5000)==1900
    assert evaluation_deadline(100,500)==500


def test_partial_report_write_is_retried_until_valid(tmp_path):
    path=tmp_path/'results.json'
    path.write_text('{')
    def finish_write():
        time.sleep(.05)
        path.write_text(json.dumps({'checkpoint':'frozen.zip'}))
    writer=threading.Thread(target=finish_write)
    writer.start()
    assert read_json_ready(path,timeout=1,pause=.01)=={'checkpoint':'frozen.zip'}
    writer.join()
