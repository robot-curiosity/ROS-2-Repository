from goals import TableEnv, episode, Path, json, shutil

if __name__ == "__main__":
    folder = Path("runs/goals-probes")
    folder.mkdir()
    shutil.copy(__file__, folder)
    env = TableEnv()
    failures = [json.loads(s) for s in Path("runs/goals-dev/episodes.jsonl").read_text().splitlines()
                if not json.loads(s)["success"]]
    with (folder/"episodes.jsonl").open("x") as f:
        for r in ([0, -1, 0], [0, 1, 0], [0, 0, -1], [1, 0, 0]):
            for case in failures[:4]:
                p = case["center_m"]
                row = episode(env, p, p, r)
                print(json.dumps(row), file=f, flush=True)
                print(r, row["reason"], flush=True)
