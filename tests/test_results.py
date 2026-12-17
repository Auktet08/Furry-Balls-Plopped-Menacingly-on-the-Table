"""bouncer/results.py: the result-folder helpers."""

import threading

import bouncer.results


def test_runs_started_in_the_same_second_each_get_their_own_folder(tmp_path, monkeypatch):
    monkeypatch.setattr(bouncer.results, "RESULTS", tmp_path / "results")
    paths, start = [], threading.Barrier(8)

    def claim():
        start.wait()                      # all eight ask for a folder at once, as parallel launches do
        paths.append(bouncer.results.new_result_dir("probe"))

    threads = [threading.Thread(target=claim) for _ in range(8)]
    for t in threads:
        t.start()
    for t in threads:
        t.join()
    assert len(paths) == 8 and len(set(paths)) == 8
    assert all(p.is_dir() for p in paths)
