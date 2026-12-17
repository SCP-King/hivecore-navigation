"""Export a standalone gallery from per-run ROS world traces, without bag playback."""
import json
from pathlib import Path
import sys
from tempfile import TemporaryDirectory

from n01_sim_harness.visualizer import load_replays, render_html


def export(root):
    cases = []
    for path in sorted(root.glob('*/*/result.json')):
        result = json.loads(path.read_text())
        key = result['id']
        folder = path.parent
        with TemporaryDirectory() as tmp:
            tmp = Path(tmp)
            (tmp/key).symlink_to(folder/key, target_is_directory=True)
            stem = folder/'map'/('research_'+key)
            report = dict(cases=[result], map_pgm=str(stem.with_suffix('.pgm')),
                          map_meta=str(stem.with_suffix('.json')))
            (tmp/'report.json').write_text(json.dumps(report))
            entry = next(load_replays(tmp))
            entry.case_id = folder.parent.name + '/' + key
            cases.append(entry)
    render_html(cases, root/'replay.html')
    print(len(cases), 'runs')


if __name__=='__main__':
    export(Path(sys.argv[1]).resolve())
