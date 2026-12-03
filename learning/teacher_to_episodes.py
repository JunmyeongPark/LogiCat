"""Turn successful Isaac teacher runs into per-episode folders that learning/policy.py reads.

Each output episode holds episode.json, frames.jsonl and an `images` link to the trial's
step images, the same layout color_imitation.py --dataset writes.
"""
import argparse
import json
from pathlib import Path

from actions import NAMES, SCHEMA


def convert(runs, output):
    output.mkdir(parents=True, exist_ok=False)
    kept, skipped = [], []
    for run in runs:
        report = json.loads((run/'results.json').read_text())
        if report['controller'] != 'teacher':
            raise ValueError(f'{run} is not a teacher run')
        for row in report['results']:
            trial = run/f"{row['layout']:02d}-{row['selected']}"
            if not row['success'] or row.get('out_of_view'):
                skipped.append(trial.name)
                continue
            rows = [json.loads(line) for line in (trial/'trace.jsonl').read_text().splitlines()]
            if len(rows) != report['decisions']:
                raise ValueError(f'Incomplete trace in {trial}')
            missing = [r['step'] for r in rows if not (trial/f"{r['step']:03d}.jpg").is_file()]
            if missing:
                raise ValueError(f'{trial} is missing step images {missing[:3]}')
            episode = output/f"{run.name}-{trial.name}"
            episode.mkdir()
            (episode/'images').symlink_to(trial.resolve(), target_is_directory=True)
            (episode/'episode.json').write_text(json.dumps(dict(
                schema=SCHEMA, state=NAMES, action=NAMES, instruction=row['instruction'],
                selected=row['selected'], source='Isaac teacher', run=run.name, seed=report['seed'],
                initial=row['initial'], goal=row['goal'], parking=row.get('parking')), ensure_ascii=False))
            with (episode/'frames.jsonl').open('w') as frames:
                for r in rows:
                    frames.write(json.dumps(dict(image=f"images/{r['step']:03d}.jpg", state=r['state'],
                                                 action=r['action'], time=r['step']*.25))+'\n')
            kept.append(episode.name)
    summary = dict(episodes=len(kept), skipped=skipped, runs=[str(r) for r in runs])
    (output/'summary.json').write_text(json.dumps(summary, indent=2))
    return summary


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('output', type=Path)
    p.add_argument('runs', type=Path, nargs='+', help='evaluate_pick_place.py --controller teacher output folders')
    args = p.parse_args()
    summary = convert(args.runs, args.output)
    print(f"{summary['episodes']} episodes written, {len(summary['skipped'])} trials skipped")


if __name__ == '__main__':
    main()
