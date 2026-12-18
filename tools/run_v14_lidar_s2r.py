#!/usr/bin/env python3
"""Train and compare V14 in simulation with beam masks from a ROS 2 SQLite bag."""

import argparse
import contextlib
import csv
import hashlib
import json
from pathlib import Path
import sqlite3
import struct
import sys

import numpy as np


ANGLES = np.linspace(-2.35, 2.35, 1080)


def read_masks(bag):
    masks, stamps = [], []
    with contextlib.closing(sqlite3.connect(f'{bag.resolve().as_uri()}?mode=ro', uri=True)) as db:
        for stamp, data in db.execute(
            "SELECT timestamp, data FROM messages JOIN topics ON topics.id = topic_id "
            "WHERE name = '/scan' ORDER BY timestamp"
        ):
            if data[:2] != b'\x00\x01':
                raise ValueError('Expected little-endian LaserScan CDR')
            size = struct.unpack_from('<I', data, 12)[0]
            offset = (16 + size + 3) // 4 * 4
            amin, _, increment, _, _, low, high, count = struct.unpack_from('<7fI', data, offset)
            indices = np.rint((ANGLES - amin) / increment).astype(int)
            if indices.min() < 0 or indices.max() >= count:
                raise ValueError('Scan does not cover the V14 field of view')
            beams = np.frombuffer(data, dtype='<f4', count=count, offset=offset + 32)[indices]
            masks.append(~(np.isfinite(beams) & (beams >= max(.01, low)) & (beams <= high)))
            stamps.append(stamp)
    if len(stamps) < 100:
        raise ValueError('Need at least 100 LiDAR frames for chronological train and evaluation splits')
    return np.asarray(masks), np.asarray(stamps, dtype=np.int64)


def attach_masks(env, masks, stamps, seed):
    from environments.v14_s2r_randomization import SIM_DT_S

    proxy = env._proxy
    observe = proxy._observation
    configure = proxy.configure
    frame_times = (stamps - stamps[0]) / 1e9
    cycle = frame_times[-1] + np.median(np.diff(frame_times))
    rng = np.random.default_rng(seed)
    offset = 0.
    steps = 0
    proxy.replayed_frames = 0
    proxy.low_coverage_frames = 0

    def reset_stream(random, variation):
        nonlocal offset, steps
        configure(random, variation)
        offset = float(frame_times[rng.integers(len(frame_times))])
        steps = 0

    def observe_masked(obs):
        nonlocal steps
        result = observe(obs)
        when = (offset + steps * SIM_DT_S) % cycle
        index = max(0, np.searchsorted(frame_times, when, side='right') - 1)
        scan = result['scans'][0]
        if scan.shape != ANGLES.shape:
            raise ValueError(f'Expected 1080 beams, found {scan.shape}')
        mask = masks[index]
        scan[mask] = .01  # Match the deployed SAC observation's invalid-beam encoding.
        proxy.replayed_frames += 1
        proxy.low_coverage_frames += float(mask.mean()) > .35
        steps += 1
        return result

    proxy.configure = reset_stream
    proxy._observation = observe_masked
    return env


def file_hash(path):
    digest = hashlib.sha256()
    with path.open('rb') as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b''):
            digest.update(block)
    return digest.hexdigest()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--rl-root', type=Path, required=True)
    parser.add_argument('--bag', type=Path, required=True)
    parser.add_argument('--model', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--steps', type=int, default=1000)
    args = parser.parse_args()
    if args.steps < 1000:
        parser.error('--steps must be at least 1000')
    sys.path.insert(0, str(args.rl_root.resolve()))
    from stable_baselines3 import SAC
    from training import v14_s2r_pipeline as pipeline

    masks, stamps = read_masks(args.bag)
    split = int(.7 * len(masks))
    output = args.output.resolve()
    output.mkdir(parents=True, exist_ok=False)
    make_env = pipeline.make_env
    source = args.model.resolve()
    manifest = {
        'bag': str(args.bag.resolve()), 'bag_sha256': file_hash(args.bag),
        'source': str(source), 'source_sha256': file_hash(source),
        'train_frames': split, 'eval_frames': len(masks) - split,
        'split_elapsed_s': (int(stamps[split]) - int(stamps[0])) / 1e9,
        'profile': 'mild', 'steps': args.steps, 'learning_starts': 250,
        'learning_rate': 1e-5, 'train_track': 'Catalunya', 'eval_track': 'Spielberg',
        'eval_seeds': [42, 43], 'eval_max_steps': 3000,
        'invalid_beam_encoding_m': .01,
    }
    (output / 'experiment.json').write_text(json.dumps(manifest, indent=2) + '\n')

    def audit(phase, model, writer, stream):
        for seed in manifest['eval_seeds']:
            for scenario in ('mild', 'real_masks'):
                counts = {}

                def eval_env(track, profile, worker_seed):
                    env = make_env(track, profile, worker_seed)
                    if scenario == 'real_masks':
                        attach_masks(env, masks[split:], stamps[split:], worker_seed)
                        counts['proxy'] = env._proxy
                    return env

                pipeline.make_env = eval_env
                row = pipeline.run_episode(model, 'Spielberg', 0., 'mild', seed, 3000)
                proxy = counts.get('proxy')
                result = dict(phase=phase, scenario=scenario, **row,
                              replayed_scans=proxy.replayed_frames if proxy else 0,
                              low_coverage_scans=proxy.low_coverage_frames if proxy else 0)
                if not writer:
                    writer = csv.DictWriter(stream, fieldnames=list(result))
                    writer.writeheader()
                writer.writerow(result)
                stream.flush()
                print(phase, scenario, seed, row['result'], row['sim_time_s'], flush=True)
        return writer

    with (output / 'comparison.csv').open('x', newline='') as stream:
        writer = audit('before', pipeline.check_model(source), None, stream)
        env = attach_masks(make_env('Catalunya', 'mild', 42), masks[:split], stamps[:split], 42)
        try:
            model = SAC.load(str(source), env=env, device='cpu', force_reset=True)
            model.learning_starts = 250
            model.lr_schedule = lambda _: 1e-5
            model.set_random_seed(42)
            model.learn(total_timesteps=args.steps, log_interval=1)
            candidate = output / 'candidate.zip'
            model.save(str(candidate))
            manifest['candidate_sha256'] = file_hash(candidate)
            manifest['training_replayed_scans'] = env._proxy.replayed_frames
            manifest['training_low_coverage_scans'] = env._proxy.low_coverage_frames
            (output / 'experiment.json').write_text(json.dumps(manifest, indent=2) + '\n')
        finally:
            env.close()
        audit('after', model, writer, stream)
    pipeline.make_env = make_env


if __name__ == '__main__':
    main()
