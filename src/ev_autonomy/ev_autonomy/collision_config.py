"""Resolve the Collision Monitor profile used by navigation and simulation."""

from pathlib import Path

import yaml


def collision_monitor_files(config_dir, *, approach=False, sglc=False, preview=False,
                            reverse=False, free_goals=False, narrow_preview=False):
    config_dir = Path(config_dir)
    files = [config_dir / 'navigation.yaml']
    if preview:
        files.append(config_dir / 'collision_approach_preview.yaml')
    elif approach:
        files.append(config_dir / 'collision_approach.yaml')
    if sglc:
        files.append(config_dir / 'sglc_preview.yaml')
    if reverse:
        files.append(config_dir / 'collision_reverse.yaml')
        if free_goals and not sglc:
            files.append(config_dir / 'auto_reverse_open.yaml')
    if narrow_preview:
        files.append(config_dir / 'narrow_passage_preview.yaml')
    return files


def collision_monitor_parameters(files):
    def merge(target, overlay):
        for name, value in overlay.items():
            if isinstance(value, dict) and isinstance(target.get(name), dict):
                merge(target[name], value)
            else:
                target[name] = value

    params = {}
    for path in files:
        monitor = yaml.safe_load(path.read_text())['collision_monitor']
        merge(params, monitor['ros__parameters'])
    return params
