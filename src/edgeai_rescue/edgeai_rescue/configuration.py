"""Combine shared arena specifications with Part 2 assignments and tuning."""

from pathlib import Path

import yaml


def load_mission_config(path, arena_share=None, num_robots=None):
    """Load mission.yaml merged with the shared arena robots and targets.

    ``num_robots`` (1-4) selects the first N robots. Robots beyond the shared
    arena starts are taken, in order, from the mission file's ``additional_robots``.
    """
    if arena_share is None:
        from ament_index_python.packages import get_package_share_directory
        arena_share = get_package_share_directory('edgeai_robot_description')
    arena_config = Path(arena_share) / 'config'
    config = yaml.safe_load(Path(path).read_text())
    # Explicit overrides in a custom mission file remain supported.
    config.setdefault('robots', yaml.safe_load((arena_config / 'rescue_robots.yaml').read_text()))
    if num_robots:
        num_robots = int(num_robots)
        if not 1 <= num_robots <= 4:
            raise ValueError('num_robots must be between 1 and 4')
        robots = dict(config['robots'])
        for name, start in (config.get('additional_robots') or {}).items():
            robots.setdefault(name, start)
        if len(robots) < num_robots:
            raise ValueError(f'{num_robots} robots requested but only {len(robots)} start poses are '
                             'configured; add them under additional_robots in the mission file')
        config['robots'] = dict(list(robots.items())[:num_robots])
    targets = yaml.safe_load((arena_config / 'rescue_targets.yaml').read_text())['targets']
    config['targets'] = {
        name: {**targets[name], **settings} for name, settings in config['targets'].items()
    }
    return config
