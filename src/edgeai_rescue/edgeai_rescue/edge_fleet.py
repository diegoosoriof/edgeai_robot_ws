"""Configuration for the local Edge simulation fleet."""

from dataclasses import dataclass
import re

import yaml

from .edge_wire import development_port, real


MAX_ROBOTS = 4
LOOPBACK = '127.0.0.1'


@dataclass(frozen=True)
class FleetProfile:
    entries: list
    telemetry_endpoint: tuple[str, int] | None = None


def validate_robot_id(robot):
    if not isinstance(robot, str) or not re.fullmatch(r'[A-Za-z_][A-Za-z0-9_]{0,127}', robot):
        raise ValueError(f'Invalid robot ID: {robot!r}')
    return robot


def profile_endpoint(value):
    if not isinstance(value, str) or not re.fullmatch(r'127\.0\.0\.1:[0-9]{1,5}', value):
        raise ValueError('Fleet control_endpoint must be 127.0.0.1:PORT')
    return LOOPBACK, development_port(value.split(':')[1])


def resolve_fleet(config, entries):
    """Resolve enabled endpoints and starts, keeping the declared robot order."""
    starts = {**(config.get('additional_robots') or {}), **config['robots']}
    endpoints = {}
    seen_robots, seen_endpoints, domains = set(), set(), set()
    for robot, endpoint, enabled, domain in entries:
        validate_robot_id(robot)
        if robot not in starts:
            raise ValueError(f'Robot {robot!r} has no configured start')
        if robot in seen_robots or endpoint in seen_endpoints:
            raise ValueError('Fleet robot IDs and endpoints must be unique')
        seen_robots.add(robot)
        seen_endpoints.add(endpoint)
        if enabled:
            start = starts[robot]
            if not isinstance(start, dict) or not all(real(start.get(key)) for key in ('x', 'y', 'yaw')):
                raise ValueError(f'Robot {robot!r} requires finite x, y and yaw start coordinates')
            if domain is not None and domain in domains:
                raise ValueError('Enabled robots must have unique explicit ROS domain IDs')
            domains.add(domain)
            endpoints[robot] = endpoint
    if len(domains) > 1 and None in domains:
        raise ValueError('Specify ROS domain IDs for all enabled robots or omit them for all')
    if not 1 <= len(endpoints) <= MAX_ROBOTS:
        raise ValueError(f'Choose one to {MAX_ROBOTS} enabled robots')
    return {robot: starts[robot] for robot in endpoints}, endpoints


def read_profile(path):
    profile = yaml.safe_load(path.read_text())
    common = {'version', 'transport', 'robots'}
    if (not isinstance(profile, dict) or not common <= profile.keys()
            or type(profile['version']) is not int or profile['version'] != 1
            or profile['transport'] not in ('simulation_tcp', 'simulation_http_tcp')
            or not isinstance(profile['robots'], list)):
        raise ValueError('Expected a version 1 simulation_tcp or simulation_http_tcp profile with a robots list')
    split = profile['transport'] == 'simulation_http_tcp'
    if set(profile) != (common | {'telemetry_endpoint'} if split else common):
        raise ValueError('Only simulation_http_tcp requires a telemetry_endpoint')
    telemetry = profile_endpoint(profile['telemetry_endpoint']) if split else None
    entries = []
    for robot in profile['robots']:
        if (not isinstance(robot, dict) or not {'id', 'control_endpoint'} <= robot.keys()
                or set(robot) - {'id', 'control_endpoint', 'enabled', 'ros_domain_id'}):
            raise ValueError('Fleet robot requires id and control_endpoint')
        enabled, domain = robot.get('enabled', True), robot.get('ros_domain_id')
        if type(enabled) is not bool:
            raise ValueError('Fleet enabled must be Boolean')
        if 'ros_domain_id' in robot and (type(domain) is not int or not 0 <= domain <= 232):
            raise ValueError('ROS domain ID must be an integer from 0 to 232')
        endpoint = profile_endpoint(robot['control_endpoint'])
        if endpoint == telemetry:
            raise ValueError('Telemetry endpoint must differ from every command endpoint')
        entries.append((robot['id'], endpoint, enabled, domain))
    return FleetProfile(entries, telemetry)


def load_profile(path, config):
    return resolve_fleet(config, read_profile(path).entries)
