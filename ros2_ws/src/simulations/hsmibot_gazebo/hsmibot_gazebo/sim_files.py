"""Write SIM-only FULL Gateway files. Never used by REAL_ROBOT bring-up."""

from __future__ import annotations

from datetime import datetime, timedelta, timezone
import json
import os
from pathlib import Path


def materialize_start_pose(source: Path, destination: Path | None = None) -> Path:
    """Copy package pose data to a regular file.

    colcon --symlink-install leaves share/config as a symlink. START admission
    rejects symlinks, so AMCL never receives set_initial_pose and never
    publishes map -> odom. The copy is the file Gateway and Nav2 both read.
    """
    source = Path(source)
    payload = source.read_bytes()
    if not payload.strip():
        raise ValueError('empty start pose')
    destination = Path(destination) if destination is not None else Path('/tmp/hsmibot-sim-start/sim-start-pose.json')
    destination.parent.mkdir(parents=True, exist_ok=True)
    os.chmod(destination.parent, 0o700)
    temporary = destination.with_name(destination.name + '.tmp')
    for path in (temporary, destination):
        if path.is_symlink():
            path.unlink()
    temporary.write_bytes(payload)
    os.chmod(temporary, 0o600)
    os.replace(temporary, destination)
    if destination.is_symlink() or not destination.is_file():
        raise ValueError('materialized START pose must be a regular file')
    return destination


def prepare(root: Path) -> dict:
    root = Path(root)
    root.mkdir(parents=True, exist_ok=True)
    os.chmod(root, 0o700)
    inbox = root / 'inbox'
    (inbox / 'out').mkdir(parents=True, exist_ok=True)
    state = root / 'state'
    state.mkdir(exist_ok=True)
    os.chmod(state, 0o700)
    ca = root / 'ca.pem'
    ca.write_text('SIMULATION PLACEHOLDER CA\n')
    password = root / 'robot-password'
    password.write_text('simulation-password\n')
    os.chmod(password, 0o600)
    until = (datetime.now(timezone.utc) + timedelta(hours=12)).strftime('%Y-%m-%dT%H:%M:%SZ')
    review = {
        'broker_host': 'localhost',
        'broker_port': 8883,
        'topic_prefix': 'hsmibot/v2',
        'robot_id': 'hsmibot',
        'robot_username': 'hsmibot-robot',
        'backend_username': 'hsmibot-backend-active',
        'single_backend_acl_verified': True,
        'retained_messages_disabled': True,
        'canonical_database_preserved': True,
        'dds_full_navigation_isolation_verified': True,
        'backend_navigation_lease_verified': True,
        'valid_until': until,
    }
    review_path = root / 'authority-full-review.json'
    review_path.write_text(json.dumps(review))
    os.chmod(review_path, 0o600)
    cfg = {
        'profile': 'full_navigation',
        'enabled': True,
        'broker_host': 'localhost',
        'broker_port': 8883,
        'ca_file': str(ca.resolve()),
        'username': 'hsmibot-robot',
        'password_file': str(password.resolve()),
        'client_id': 'hsmibot-robot',
        'topic_prefix': 'hsmibot/v2',
        'state_dir': str(state.resolve()),
        'authority_review_file': str(review_path.resolve()),
    }
    config_path = root / 'gateway.full.json'
    config_path.write_text(json.dumps(cfg, indent=2))
    os.chmod(config_path, 0o600)
    return {'config': str(config_path), 'inbox': str(inbox), 'state': str(state)}
