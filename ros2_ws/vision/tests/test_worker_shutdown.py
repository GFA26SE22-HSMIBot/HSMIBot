"""Shutdown-path audit for the vision scripts; source only, no ROS, camera or model access.

The worker modules import cv2, rclpy and cv_bridge at module scope, so their teardown is asserted
from the source tree instead of by running them.
"""
import ast
from pathlib import Path

import pytest

SCRIPTS = Path(__file__).resolve().parents[1] / 'scripts'


def guarded_shutdowns(tree):
    """Return every rclpy.shutdown() call, split into the ones an rclpy.ok() test protects."""
    def shutdowns(node):
        return [call for call in ast.walk(node)
                if isinstance(call, ast.Call) and ast.unparse(call.func) == 'rclpy.shutdown']

    guarded = set()
    for node in ast.walk(tree):
        if isinstance(node, ast.If) and 'rclpy.ok()' in ast.unparse(node.test):
            guarded.update(id(call) for call in shutdowns(node))
    allcalls = shutdowns(tree)
    return [call for call in allcalls if id(call) in guarded], allcalls


@pytest.mark.parametrize('name', sorted(path.name for path in SCRIPTS.glob('*.py')))
def test_every_vision_script_shuts_the_ros_context_down_at_most_once(name):
    """An unguarded second shutdown raises RCLError('rcl_shutdown already called')."""
    tree = ast.parse((SCRIPTS / name).read_text(encoding='utf-8'))
    guarded, allcalls = guarded_shutdowns(tree)
    assert len(guarded) == len(allcalls), (
        '%s calls rclpy.shutdown() without an rclpy.ok() guard; Humble\'s SIGINT handler has '
        'already shut the context down by the time the finally block runs' % name)


def test_vision_worker_closes_children_and_the_node_before_the_context():
    """Children and the node must go down while the context is still usable."""
    tree = ast.parse((SCRIPTS / 'vision_worker.py').read_text(encoding='utf-8'))
    main = next(node for node in ast.walk(tree)
                if isinstance(node, ast.FunctionDef) and node.name == 'main')
    teardown = next(node.finalbody for node in ast.walk(main)
                    if isinstance(node, ast.Try) and node.finalbody
                    and 'rclpy.shutdown' in ast.unparse(node.finalbody))
    steps = [ast.unparse(call.func) for statement in teardown
             for call in ast.walk(statement) if isinstance(call, ast.Call)]
    assert steps.index('node.close') < steps.index('node.destroy_node') < steps.index('rclpy.ok')
    assert steps.index('rclpy.ok') < steps.index('rclpy.shutdown')
