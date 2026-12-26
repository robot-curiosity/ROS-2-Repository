"""Nodes must not reuse names that rclpy's Node keeps for itself.

behavior_node had `self._clients = {...}` from Nov 13 to Dec 25, 2026. Every
logic test passed, but the node could not run under ROS.
"""
import ast
import glob
import os

PKG = os.path.join(os.path.dirname(__file__), '..', 'trash_vision')

# rclpy jazzy, node.py: attributes set in Node, and its public names.
ATTRIBUTES = set('''
_allow_undeclared_parameters _clients _clock _context _default_callback_group
_descriptors _guards _logger _logger_service _on_set_parameters_callbacks
_parameter_event_publisher _parameter_overrides _parameter_service _parameters
_post_set_parameters_callbacks _pre_set_parameters_callbacks _publishers
_rate_group _services _subscriptions _time_source _timers
_type_description_service clients context default_callback_group executor
guards handle publishers services subscriptions timers waitables
'''.split())
METHODS = set('''
_wake_executor add_waitable create_client create_publisher create_service
create_subscription create_timer declare_parameter destroy_node get_clock
get_logger get_name get_parameter get_parameters set_parameters
'''.split())


def _node_classes():
    for path in sorted(glob.glob(os.path.join(PKG, '*.py'))):
        with open(path, encoding='utf-8') as f:
            tree = ast.parse(f.read())
        for cls in ast.walk(tree):
            if isinstance(cls, ast.ClassDef) and any(
                    getattr(b, 'id', getattr(b, 'attr', '')) == 'Node'
                    for b in cls.bases):
                yield os.path.basename(path), cls


def _clashes(cls):
    for n in ast.walk(cls):
        if isinstance(n, ast.Attribute) and isinstance(n.ctx, ast.Store) \
                and getattr(n.value, 'id', '') == 'self' \
                and n.attr in ATTRIBUTES:
            yield 'self.%s (line %d)' % (n.attr, n.lineno)
        if isinstance(n, ast.FunctionDef) and n.name in ATTRIBUTES | METHODS:
            yield 'def %s (line %d)' % (n.name, n.lineno)


def test_no_node_overwrites_an_rclpy_name():
    files = []
    for name, cls in _node_classes():
        files.append(name)
        assert not list(_clashes(cls)), name
    assert {'behavior_node.py', 'arm_node.py', 'sim_node.py',
            'pico_bridge_node.py', 'detector_node.py'} <= set(files)


def test_the_check_finds_the_old_bug():
    cls = ast.parse('class A(Node):\n def f(self):\n  self._clients = {}')
    assert list(_clashes(cls.body[0])) == ['self._clients (line 3)']
