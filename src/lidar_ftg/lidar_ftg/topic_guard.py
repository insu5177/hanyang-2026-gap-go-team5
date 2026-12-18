"""Protect the FTG recommendation node from unsafe topic configurations.

This module has no ROS dependency, so it can be tested before deployment.
It is a configuration safeguard, NOT a substitute for vehicle safety systems.
"""

import re

_TOPIC_SEGMENT = re.compile(r'[A-Za-z_][A-Za-z0-9_]*\Z')


def _valid_topic(topic):
    if not isinstance(topic, str) or not topic.startswith('/') or topic == '/':
        raise ValueError('Use a nonempty absolute topic such as /scan_test')
    if any(not _TOPIC_SEGMENT.fullmatch(part) for part in topic[1:].split('/')):
        raise ValueError('Invalid ROS topic name: %r' % (topic,))
    return topic


def validate_topics(scan_topic, command_topic):
    """Return a safe (scan, command) pair or raise ValueError.

    The FTG node always emits recommendations, never the final /drive command.
    Synthetic scan inputs must publish to explicitly test-named outputs.
    """
    scan_topic = _valid_topic(scan_topic)
    command_topic = _valid_topic(command_topic)
    output_basename = command_topic.rsplit('/', 1)[-1]
    input_basename = scan_topic.rsplit('/', 1)[-1]

    # Block /drive and namespaced variants, e.g. /car/drive.
    if output_basename == 'drive':
        raise ValueError('Direct /drive publishing is forbidden for lidar_ftg')
    if scan_topic == command_topic:
        raise ValueError('Input and output topics cannot be the same')

    # A /scan_test-style input must not feed a non-test command topic.
    if input_basename.endswith('_test') and not output_basename.endswith('_test'):
        raise ValueError('Synthetic input requires a *_test output topic')

    return scan_topic, command_topic
