"""Validate the ROS names used at the command boundaries."""

DRIVE = '/drive'
PREVIEW = '/switch/drive_preview'
CAMERA_COMMAND = '/camera_cmd'
CAMERA_FRAME = '/switch/camera_frame'
CAMERA_OBSERVATION = '/switch/camera_observation'
CONDITIONED_SCAN = '/switch/scan_conditioned'
ESTOP = '/control/estop'
GUARDED_REFERENCE = '/switch/safety/reference'
GUARDED_ESTOP = '/switch/safety/estop'
HARDWARE_TOPICS = frozenset({
    '/commands/motor/current', '/commands/motor/brake', '/commands/motor/speed',
    '/commands/motor/duty_cycle', '/commands/motor/position', '/commands/servo/position',
})
BEV_IMAGE = '/camera/bev/image_raw'
YELLOW_BEV_IMAGE = '/switch/camera/bev_yellow'


def resolve_inputs(node, names, forbidden):
    if any(not name.startswith('/') for name in names.values()):
        raise ValueError('Input topics must be absolute')
    resolved = {key: node.resolve_topic_name(name) for key, name in names.items()}
    topics = set(resolved.values())
    if len(topics) != len(resolved) or topics.intersection(forbidden):
        raise ValueError('Resolved input topics must be distinct and separate from outputs')
    return resolved


def fixed_publisher(node, message_type, topic, depth):
    if node.resolve_topic_name(topic) != topic:
        raise ValueError(f'Output {topic} must not be remapped')
    publisher = node.create_publisher(message_type, topic, depth)
    if publisher.topic_name != topic:
        node.destroy_publisher(publisher)
        raise ValueError(f'Resolved output does not match {topic}')
    return publisher
