"""Deterministic eight-lane scenario; no robot or tracker state is consumed."""
import math
import xml.etree.ElementTree as ET

ROBOT_MAX_SPEED = 0.22
SPEED_LIMIT = 0.44  # Independent obstacle cap, strictly below 0.45 m/s.
BELT_SPEED = 0.42
BELT_INTERVAL = 6.0  # one new person per belt every 6 s, 2.52 m apart
BELT_EDGE_Y = 3.4  # 0.09 m cylinder-to-wall clearance at the inner wall y=3.68.
# Eight lanes 1.8 m apart between the start (x = 0) and the goal (x = 15):
# belt, tilted belt, two harmonic sweeps, arc, mirrored faster arc,
# stop-and-go, and a smoothly fast-slow-fast walker.
LANE_CENTERS_X = (1.2, 3.0, 4.8, 6.6, 8.4, 10.2, 12.0, 13.8)
# Belt 2 births are offset by half an interval from belt 1.
BELT_LANES = ((LANE_CENTERS_X[0], 0., 0.), (LANE_CENTERS_X[1], math.radians(10), BELT_INTERVAL / 2))
AMPLITUDE = 1.8
ARC_SPAN = math.pi / 4
ARC_RADIUS = 2 * AMPLITUDE / ARC_SPAN
ARC_SPEED = .40
# The second arc bends the other way (its ends lean toward the goal) and is
# a little faster.
ARC2_SPEED = .43
STOP_GO_SPEED = .40
STOP_DWELL = 3.0
# Variable-speed walker: one-way passages from y = +3.4 to y = -3.4, one person
# at a time. Speed v(age) = mean + swing * cos(2 pi age / duration): fast at
# entry, slowest (0.10 m/s) when crossing the route at y = 0, fast again at
# exit. Acceleration is smooth (at most 0.038 m/s^2); the walker never stops.
VARY_MEAN_SPEED = .26
VARY_SWING = .16
VARY_DURATION = 2 * BELT_EDGE_Y / VARY_MEAN_SPEED


def vary_offset(age):
    """Distance travelled `age` seconds into a variable-speed passage."""
    return (VARY_MEAN_SPEED * age
            + VARY_SWING * VARY_DURATION / (2 * math.pi) * math.sin(2 * math.pi * age / VARY_DURATION))


def positions(seconds):
    """Return active model names and XY positions at simulation time seconds.

    Negative birth times prefill the belts. Names identify an entire passage,
    never a recycled body. Spawn and removal are lifecycle events, not motion.
    """
    result = {}
    for belt, (x, tilt, phase) in enumerate(BELT_LANES):
        length = 2 * BELT_EDGE_Y / math.cos(tilt)
        duration = length / BELT_SPEED
        latest = math.floor((seconds - phase) / BELT_INTERVAL)
        # Every passage born within the last `duration` seconds is still on the belt.
        for generation in range(latest - math.ceil(duration / BELT_INTERVAL), latest + 1):
            age = seconds - (phase + generation * BELT_INTERVAL)
            if 0 <= age < duration:
                offset = -length / 2 + BELT_SPEED * age
                result[f'crowd_obstacle_belt{belt + 1}_{generation}'] = (
                    x + math.sin(tilt) * offset, math.cos(tilt) * offset)
    for index, (x, peak, phase) in enumerate(((LANE_CENTERS_X[2], .36, .7),
                                             (LANE_CENTERS_X[3], .42, 2.2))):
        result[f'crowd_obstacle_shm{index + 1}'] = (
            x, AMPLITUDE * math.sin(peak / AMPLITUDE * seconds + phase))
    # Smoothly reverse at the ends of a 45-degree arc, with 3.6 m arc length.
    angle = ARC_SPAN / 2 * math.sin(ARC_SPEED / AMPLITUDE * seconds + 1.1)
    result['crowd_obstacle_arc'] = (
        LANE_CENTERS_X[4] + ARC_RADIUS * (math.cos(angle) - 1), ARC_RADIUS * math.sin(angle))
    # Each half-cycle has two moves and two dwells, including a centerline stop.
    move = AMPLITUDE / STOP_GO_SPEED
    half_cycle = 2 * (move + STOP_DWELL)
    phase = seconds % (2 * half_cycle)
    direction = 1. if phase < half_cycle else -1.
    phase %= half_cycle
    if phase < move:
        y = -AMPLITUDE + STOP_GO_SPEED * phase
    elif phase < move + STOP_DWELL:
        y = 0.
    elif phase < 2 * move + STOP_DWELL:
        y = STOP_GO_SPEED * (phase - move - STOP_DWELL)
    else:
        y = AMPLITUDE
    result['crowd_obstacle_stop_go'] = (LANE_CENTERS_X[6], direction * y)
    # Mirrored arc: same 3.6 m arc length, ends bent toward +x, own phase.
    angle = ARC_SPAN / 2 * math.sin(ARC2_SPEED / AMPLITUDE * seconds + 2.6)
    result['crowd_obstacle_arc2'] = (
        LANE_CENTERS_X[5] - ARC_RADIUS * (math.cos(angle) - 1), ARC_RADIUS * math.sin(angle))
    # Variable-speed walker; a new passage starts as the previous one leaves.
    generation = math.floor(seconds / VARY_DURATION)
    age = seconds - generation * VARY_DURATION
    result[f'crowd_obstacle_vary_{generation}'] = (LANE_CENTERS_X[7], BELT_EDGE_Y - vary_offset(age))
    return result


def add_model(parent, name, xy):
    from simulation.world import body, element, OBSTACLE_COLORS
    model = element(parent, 'model', name=name)
    # Prescribed kinematic fixtures: pose commands move visual AND collision
    # geometry. Contact terminates the trial; these are not force-driven people.
    element(model, 'static', 'true')
    element(model, 'pose', f'{xy[0]} {xy[1]} 0.32 0 0 0')
    link = element(model, 'link', name='body')
    color = (0 if 'belt1' in name else 1 if 'belt2' in name else
             2 if 'shm1' in name else 3 if 'shm2' in name else
             6 if 'arc2' in name else 4 if 'arc' in name else
             7 if 'vary' in name else 5)
    body(link, 'cylinder', {'radius': '0.19', 'length': '0.60'}, OBSTACLE_COLORS[color])
    return model


def add_robot_contacts(target):
    """Keep contact sensors on the persistent robot, not deleted belt bodies.

    Persistent robot sensors avoid sensor teardown during belt lifecycle events.
    The independent footprint referee also covers missed contact messages.
    """
    from simulation.world import element
    tree = ET.parse(target)
    for link in tree.findall('model/link'):
        collisions = link.findall('collision')
        if not collisions:
            continue
        sensor = element(link, 'sensor', name='mixed_contact', type='contact')
        contact = element(sensor, 'contact')
        for collision in collisions:
            element(contact, 'collision', collision.get('name'))
        element(contact, 'topic', '/scenario/landmark_contacts')
        element(sensor, 'always_on', 'true')
        element(sensor, 'update_rate', '50')
    tree.write(target, encoding='unicode', xml_declaration=True)


def model_sdf(name, xy):
    root = ET.Element('sdf', version='1.9')
    add_model(root, name, xy)
    return ET.tostring(root, encoding='unicode')


def run(node):
    """Drive Gazebo's documented UserCommands services from ROS simulation time."""
    import rclpy
    from gz.transport13 import Node
    from gz.msgs10.boolean_pb2 import Boolean
    from gz.msgs10.entity_pb2 import Entity
    from gz.msgs10.entity_factory_pb2 import EntityFactory
    from gz.msgs10.pose_v_pb2 import Pose_V

    transport = Node()
    active = set(positions(0.))  # These models are already in arena.sdf.
    last = -1.

    def request(service, message):
        ok, reply = transport.request('/world/crowd/' + service, message,
                                      type(message), Boolean, 1000)
        if not ok or not reply.data:
            raise RuntimeError(f'Gazebo {service} failed; scenario cannot continue safely')

    def update():
        nonlocal last
        now = node.get_clock().now().nanoseconds * 1e-9
        if now <= last:
            return
        target = positions(now)
        for name in sorted(active - target.keys()):
            request('remove', Entity(name=name, type=Entity.MODEL))
            active.remove(name)
            node.get_logger().info(f'Removed {name} at {now:.2f} s')
        for name in sorted(target.keys() - active):
            request('create', EntityFactory(sdf=model_sdf(name, target[name])))
            active.add(name)
            node.get_logger().info(f'Spawned {name} at {now:.2f} s')
        message = Pose_V()
        for name, (x, y) in target.items():
            pose = message.pose.add(name=name)
            pose.position.x, pose.position.y, pose.position.z = x, y, .32
            pose.orientation.w = 1.
        request('set_pose_vector', message)
        last = now

    node.create_timer(.02, update)
    rclpy.spin(node)
