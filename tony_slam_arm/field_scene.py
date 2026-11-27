"""Gazebo fixtures for the three-obstacle field."""
import xml.etree.ElementTree as ET

FLOOR = '0.78 0.78 0.74 1'
WALL = '0.80 0.80 0.80 1'
TAPE = '0.15 0.15 0.15 1'
BLOCK = '0.48 0.48 0.48 1'
YELLOW = '1 0.85 0 1'
MARKER_BITS = (
    '011100',
    '001000',
    '100100',
    '000001',
    '010010',
    '111011',
)


def element(parent, tag, value):
    child = ET.SubElement(parent, tag)
    child.text = ' '.join(map(str, value)) if isinstance(value, (tuple, list)) else str(value)
    return child


def shape(link, kind, name, geometry, *, pose=None, color=None):
    item = ET.SubElement(link, kind, name=name)
    if pose is not None:
        element(item, 'pose', pose)
    body = ET.SubElement(ET.SubElement(item, 'geometry'), geometry[0])
    for key, value in geometry[1].items():
        element(body, key, value)
    if color is not None:
        material = ET.SubElement(item, 'material')
        element(material, 'ambient', color)
        element(material, 'diffuse', color)
    return item


def box(size):
    return 'box', {'size': size}


def link_at(world, name, position, static=True):
    model = ET.SubElement(world, 'model', name=name)
    element(model, 'static', str(static).lower())
    element(model, 'pose', (*position, 0, 0, 0))
    return ET.SubElement(model, 'link', name='body')


def solid(world, name, position, geometry, color):
    link = link_at(world, name, position)
    shape(link, 'collision', 'collision', geometry)
    shape(link, 'visual', 'visual', geometry, color=color)
    return link


def add_direction_marker(link):
    # Rows progress from +Y to -Y in the workpiece frame.
    # The white rim and all cells are visuals attached to the moving part.
    black_side = .043
    cell = black_side / 8
    top = .025
    white = '1 1 1 1'
    black = '0.01 0.01 0.01 1'
    shape(link, 'visual', 'marker_rim', box((.048, .048, .00005)),
          pose=(0, 0, top + .000025, 0, 0, 0), color=white)
    shape(link, 'visual', 'marker_black', box((black_side, black_side, .00005)),
          pose=(0, 0, top + .000075, 0, 0, 0), color=black)
    for row, bits in enumerate(MARKER_BITS):
        for col, bit in enumerate(bits):
            if bit == '1':
                shape(link, 'visual', f'marker_cell_{row}_{col}', box((cell, cell, .00005)),
                      pose=((col - 2.5)*cell, (2.5 - row)*cell, top + .000125, 0, 0, 0),
                      color=white)


def add_pedestal(world, name, xy, floor_top, diameter, height):
    solid(world, name, (*xy, floor_top + height / 2),
          ('cylinder', {'radius': diameter / 2, 'length': height}), BLOCK)
    tape = link_at(world, name + '_tape', (xy[0] + .02, xy[1], floor_top + .0002))
    for axis in range(2):
        for sign in (-1, 1):
            center = [0., 0.]
            center[axis] = sign * .105
            size = (.012, .222, .0002) if axis == 0 else (.222, .012, .0002)
            shape(tape, 'visual', f'edge_{axis}_{sign}', box(size),
                  pose=(*center, 0, 0, 0, 0), color=TAPE)


def add_pickup(world, config, xy, floor_top, mesh):
    height = config['height']
    add_pedestal(world, 'pick_pedestal', xy, floor_top, config['diameter'], height)

    # CAD has two 50 x 50 x 5 mm plates and one 10 x 10 x 40 mm shaft.
    # Three box colliders preserve the gaps around the shaft for the gripper.
    link = link_at(world, 'pick_workpiece', (*xy, floor_top + height + .025), static=False)
    parts = [
        ('bottom_plate', (.05, .05, .005), -.0225),
        ('shaft', (.01, .01, .04), 0.),
        ('top_plate', (.05, .05, .005), .0225),
    ]
    for name, size, z in parts:
        item = shape(link, 'collision', name, box(size), pose=(0, 0, z, 0, 0, 0))
        friction = ET.SubElement(ET.SubElement(ET.SubElement(item, 'surface'), 'friction'), 'ode')
        element(friction, 'mu', 1.2)
        element(friction, 'mu2', 1.2)

    inertial = ET.SubElement(link, 'inertial')
    # 10 g placeholder until the real workpiece is weighed. Uniform density.
    mass = .01
    element(inertial, 'mass', mass)
    inertia = ET.SubElement(inertial, 'inertia')
    total_volume = sum(x*y*z for _, (x, y, z), _ in parts)
    ixx = izz = 0.
    for _, (x, y, z), offset in parts:
        part_mass = mass*x*y*z/total_volume
        ixx += part_mass*((y*y + z*z)/12 + offset*offset)
        izz += part_mass*(x*x + y*y)/12
    for key, value in {'ixx': ixx, 'iyy': ixx, 'izz': izz, 'ixy': 0, 'ixz': 0, 'iyz': 0}.items():
        element(inertia, key, value)
    shape(link, 'visual', 'cad', ('mesh', {'uri': mesh.resolve().as_uri()}), color=YELLOW)
    add_direction_marker(link)


def field_world(template, config, scale, mesh):
    tree = ET.parse(template)
    world = tree.getroot().find('world')
    for model in world.findall('model'):
        world.remove(model)

    sx, sy = scale
    width, length = (config['interior_size'][0]*sx, config['interior_size'][1]*sy)
    center_x = config.get('interior_center_x', 0.) * sx
    thickness = config['wall_thickness']
    floor_top = config['floor_thickness'] / 2
    height = config['robot_height'] + config['wall_clearance']
    center_z = floor_top + height / 2
    floor = solid(world, 'course_floor', (center_x, 0, 0),
                  box((width + 2*thickness, length + 2*thickness, 2*floor_top)), FLOOR)
    friction = ET.SubElement(ET.SubElement(ET.SubElement(
        floor.find('collision'), 'surface'), 'friction'), 'ode')
    element(friction, 'mu', .8)
    element(friction, 'mu2', .8)
    for name, sign in [('north_wall', 1), ('south_wall', -1)]:
        solid(world, name, (center_x, sign*(length + thickness)/2, center_z),
              box((width + 2*thickness, thickness, height)), WALL)
    for name, sign in [('east_wall', 1), ('west_wall', -1)]:
        solid(world, name, (center_x + sign*(width + thickness)/2, 0, center_z),
              box((thickness, length, height)), WALL)
    for obstacle in config['obstacles']:
        x, y = obstacle['center']
        w, l = obstacle['size']
        solid(world, obstacle['name'], (x*sx, y*sy, center_z), box((w*sx, l*sy, height)), BLOCK)

    x, y = config['pickup']['center']
    add_pickup(world, config['pickup'], (x*sx, y*sy), floor_top, mesh)
    x, y = config['placement']
    add_pedestal(world, 'place_pedestal', (x*sx, y*sy), floor_top,
                 config['pickup']['diameter'], config['pickup']['height'])
    return tree
