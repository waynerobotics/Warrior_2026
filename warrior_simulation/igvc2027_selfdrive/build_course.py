#!/usr/bin/env python3
"""Build the IGVC 2027 Self Drive training course and its test scenarios.

Outputs (all regenerated; do not edit by hand):
  scene.json                                   shared scene (site reused by URI)
  warrior_gazebo/models/igvc2027_selfdrive_assets/
      model.sdf                                the static course (site + paint)
      meshes/, textures/                       paint and prop geometry, sign art
  warrior_gazebo/worlds/igvc2027_selfdrive.world            course only
  warrior_gazebo/worlds/igvc2027_selfdrive_<scenario>.world course + props
  warrior_selfdrive_eval/config/scenarios.json referee/oracle definitions (ENU)
"""

import argparse
import importlib.util
import json
import math
from pathlib import Path
import sys
import xml.etree.ElementTree as ET

import yaml

HERE = Path(__file__).resolve().parent
SIM = HERE.parent
sys.path.insert(0, str(HERE))
from network import Network, polyline_length  # noqa: E402
from scenarios import BUMPER, build_scenarios  # noqa: E402


def load(name, path):
    spec = importlib.util.spec_from_file_location(name, path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


exporter = load('export_igvc2027_gazebo', SIM / 'tools/export_igvc2027_gazebo.py')
autonav = load('igvc2027_build_course', SIM / 'igvc2027/build_course.py')
SiteModel = autonav.SiteModel

WORLDS = SIM / 'warrior_gazebo/worlds'
ASSETS = SIM / 'warrior_gazebo/models/igvc2027_selfdrive_assets'
SOURCE_ASSETS = 'igvc2027_assets'
SCENARIO_FILE = SIM / 'warrior_selfdrive_eval/config/scenarios.json'
WORLD_NAME = 'igvc2027_selfdrive'
SITE_ROLES = ('ground', 'terrain', 'curb', 'context')
PAINT_Z = 0.012
HIDDEN_Z = -20.0
FONT = Path(sys.prefix) / 'fonts/Ubuntu-B.ttf'

# Robot geometry the referee needs (base_footprint frame).
FOOTPRINT = [[0.69, 0.13], [-0.23, 0.66], [-0.46, 0.53], [-0.46, -0.53], [-0.23, -0.66],
             [0.69, -0.13]]
WHEELS = [[0.545, 0.002], [-0.272, 0.474], [-0.272, -0.470]]


class Frame:
    """Local course (u, v) <-> shared ENU."""

    def __init__(self, origin, heading_deg):
        self.ox, self.oy = origin
        self.th = math.radians(heading_deg)
        self.c, self.s = math.cos(self.th), math.sin(self.th)

    def xy(self, p):
        return [self.ox + self.c * p[0] - self.s * p[1], self.oy + self.s * p[0] + self.c * p[1]]

    def vec(self, d):
        return [self.c * d[0] - self.s * d[1], self.s * d[0] + self.c * d[1]]

    def yaw(self, yaw):
        return math.atan2(math.sin(yaw + self.th), math.cos(yaw + self.th))


def r(values, digits=3):
    if isinstance(values, (list, tuple)):
        return [r(v, digits) for v in values]
    return round(float(values), digits)


def densify(points, step=0.5):
    out = [list(points[0])]
    for a, b in zip(points, points[1:]):
        n = max(1, math.ceil(math.dist(a, b) / step))
        out += [[a[0] + (b[0] - a[0]) * i / n, a[1] + (b[1] - a[1]) * i / n]
                for i in range(1, n + 1)]
    return out


def clip_outside(points, inside):
    """Split a polyline into the runs that are not inside()."""
    runs, current = [], []
    for p in densify(points, 0.1):
        if inside(p):
            if len(current) > 1:
                runs.append(current)
            current = []
        else:
            current.append(p)
    if len(current) > 1:
        runs.append(current)
    return runs


# ---- paint -------------------------------------------------------------------
def paint_mesh(lines, width, frame, site):
    """Merge draped ribbons into one mesh (world coordinates, pose 0)."""
    vertices, faces = [], []
    for line in lines:
        closed = len(line) > 2 and math.dist(line[0], line[-1]) < 1e-6
        pts = densify(line, 0.5)
        world = [frame.xy(p) for p in pts]
        world = [[x, y, site.surface_height(x, y) + PAINT_Z] for x, y in world]
        v, f, _ = exporter.ribbon_mesh(world, width, closed)
        base = len(vertices)
        vertices += v
        faces += [[base + i for i in face] for face in f]
    triangles = [t for face in faces for t in
                 ([face[0], face[1], face[2]], [face[0], face[2], face[3]])]
    return dict(vertices=r(vertices, 4), triangles=triangles)


# ---- prop geometry -----------------------------------------------------------
SIGN_SPECS = {
    # variant: (shape, plate width, plate height, texture)
    'stop': ('octagon', 0.6096, 0.6096, 'sign_stop.png'),
    'stop_blue': ('octagon', 0.6096, 0.6096, 'sign_stop_blue.png'),
    'soup': ('octagon', 0.6096, 0.6096, 'sign_soup.png'),
    'igvc': ('rect', 0.6096, 0.6096, 'sign_igvc.png'),
    'one_way': ('rect', 0.9144, 0.3048, 'sign_one_way.png'),
}


def plate_outline(shape, w, h):
    if shape == 'octagon':
        rad = w / 2 / math.cos(math.pi / 8)
        return [(rad * math.cos(math.pi / 8 + k * math.pi / 4),
                 rad * math.sin(math.pi / 8 + k * math.pi / 4)) for k in range(8)]
    return [(w / 2, h / 2), (-w / 2, h / 2), (-w / 2, -h / 2), (w / 2, -h / 2)][::-1]


def write_sign_meshes(asset_dir):
    """Front (textured, normal +x) and back plates in the model's y-z plane."""
    for shape, w, h in {(s, w, h) for s, w, h, _ in SIGN_SPECS.values()}:
        outline = plate_outline(shape, w, h)
        # outline is CCW in (y, z) -> front normal +x. Texture u follows +y
        # (the viewer's right when facing the sign), v follows +z.
        front = [[0.006, y, z] for y, z in outline]
        uvs = [[(y + w / 2) / w, (z + h / 2) / h] for y, z in outline]
        name = f'sign_{shape}_{w:.3f}x{h:.3f}'.replace('.', '_')
        exporter.write_collada(asset_dir / 'meshes' / f'{name}_front.dae', front,
                               [list(range(len(front)))], uvs)
        back = [[-0.006, y, z] for y, z in reversed(outline)]
        exporter.write_collada(asset_dir / 'meshes' / f'{name}_back.dae', back,
                               [list(range(len(back)))], [[0, 0]] * len(back))


def sign_mesh_name(variant, part):
    shape, w, h, _ = SIGN_SPECS[variant]
    return f'sign_{shape}_{w:.3f}x{h:.3f}'.replace('.', '_') + f'_{part}.dae'


def write_torus(path, major=0.25, minor=0.085, n=32, m=12):
    vertices, faces = [], []
    for i in range(n):
        a = 2 * math.pi * i / n
        for j in range(m):
            b = 2 * math.pi * j / m
            rr = major + minor * math.cos(b)
            vertices.append([rr * math.cos(a), rr * math.sin(a), minor * math.sin(b)])
    for i in range(n):
        for j in range(m):
            p, q = i * m + j, ((i + 1) % n) * m + j
            p2, q2 = i * m + (j + 1) % m, ((i + 1) % n) * m + (j + 1) % m
            faces.append([p, q, q2, p2])
    exporter.write_collada(path, vertices, faces, [[v[0], v[1]] for v in vertices])


def write_sign_textures(asset_dir):
    from PIL import Image, ImageDraw, ImageFont

    def font(size):
        try:
            return ImageFont.truetype(str(FONT), size)
        except OSError:
            return ImageFont.load_default(size)

    def centred(draw, box, text, size, fill):
        f = font(size)
        left, top, right, bottom = draw.textbbox((0, 0), text, font=f)
        x = (box[0] + box[2] - (right - left)) / 2 - left
        y = (box[1] + box[3] - (bottom - top)) / 2 - top
        draw.text((x, y), text, font=f, fill=fill)

    def octagon(colour, text, text_colour=(255, 255, 255), size=190):
        n = 512
        im = Image.new('RGB', (n, n), colour)
        d = ImageDraw.Draw(im)
        rad = n / 2 / math.cos(math.pi / 8)
        for inset, fill in ((0.0, (255, 255, 255)), (0.045, colour)):
            rr = rad * (1 - inset)
            d.polygon([(n / 2 + rr * math.cos(math.pi / 8 + k * math.pi / 4),
                        n / 2 - rr * math.sin(math.pi / 8 + k * math.pi / 4)) for k in range(8)],
                      fill=fill)
        centred(d, (0, 0, n, n), text, size, text_colour)
        return im

    textures = asset_dir / 'textures'
    textures.mkdir(parents=True, exist_ok=True)
    octagon((190, 16, 22), 'STOP').save(textures / 'sign_stop.png')
    octagon((20, 70, 170), 'STOP').save(textures / 'sign_stop_blue.png')
    octagon((190, 16, 22), 'SOUP', size=170).save(textures / 'sign_soup.png')
    im = Image.new('RGB', (512, 512), (250, 250, 250))
    d = ImageDraw.Draw(im)
    d.rectangle((14, 14, 497, 497), outline=(20, 20, 20), width=14)
    centred(d, (0, 40, 512, 300), 'IGVC', 170, (20, 60, 140))
    centred(d, (0, 300, 512, 470), '2027', 120, (190, 16, 22))
    im.save(textures / 'sign_igvc.png')
    im = Image.new('RGB', (768, 256), (15, 15, 15))
    d = ImageDraw.Draw(im)
    d.rectangle((10, 10, 757, 245), outline=(250, 250, 250), width=8)
    # Arrow points left: the permitted direction for the FIII.2 left turn.
    d.polygon([(698, 98), (208, 98), (208, 52), (68, 128), (208, 204), (208, 158), (698, 158)],
              fill=(250, 250, 250))
    centred(d, (228, 98, 678, 158), 'ONE WAY', 52, (15, 15, 15))
    im.save(textures / 'sign_one_way.png')


# ---- SDF props -----------------------------------------------------------------
E = exporter.element
N = exporter.numbers


def material(parent, color, roughness=0.6, texture=None, metal=0.0, emissive=None):
    m = E(parent, 'material')
    E(m, 'ambient', N(color))
    E(m, 'diffuse', N(color))
    E(m, 'specular', '0.1 0.1 0.1 1')
    if emissive:
        E(m, 'emissive', N(emissive))
    pbr = E(E(m, 'pbr'), 'metal')
    E(pbr, 'roughness', str(roughness))
    E(pbr, 'metalness', str(metal))
    if texture:
        E(pbr, 'albedo_map', texture)


def visual(link, name, geometry, pose, color, **kw):
    v = E(link, 'visual', name=name)
    E(v, 'pose', N(pose))
    geometry(E(v, 'geometry'))
    material(v, color, **kw)
    return v


def cylinder(radius, length):
    def build(g):
        c = E(g, 'cylinder')
        E(c, 'radius', str(radius))
        E(c, 'length', str(length))
    return build


def box(size):
    return lambda g: E(E(g, 'box'), 'size', N(size))


def sphere(radius):
    return lambda g: E(E(g, 'sphere'), 'radius', str(radius))


def mesh(uri):
    return lambda g: E(E(g, 'mesh'), 'uri', uri)


def collision(link, name, geometry, pose):
    c = E(link, 'collision', name=name)
    E(c, 'pose', N(pose))
    geometry(E(c, 'geometry'))


ORANGE = [0.94, 0.21, 0.025, 1]
WHITE = [0.92, 0.92, 0.9, 1]
RUBBER = [0.03, 0.03, 0.03, 1]
METAL = [0.5, 0.52, 0.55, 1]


def prop_model(prop, z, uri_root):
    """One prop as an SDF <model>; hidden props start below the ground."""
    kind = prop['type']
    hidden = prop.get('hidden', False)
    pose = [prop['x'], prop['y'], HIDDEN_Z if hidden else z, 0, 0, prop['yaw']]
    model = ET.Element('model', name=prop['name'])
    # Static even when the referee moves it: set_pose teleports static models
    # in Fortress, while free bodies fall regardless of <gravity>false</gravity>.
    E(model, 'static', 'true')
    E(model, 'pose', N(pose))
    link = E(model, 'link', name='link')
    if kind == 'barrel':
        visual(link, 'body', cylinder(0.29, 0.82), [0, 0, 0.46, 0, 0, 0], ORANGE, roughness=0.5)
        visual(link, 'foot', cylinder(0.36, 0.07), [0, 0, 0.035, 0, 0, 0], RUBBER, roughness=0.9)
        visual(link, 'lid', cylinder(0.285, 0.025), [0, 0, 0.88, 0, 0, 0], RUBBER, roughness=0.9)
        for j, zz in enumerate((0.30, 0.63)):
            visual(link, f'reflector_{j}', cylinder(0.294, 0.16), [0, 0, zz, 0, 0, 0], WHITE,
                   roughness=0.3)
        collision(link, 'collision', cylinder(0.30, 0.9), [0, 0, 0.45, 0, 0, 0])
    elif kind == 'mannequin':
        skin, pants, shirt = [0.78, 0.6, 0.48, 1], [0.12, 0.14, 0.22, 1], [0.25, 0.25, 0.28, 1]
        vest = [1.0, 0.42, 0.0, 1]
        for side in (-1, 1):
            visual(link, f'leg_{side + 1}', cylinder(0.075, 0.86), [0, side * 0.1, 0.43, 0, 0, 0],
                   pants)
            visual(link, f'arm_{side + 1}', cylinder(0.05, 0.62), [0, side * 0.27, 1.13, 0, 0, 0],
                   shirt)
        visual(link, 'torso', box([0.22, 0.42, 0.6]), [0, 0, 1.16, 0, 0, 0], shirt)
        visual(link, 'vest', box([0.25, 0.45, 0.46]), [0, 0, 1.2, 0, 0, 0], vest,
               emissive=[0.25, 0.1, 0, 1])
        visual(link, 'stripe', box([0.255, 0.455, 0.05]), [0, 0, 1.08, 0, 0, 0],
               [0.85, 0.85, 0.8, 1],
               roughness=0.2)
        visual(link, 'neck', cylinder(0.05, 0.08), [0, 0, 1.49, 0, 0, 0], skin)
        visual(link, 'head', sphere(0.11), [0, 0, 1.62, 0, 0, 0], skin)
        collision(link, 'collision', cylinder(0.25, 1.7), [0, 0, 0.85, 0, 0, 0])
    elif kind == 'tire':
        visual(link, 'tire', mesh(f'{uri_root}/meshes/tire.dae'), [0, 0, 0.085, 0, 0, 0], RUBBER,
               roughness=0.95)
        visual(link, 'rim', cylinder(0.17, 0.12), [0, 0, 0.085, 0, 0, 0], METAL, metal=0.6,
               roughness=0.4)
        collision(link, 'collision', cylinder(0.335, 0.17), [0, 0, 0.085, 0, 0, 0])
    elif kind == 'pothole':
        visual(link, 'disk', cylinder(prop['radius'], 0.004), [0, 0, PAINT_Z + 0.002, 0, 0, 0],
               [0.95, 0.95, 0.93, 1], roughness=0.5)
    elif kind == 'tape':
        visual(link, 'tape', box([prop['width'], prop['length'], 0.003]),
               [0, 0, PAINT_Z + 0.003, 0, 0, 0], [0.55, 0.56, 0.58, 1], roughness=0.35, metal=0.3)
    elif kind == 'sign':
        variant = prop['variant']
        shape, w, h, texture = SIGN_SPECS[variant]
        centre = prop.get('center_height', 1.83)
        if variant == 'one_way':
            centre -= 0.45
        visual(link, 'post', cylinder(0.03, centre), [-0.03, 0, centre / 2, 0, 0, 0], METAL,
               metal=0.6, roughness=0.4)
        visual(link, 'plate', mesh(f'{uri_root}/meshes/{sign_mesh_name(variant, "front")}'),
               [0, 0, centre, 0, 0, 0], [1, 1, 1, 1], roughness=0.5,
               texture=f'{uri_root}/textures/{texture}')
        visual(link, 'back', mesh(f'{uri_root}/meshes/{sign_mesh_name(variant, "back")}'),
               [0, 0, centre, 0, 0, 0], METAL, metal=0.6, roughness=0.5)
        collision(link, 'collision', cylinder(0.05, centre), [-0.03, 0, centre / 2, 0, 0, 0])
    else:
        raise ValueError(kind)
    return model


# ---- scene ---------------------------------------------------------------------
def site_objects(source, materials_out):
    objects = []
    for obj in source['objects']:
        if obj.get('role') not in SITE_ROLES or obj['id'].startswith('pit_'):
            continue
        item = {k: v for k, v in obj.items() if k not in ('vertices', 'triangles', 'faces', 'uvs')}
        if obj['type'] == 'mesh' or (obj['type'] == 'box' and obj.get('uv_scale_m')):
            mesh = exporter.safe_name(obj['id']) + '.dae'
            item['mesh_uri'] = f'model://{SOURCE_ASSETS}/meshes/{mesh}'
        objects.append(item)
        name = obj.get('material')
        if isinstance(name, str) and name not in materials_out:
            m = dict(source['materials'][name])
            texture = m.pop('albedo', None)
            if texture:
                m['albedo_uri'] = f'model://{SOURCE_ASSETS}/textures/{Path(texture).name}'
            materials_out[name] = m
    return objects


def to_enu_stage(stage, frame):
    out = dict(stage)
    for key in ('bar', 'centreline', 'box'):
        if key in out:
            out[key] = r([frame.xy(p) for p in out[key]])
    if 'dir' in out:
        out['dir'] = r(frame.vec(out['dir']), 6)
    return out


def build(config_path):
    config = yaml.safe_load(config_path.read_text())
    source_path = (config_path.parent / config['source_scene']).resolve()
    source = json.loads(source_path.read_text())
    datum = source['datum']
    frame = Frame(config['placement']['origin_enu'], config['placement']['heading_deg'])
    site = SiteModel(SIM / 'igvc2027/reference', autonav.geographic_transform(datum))
    site.set_surface(next(o for o in source['objects'] if o['role'] == 'ground'))
    net = Network(config['road'], config['parking'])
    scenarios = build_scenarios(net)

    def height(x, y):
        return site.surface_height(x, y)

    # ---- static scene
    materials = {}
    objects = site_objects(source, materials)
    materials['tape'] = dict(color=[0.94, 0.94, 0.9, 1], roughness=0.5)
    materials['tape_yellow'] = dict(color=[0.95, 0.72, 0.08, 1], roughness=0.5)
    bars = []
    for approach in net.approaches():
        near, far, d = net.stop_bar(approach)
        back = [-d[0] * net.bar_width / 2, -d[1] * net.bar_width / 2]
        bars.append([[near[0] + back[0], near[1] + back[1]], [far[0] + back[0], far[1] + back[1]]])
    white = net.white_lines()
    yellow = net.yellow_dashes()
    for name, lines, width, mat in (('paint_white', white, net.tape, 'tape'),
                                    ('paint_stop_bars', bars, net.bar_width, 'tape'),
                                    ('paint_yellow', yellow, net.tape, 'tape_yellow')):
        objects.append(dict(id=name, type='mesh', pose=[0, 0, 0, 0, 0, 0], material=mat,
                            collision=False, role='lane', cast_shadows=False,
                            **paint_mesh(lines, width, frame, site)))

    full = scenarios['full_course']
    sx, sy = frame.xy(full['spawn'][:2])
    spawn = [sx, sy, height(sx, sy) + 0.1, 0, 0, frame.yaw(full['spawn'][2])]
    centre = frame.xy([(net.u0 + net.u1) / 2, (net.v0 + net.v1) / 2])
    eye = frame.xy([net.u0 - 25, net.v0 - 30])
    scene = dict(
        schema_version=1, name=WORLD_NAME, model_name='igvc2027_selfdrive_course', datum=datum,
        provenance=('IGVC 2027 Self Drive training layout reconstructed from the rules; '
                    'not the official course. Site reused from ../igvc2027.'),
        placement=config['placement'], materials=materials, objects=objects, spawn=spawn,
        cameras=[dict(id='Overview', position=[eye[0], eye[1], 70],
                      target=[centre[0], centre[1], height(*centre)]),
                 dict(id='CourseEye', position=[sx - 6, sy, spawn[2] + 2.5],
                      target=[sx + 4, sy, spawn[2]])])
    return config, net, frame, scenarios, scene, height


def export(config, net, frame, scenarios, scene, height):
    uri_root = f'model://{ASSETS.name}'
    base_world = WORLDS / f'{WORLD_NAME}.world'
    exporter.export_course(scene, base_world, ASSETS, HERE)
    # export_course prunes meshes it did not write; add the prop assets after it.
    write_sign_meshes(ASSETS)
    write_torus(ASSETS / 'meshes' / 'tire.dae')
    write_sign_textures(ASSETS)

    # Move the static course into the asset model; worlds include it by URI.
    tree = ET.parse(base_world)
    world = tree.getroot().find('world')
    course = world.find("model[@name='igvc2027_selfdrive_course']")
    world.remove(course)
    model_sdf = ET.Element('sdf', version='1.7')
    model_sdf.append(course)
    exporter.write_xml(ASSETS / 'model.sdf', model_sdf)
    config_xml = ET.parse(ASSETS / 'model.config').getroot()
    config_xml.find('name').text = 'IGVC 2027 Self Drive course'
    config_xml.find('description').text = (
        'Static Self Drive road network on P37 (paint, site reused from igvc2027_assets).')
    exporter.write_xml(ASSETS / 'model.config', config_xml)
    include = ET.Element('include')
    E(include, 'uri', uri_root)
    E(include, 'name', 'igvc2027_selfdrive_course')
    world.append(include)
    exporter.write_xml(base_world, tree.getroot())

    for old in WORLDS.glob(f'{WORLD_NAME}_*.world'):
        old.unlink()
    out = dict(
        schema_version=1, world_name=WORLD_NAME, datum=scene['datum'],
        frame=dict(origin_enu=list(config['placement']['origin_enu']),
                   heading_deg=config['placement']['heading_deg']),
        robot=dict(footprint=FOOTPRINT, wheels=WHEELS, bumper=BUMPER),
        lines=dict(
            white=[r([frame.xy(p) for p in densify(line, 0.5)]) for line in net.white_lines()],
            yellow=[r([frame.xy(p) for p in run])
                    for line in net.centre_lines().values()
                    for run in clip_outside(line, lambda p: any(
                        math.dist(p, x) < net.zone for x in net.intersections.values()))],
            tape_width=net.tape),
        drivable=dict(outer=[r(list(net.outer[0])), r(list(net.outer[1]))],
                      islands=[[r(list(rect)), r(list(radii))]
                               for rect, radii in net.islands.values()],
                      bays=[r(list(b)) for b in net.bays.values()]),
        scenarios={})
    for sid, sc in scenarios.items():
        props = []
        for p in sc['props']:
            x, y = frame.xy([p['u'], p['v']])
            item = {k: v for k, v in p.items() if k not in ('u', 'v')}
            item.update(x=r(x), y=r(y), z=r(height(x, y)), yaw=r(frame.yaw(p['yaw']), 4))
            props.append(item)
        tree = ET.parse(base_world)
        world = tree.getroot().find('world')
        for p in props:
            world.append(prop_model(p, p['z'], uri_root))
        world_file = f'{WORLD_NAME}_{sid}.world'
        exporter.write_xml(WORLDS / world_file, tree.getroot())

        route = []
        for u, v, yaw, s in sc['route']:
            x, y = frame.xy([u, v])
            route.append([r(x), r(y), r(frame.yaw(yaw), 4), r(s)])
        sx, sy, syaw = route[0][:3]
        events = []
        for event in sc['events']:
            e = dict(event)
            for key in ('hidden', 'target'):
                if key in e:
                    x, y = frame.xy(e[key][:2])
                    e[key] = [r(x), r(y), r(height(x, y)), r(frame.yaw(e[key][2]), 4)]
            events.append(e)
        steps = []
        for step in sc['steps']:
            s = dict(step)
            s['stages'] = [to_enu_stage(stage, frame) for stage in step['stages']]
            steps.append(s)
        out['scenarios'][sid] = dict(
            id=sid, title=sc['title'], rules=sc['rules'], instruction=sc['instruction'],
            kind=sc['kind'], world=world_file,
            spawn=[sx, sy, r(height(sx, sy) + 0.1), syaw],
            route=route, route_length=route[-1][3], props=props, steps=steps,
            monitors=sc['monitors'], events=events, stops=sc['stops'],
            speed_mph=sc['speed_mph'], time_limit=sc['time_limit'])
    SCENARIO_FILE.parent.mkdir(parents=True, exist_ok=True)
    SCENARIO_FILE.write_text(json.dumps(out, separators=(',', ':')) + '\n')
    return out


def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--config', type=Path, default=HERE / 'course.yaml')
    args = parser.parse_args()
    config, net, frame, scenarios, scene, height = build(args.config)
    (HERE / 'scene.json').write_text(json.dumps(scene, indent=1) + '\n')
    out = export(config, net, frame, scenarios, scene, height)
    loop = polyline_length(net.centre_lines()['loop'])
    print(f'{len(out["scenarios"])} scenarios, loop centreline {loop:.1f} m, '
          f'full course route {out["scenarios"]["full_course"]["route_length"]:.1f} m')


if __name__ == '__main__':
    main()
