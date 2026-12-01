#!/usr/bin/env python3
"""Génère les modèles Gazebo des panneaux et du feu à partir des SVG de signs/.

Usage (depuis trafficbot_gazebo/) :
    python3 scripts/gen_signs.py

Dépendances (présentes sur Ubuntu 22.04 desktop) : python3-gi + typelib Rsvg 2.0,
python3-cairo, python3-pil.

Sources (signs/*.svg, aussi utilisées pour imprimer les panneaux réels) :
  stop.svg            octogone            -> models/sign_stop
  sens_interdit.svg   disque              -> models/sign_sens_interdit
  interdit_gauche.svg disque              -> models/sign_interdit_gauche
  interdit_droite.svg disque              -> models/sign_interdit_droite
  feu_rouge.svg       rectangle (rouge allumé, vert éteint) -> models/traffic_light_rouge
  feu_vert.svg        rectangle (vert allumé, rouge éteint) -> models/traffic_light_vert

Pour chaque modèle : materials/textures/<nom>.png (rendu du SVG), meshes/<nom>.obj
+ .mtl (forme exacte, texturée devant, grise derrière), model.sdf, model.config.
La face regarde vers +X du modèle. Les noms de fichiers et de matériaux sont
propres à chaque modèle : Gazebo les met en cache par nom.
"""

import math
import os
import warnings

import cairo
import gi
from PIL import Image

gi.require_version('Rsvg', '2.0')
from gi.repository import Rsvg  # noqa: E402

# get_dimensions / render_cairo sont dépréciés mais seuls disponibles avec librsvg 2.52
warnings.filterwarnings('ignore', category=DeprecationWarning)

HERE = os.path.dirname(os.path.abspath(__file__))
PKG = os.path.normpath(os.path.join(HERE, '..'))
SVG_DIR = os.path.join(PKG, 'signs')
MODELS = os.path.join(PKG, 'models')

SIGN_SIZE = 0.10          # taille visible des panneaux (diamètre / entre plats), m
LIGHT_WIDTH = 0.08        # largeur du feu, m (hauteur selon le SVG 200 x 312)
CENTER_Z = 0.15           # hauteur du centre (caméra à ~0,13 m)
POLE_RADIUS = 0.004
FACE_THICK = 0.003
TEX_HEIGHT = 512          # résolution de texture (hauteur en px)
SHAPE_FILL = 0.97         # dans les SVG 200 px, la forme occupe 3..197 px
EDGE_MARGIN = 0.995       # maillage très légèrement rentré : pas de liseré de fond

# nom du modèle : (svg, forme)
MODELS_DEF = {
    'sign_stop': ('stop.svg', 'octagon'),
    'sign_sens_interdit': ('sens_interdit.svg', 'disc'),
    'sign_interdit_gauche': ('interdit_gauche.svg', 'disc'),
    'sign_interdit_droite': ('interdit_droite.svg', 'disc'),
    'traffic_light_rouge': ('feu_rouge.svg', 'rect'),
    'traffic_light_vert': ('feu_vert.svg', 'rect'),
}


def render_svg(svg_path, png_path):
    """Rend le SVG en PNG RGB (fond blanc). Renvoie le rapport largeur/hauteur."""
    handle = Rsvg.Handle.new_from_file(svg_path)
    dim = handle.get_dimensions()
    h = TEX_HEIGHT
    w = round(TEX_HEIGHT * dim.width / dim.height)
    surface = cairo.ImageSurface(cairo.FORMAT_ARGB32, w, h)
    ctx = cairo.Context(surface)
    ctx.scale(w / dim.width, h / dim.height)
    handle.render_cairo(ctx)
    tmp = png_path + '.rgba.png'
    surface.write_to_png(tmp)
    rgba = Image.open(tmp).convert('RGBA')
    flat = Image.new('RGB', rgba.size, (255, 255, 255))
    flat.paste(rgba, mask=rgba.split()[3])
    flat.save(png_path)
    os.remove(tmp)
    return dim.width / dim.height


def outline(shape, cw, ch, steps=64):
    """Contour de la forme en mètres, centré, dans un canevas cw x ch (taille du SVG)."""
    if shape == 'rect':
        w, h = cw / 2 * EDGE_MARGIN, ch / 2 * EDGE_MARGIN
        return [(w, -h), (w, h), (-w, h), (-w, -h)]
    r = cw / 2 * SHAPE_FILL * EDGE_MARGIN
    if shape == 'octagon':
        rr = r / math.cos(math.radians(22.5))
        return [(rr * math.cos(math.radians(22.5 + 45 * k)),
                 rr * math.sin(math.radians(22.5 + 45 * k))) for k in range(8)]
    return [(r * math.cos(2 * math.pi * k / steps), r * math.sin(2 * math.pi * k / steps))
            for k in range(steps)]


def write_obj(mesh_dir, name, pts, cw, ch):
    """Face plane dans le plan YZ. Vue depuis +X : droite de l'image = +Y, haut = +Z."""
    t = FACE_THICK / 2
    n = len(pts)
    lines = [f'mtllib {name}.mtl']
    for x in (t, -t):
        lines.append(f'v {x} 0 0')
        lines += [f'v {x} {y:.6f} {z:.6f}' for (y, z) in pts]
    lines.append('vt 0.5 0.5')
    lines += [f'vt {y / cw + 0.5:.6f} {z / ch + 0.5:.6f}' for (y, z) in pts]
    lines += ['vn 1 0 0', 'vn -1 0 0', f'usemtl {name}_front']
    for k in range(n):
        a, b = 2 + k, 2 + (k + 1) % n
        lines.append(f'f 1/1/1 {a}/{a}/1 {b}/{b}/1')
    lines.append(f'usemtl {name}_back')
    c = n + 2
    for k in range(n):
        a, b = c + 1 + k, c + 1 + (k + 1) % n
        lines.append(f'f {c}/1/2 {b}/1/2 {a}/1/2')
    with open(os.path.join(mesh_dir, f'{name}.obj'), 'w') as f:
        f.write('\n'.join(lines) + '\n')
    with open(os.path.join(mesh_dir, f'{name}.mtl'), 'w') as f:
        f.write(f'newmtl {name}_front\nKa 1 1 1\nKd 1 1 1\nKs 0.05 0.05 0.05\n'
                f'map_Kd ../materials/textures/{name}.png\n\n'
                f'newmtl {name}_back\nKa 0.5 0.5 0.5\nKd 0.55 0.55 0.55\nKs 0 0 0\n')


def model_sdf(name, face_bottom):
    return f"""<?xml version="1.0"?>
<sdf version="1.6">
  <model name="{name}">
    <static>true</static>
    <link name="link">
      <collision name="pole_collision">
        <pose>-0.006 0 {face_bottom / 2:.4f} 0 0 0</pose>
        <geometry><cylinder><radius>{POLE_RADIUS}</radius><length>{face_bottom:.4f}</length></cylinder></geometry>
      </collision>
      <visual name="pole">
        <pose>-0.006 0 {face_bottom / 2:.4f} 0 0 0</pose>
        <geometry><cylinder><radius>{POLE_RADIUS}</radius><length>{face_bottom:.4f}</length></cylinder></geometry>
        <material><ambient>0.6 0.6 0.6 1</ambient><diffuse>0.6 0.6 0.6 1</diffuse></material>
      </visual>
      <visual name="base">
        <pose>-0.006 0 0.002 0 0 0</pose>
        <geometry><cylinder><radius>0.02</radius><length>0.004</length></cylinder></geometry>
        <material><ambient>0.3 0.3 0.3 1</ambient><diffuse>0.3 0.3 0.3 1</diffuse></material>
      </visual>
      <visual name="face">
        <pose>0 0 {CENTER_Z} 0 0 0</pose>
        <geometry><mesh><uri>model://{name}/meshes/{name}.obj</uri></mesh></geometry>
      </visual>
    </link>
  </model>
</sdf>
"""


def model_config(name, svg):
    return f"""<?xml version="1.0"?>
<model>
  <name>{name}</name>
  <version>1.0</version>
  <sdf version="1.6">model.sdf</sdf>
  <description>Généré depuis signs/{svg} par scripts/gen_signs.py</description>
</model>
"""


if __name__ == '__main__':
    for name, (svg, shape) in MODELS_DEF.items():
        root = os.path.join(MODELS, name)
        tex_dir = os.path.join(root, 'materials', 'textures')
        mesh_dir = os.path.join(root, 'meshes')
        os.makedirs(tex_dir, exist_ok=True)
        os.makedirs(mesh_dir, exist_ok=True)

        aspect = render_svg(os.path.join(SVG_DIR, svg), os.path.join(tex_dir, f'{name}.png'))
        if shape == 'rect':
            cw = LIGHT_WIDTH
            ch = LIGHT_WIDTH / aspect
        else:
            cw = ch = SIGN_SIZE / SHAPE_FILL   # la forme visible fait SIGN_SIZE
        write_obj(mesh_dir, name, outline(shape, cw, ch), cw, ch)

        visible_h = ch if shape == 'rect' else SIGN_SIZE
        with open(os.path.join(root, 'model.sdf'), 'w') as f:
            f.write(model_sdf(name, CENTER_Z - visible_h / 2))
        with open(os.path.join(root, 'model.config'), 'w') as f:
            f.write(model_config(name, svg))
        print(f'écrit {name} ({cw * 100:.1f} x {ch * 100:.1f} cm de canevas)')
