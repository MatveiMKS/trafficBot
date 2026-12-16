"""Détection des autres robots au LiDAR et règles anti-collision (sans ROS).

Chaque robot se débrouille seul : ni position globale, ni message entre robots. Les
sorties sont les mêmes que celles de `flotte.py` (robot_devant, ceder, face_a_face),
donc le behavior tree ne change pas.

Reconnaître un robot
    Le LiDAR (18 cm du sol) touche le haut de l'autre TurtleBot : un amas de rayons
    étroit (7 à 8 cm), avec un saut vers plus loin des DEUX côtés. Un mur est continu
    au moins d'un côté, même vu par la tranche à une intersection, et le fond d'un
    cul-de-sac occupe toute la largeur du couloir.

Suivre ses mouvements
    Les amas sont placés dans le repère de l'odométrie : leur vitesse ne dépend pas de
    celle du robot qui regarde. Pendant une rotation, l'historique est oublié (un petit
    retard de l'odométrie y ressemble à un déplacement).

Règles
    1. Distance : robot_devant = distance au robot le plus proche dans le cône avant.
    2. Intersection : à l'entrée, on cède tant qu'un robot est au centre, ou arrive. Un
       robot arrêté à l'entrée d'une autre branche ne bloque pas : on passe après l'avoir
       vu immobile delai_gauche s, ou delai_droite s s'il est à droite. Le délai plus long
       à droite départage deux robots qui s'attendent (priorité à droite).
    3. Face à face : l'autre vient vers nous et les deux sont arrêtés. Demi-tour après
       delai_face_a_face s, différent pour chaque robot. Sans avoir vu l'autre approcher
       (rencontre au coin d'une intersection), demi-tour après delai_blocage s de plus.

Repère du robot : x devant, y à gauche, origine au LiDAR ; angles en radians.
"""

import math
from collections import deque
from dataclasses import dataclass

ARRETS = ('ARRET_STOP', 'ATTENTE_FEU')
LIBRE, CEDER, PASSER = 'libre', 'ceder', 'passer'


@dataclass
class ParametresLidar:
    portee: float = 1.2               # m, au-delà on ne cherche pas de robot
    saut: float = 0.15                # m, saut vers plus loin de chaque côté de l'amas
    ecart_amas: float = 0.06          # m, entre deux rayons voisins d'un même amas
    largeur_min: float = 0.03         # m
    largeur_max: float = 0.25         # m (un mur de fond en fait 0,60)
    rayon_robot: float = 0.04         # m, du point touché au centre du LiDAR de l'autre
    decalage_lidar: float = -0.032    # m, LiDAR par rapport à l'essieu (URDF)
    cone_devant_deg: float = 35.0
    # suivi
    scans_confirmation: int = 2
    oubli: float = 0.6                # s sans voir l'amas
    association: float = 0.25         # m
    fenetre: float = 1.0              # s, mesure de la vitesse
    fenetre_min: float = 0.55         # s
    vitesse_mobile: float = 0.05      # m/s
    rotation_max: float = 0.25        # rad/s : au-delà, vitesses non mesurées
    # intersection, vue de l'entrée (arrêt au stop : LiDAR à 45 cm du centre)
    centre_x: float = 0.45            # m
    rayon_centre: float = 0.32        # m
    zone_x_max: float = 1.0           # m
    zone_y_max: float = 0.90          # m
    delai_gauche: float = 1.0         # s
    delai_droite: float = 2.5         # s
    # face à face
    delai_face_a_face: float = 2.0    # s, différent pour chaque robot
    delai_blocage: float = 30.0       # s


def chercher_robots(ranges, angle_min, angle_increment, range_max, p=ParametresLidar()):
    """Amas isolés du scan : liste de (x, y) du centre estimé, repère du LiDAR.

    +inf (ou >= range_max) : rien avant la portée, comme 0.0 (convention du vrai LDS-01).
    NaN et -inf : pas de mesure, un amas au bord d'un trou n'est pas retenu (on ne sait
    pas s'il est isolé).
    """
    n = len(ranges)
    if n < 3:
        return []
    r = [None if (math.isnan(v) or v < 0.0) else range_max if v == 0.0
         else min(v, range_max) for v in ranges]

    def lie(i, j):
        a, b = r[i], r[j]
        return a is not None and b is not None and abs(a - b) <= p.ecart_amas

    # départ sur une coupure, pour ne pas couper un amas entre la fin et le début du tour
    debut = next((i for i in range(n) if not lie(i - 1, i)), None)
    if debut is None:
        return []
    out, i = [], 0
    while i < n:
        k = 1
        while i + k < n and lie((debut + i + k - 1) % n, (debut + i + k) % n):
            k += 1
        idx = [(debut + i + j) % n for j in range(k)]
        i += k
        d = [r[j] for j in idx]
        if d[0] is None or k < 2 or min(d) > p.portee:
            continue
        avant, apres = r[idx[0] - 1], r[(idx[-1] + 1) % n]
        if avant is None or apres is None:
            continue
        if avant - d[0] < p.saut or apres - d[-1] < p.saut:
            continue
        m = sorted(d)[k // 2]
        largeur = m * k * abs(angle_increment)
        if not p.largeur_min <= largeur <= p.largeur_max:
            continue
        a = angle_min + (debut + i - k + (k - 1) / 2) * angle_increment
        dist = m + p.rayon_robot
        out.append((dist * math.cos(a), dist * math.sin(a)))
    return out


class Piste:
    """Un autre robot suivi d'un scan à l'autre, dans le repère de l'odométrie."""

    def __init__(self, t, x, y):
        self.points = deque([(t, x, y)])
        self.t, self.x, self.y = t, x, y
        self.vues = 1
        self.t_mobile = t             # dernière fois vu en mouvement (ou apparition)
        self.approche = False         # il est venu vers nous

    def ajouter(self, t, x, y, p, rotation):
        self.t, self.x, self.y = t, x, y
        self.vues += 1
        if rotation:
            self.points.clear()
        self.points.append((t, x, y))
        while t - self.points[0][0] > p.fenetre:
            self.points.popleft()

    def vitesse(self, p):
        """(vx, vy) en m/s, None si l'historique est trop court."""
        t0, x0, y0 = self.points[0]
        dt = self.t - t0
        if dt < p.fenetre_min:
            return None
        return (self.x - x0) / dt, (self.y - y0) / dt


@dataclass
class ConsignesLidar:
    robot_devant: float = None
    ceder: bool = False
    face_a_face: bool = False


class AntiCollision:

    def __init__(self, params=None):
        self.p = params or ParametresLidar()
        self.pistes = []
        self.passage = LIBRE          # décision à l'entrée de l'intersection en cours
        self.t_ceder = None
        self.t_bloque = None

    # ------------------------------------------------------------------
    def suivre(self, t, amas, pose, rotation):
        p = self.p
        x0, y0, cap = pose
        c, s = math.cos(cap), math.sin(cap)
        self.pistes = [q for q in self.pistes if t - q.t <= p.oubli]
        libres = list(self.pistes)
        for xl, yl in amas:
            xb = xl + p.decalage_lidar
            x, y = x0 + c * xb - s * yl, y0 + s * xb + c * yl
            proche = min(libres, key=lambda q: math.hypot(q.x - x, q.y - y), default=None)
            if proche is not None and math.hypot(proche.x - x, proche.y - y) <= p.association:
                libres.remove(proche)
                proche.ajouter(t, x, y, p, rotation)
            else:
                self.pistes.append(Piste(t, x, y))
        for q in self.pistes:
            v = q.vitesse(p) if q.t == t else None
            if v is None:
                continue
            if math.hypot(*v) > p.vitesse_mobile:
                q.t_mobile = t
                # vers nous : la vitesse pointe de l'autre robot vers le nôtre
                d = math.hypot(q.x - x0, q.y - y0) or 1e-6
                vers_nous = (v[0] * (x0 - q.x) + v[1] * (y0 - q.y)) / d
                if vers_nous > p.vitesse_mobile:
                    q.approche = True
                elif vers_nous < -p.vitesse_mobile:
                    q.approche = False

    def relatif(self, q, pose):
        """Position d'une piste dans le repère du LiDAR."""
        x0, y0, cap = pose
        dx, dy = q.x - x0, q.y - y0
        return (math.cos(cap) * dx + math.sin(cap) * dy - self.p.decalage_lidar,
                -math.sin(cap) * dx + math.cos(cap) * dy)

    def au_centre(self, q, pose):
        x, y = self.relatif(q, pose)
        return math.hypot(x - self.p.centre_x, y) <= self.p.rayon_centre

    def gene_a_l_intersection(self, t, q, pose):
        """Ce robot nous empêche-t-il d'entrer dans l'intersection devant nous ?"""
        p = self.p
        x, y = self.relatif(q, pose)
        if not (0.0 < x <= p.zone_x_max and abs(y) <= p.zone_y_max):
            return False
        ex, ey = x - p.centre_x, y
        if self.au_centre(q, pose):
            return True
        v = q.vitesse(p)
        if v is not None and math.hypot(*v) > p.vitesse_mobile:
            cap = pose[2]
            vx = math.cos(cap) * v[0] + math.sin(cap) * v[1]
            vy = -math.sin(cap) * v[0] + math.cos(cap) * v[1]
            return vx * ex + vy * ey <= 0.0          # il arrive ; s'il s'éloigne : libre
        # arrêté à l'entrée d'une autre branche : compté depuis que nous sommes prêts
        depuis = max(q.t_mobile, self.t_ceder if self.t_ceder is not None else t)
        return t - depuis < (p.delai_droite if y < 0 else p.delai_gauche)

    # ------------------------------------------------------------------
    def calculer(self, t, amas, pose, etat, entree, dans_intersection, rotation=0.0):
        """Un scan. pose : (x, y, cap) d'odométrie ; etat : action du behavior tree ;
        entree / dans_intersection : /traffic/junction_ahead et at_intersection."""
        p = self.p
        self.suivre(t, amas, pose, abs(rotation) > p.rotation_max)
        surs = [q for q in self.pistes if q.vues >= p.scans_confirmation]
        out = ConsignesLidar()

        # 1. robot devant
        devant = None
        for q in surs:
            x, y = self.relatif(q, pose)
            d = math.hypot(x, y)
            if abs(math.atan2(y, x)) <= math.radians(p.cone_devant_deg) and (
                    devant is None or d < devant[0]):
                devant = (d, q)
        if devant is not None:
            out.robot_devant = devant[0]

        # 2. intersection : décidé à l'entrée, puis on ne s'arrête plus au milieu
        if etat == 'DEMI_TOUR' or (dans_intersection and etat not in ARRETS
                                   and etat != 'CEDER_PASSAGE'):
            self.passage, self.t_ceder = LIBRE, None
        elif self.passage == CEDER or entree:
            if etat in ARRETS:
                self.passage = LIBRE                 # on rejuge en repartant
            if etat == 'CEDER_PASSAGE':
                if self.t_ceder is None:
                    self.t_ceder = t
            else:
                self.t_ceder = None
            # une fois la voie dégagée, seul un robot déjà au centre nous arrête encore
            gene = (self.au_centre if self.passage == PASSER
                    else lambda q, pose: self.gene_a_l_intersection(t, q, pose))
            out.ceder = any(gene(q, pose) for q in surs)
            if out.ceder:
                self.passage = CEDER
            elif self.passage == CEDER:
                self.passage = PASSER
        else:
            self.passage, self.t_ceder = LIBRE, None

        # 3. face à face
        if etat == 'DISTANCE_SECURITE' and devant is not None:
            if self.t_bloque is None:
                self.t_bloque = t
            # l'autre bouge encore : il dégage peut-être la voie
            depuis = t - max(self.t_bloque, devant[1].t_mobile)
            delai = p.delai_face_a_face + (0.0 if devant[1].approche else p.delai_blocage)
            out.face_a_face = depuis >= delai
        else:
            self.t_bloque = None
        return out
