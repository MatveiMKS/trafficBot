"""Coordination de plusieurs robots sur le circuit (sans ROS).

Le nœud `flotte` (flotte_node.py) connaît la pose de chaque robot et l'action
active de son behavior tree. Il en déduit, pour chaque robot :

- robot_devant : distance (m, entre centres) au robot le plus proche situé dans
  le cône avant, ou None. Le behavior tree s'arrête sous `distance_securite`
  (DISTANCE_SECURITE) et repart au-delà de `distance_reprise`.
- ceder : vrai si le robot arrive à une intersection réservée par un autre robot
  (CEDER_PASSAGE). Les intersections sont réservées comme un feu « virtuel » :
  premier arrivé, premier servi, un robot à la fois.
- face_a_face : vrai si deux robots se font face dans un couloir (l'un a fait
  demi-tour) et que c'est à celui-ci de faire demi-tour. Le couloir fait 30 cm :
  ils ne peuvent pas se croiser, sans règle ils resteraient bloqués.

Règles de priorité aux intersections :

1. Un robot réserve l'intersection quand il s'en approche (à moins de
   `rayon_approche` du centre et cap vers le centre) ; il la libère quand il en
   sort (plus loin que `rayon_interieur` et cap vers l'extérieur, ou plus loin que
   `rayon_approche`).
2. Un robot arrêté au stop ou au feu (ARRET_STOP, ATTENTE_FEU) ne réserve pas :
   le stop impose de céder le passage, celui qui arrive sur la route prioritaire
   passe donc d'abord. S'il avait déjà réservé en approchant, il libère (sauf s'il
   est déjà dans l'intersection). Il réserve une fois reparti.
3. Si plusieurs robots arrivent au même tick sur une intersection libre, le plus
   proche du centre passe d'abord (puis l'ordre de la liste des robots).
4. On ne demande jamais de céder à un robot déjà dans l'intersection (à moins de
   `rayon_interieur`) : s'arrêter au milieu bloquerait l'autre.
5. Dans une file, seul le robot de tête réserve : celui qui suit ne peut pas passer
   avant lui, ils s'attendraient l'un l'autre.

Face à face : celui qui a la priorité la plus basse (plus loin dans la liste des
robots) fait demi-tour ; l'autre attend derrière (DISTANCE_SECURITE).

Le temps n'intervient pas : `calculer` est une fonction des poses et des états
(plus la table des réservations, mémorisée d'un appel à l'autre).
"""

import math
from dataclasses import dataclass, field

# Actions du behavior tree pendant lesquelles un robot ne réserve pas d'intersection
ETATS_SANS_RESERVATION = ('ARRET_STOP', 'ATTENTE_FEU', 'DEMI_TOUR')


@dataclass
class Pose:
    x: float
    y: float
    cap: float   # rad, 0 = axe x du monde, sens trigo


@dataclass
class ParametresFlotte:
    cone_devant_deg: float = 35.0       # demi-angle du cône avant (virages compris)
    portee_devant: float = 1.0          # m, au-delà on ignore l'autre robot
    rayon_approche: float = 0.90        # m du centre : on réserve l'intersection
    rayon_interieur: float = 0.35       # m du centre : dans l'intersection
    cos_vers_centre: float = 0.3        # cap « vers le centre » : cos(angle) > 0.3
    portee_face_a_face: float = 0.8     # m
    cos_face_a_face: float = -0.7       # caps opposés à ±45° près
    cos_meme_sens: float = 0.7          # caps à ±45° près : l'un suit l'autre
    carrefours: dict = field(default_factory=dict)   # nom -> (x, y)


@dataclass
class Consignes:
    robot_devant: float = None
    ceder: bool = False
    face_a_face: bool = False
    carrefour: str = None      # intersection réservée par ce robot (débogage)


def angle_normalise(a):
    return math.atan2(math.sin(a), math.cos(a))


def relatif(a, b):
    """Distance et gisement (rad, 0 = droit devant) de b vu depuis a."""
    dx, dy = b.x - a.x, b.y - a.y
    return math.hypot(dx, dy), angle_normalise(math.atan2(dy, dx) - a.cap)


def cos_vers(pose, cx, cy):
    """Cosinus de l'angle entre le cap du robot et la direction du point (cx, cy)."""
    dx, dy = cx - pose.x, cy - pose.y
    d = math.hypot(dx, dy)
    if d < 1e-6:
        return 1.0
    return (dx * math.cos(pose.cap) + dy * math.sin(pose.cap)) / d


class Flotte:

    def __init__(self, robots, params=None):
        self.robots = list(robots)        # ordre = priorité (le premier passe d'abord)
        self.p = params or ParametresFlotte()
        self.reservations = {}            # carrefour -> robot

    # ------------------------------------------------------------------
    def devant(self, a, b):
        """Vrai si le robot b est dans le cône avant de a et à portée."""
        d, gisement = relatif(a, b)
        return d <= self.p.portee_devant and abs(gisement) <= math.radians(self.p.cone_devant_deg)

    def en_approche(self, pose, centre):
        d = math.hypot(pose.x - centre[0], pose.y - centre[1])
        if d <= self.p.rayon_interieur:
            return True
        return d <= self.p.rayon_approche and cos_vers(pose, *centre) > self.p.cos_vers_centre

    def dans_intersection(self, pose, centre):
        return math.hypot(pose.x - centre[0], pose.y - centre[1]) <= self.p.rayon_interieur

    def derriere(self, r, poses, centre):
        """Vrai si r suit un robot qui va passer la même intersection avant lui."""
        a = poses[r]
        d = math.hypot(a.x - centre[0], a.y - centre[1])
        return any(
            b != r and self.devant(a, pb) and self.en_approche(pb, centre)
            and math.cos(a.cap - pb.cap) > self.p.cos_meme_sens
            and math.hypot(pb.x - centre[0], pb.y - centre[1]) < d
            for b, pb in poses.items())

    # ------------------------------------------------------------------
    def calculer(self, poses, etats=None):
        """poses : {robot: Pose} ; etats : {robot: action du BT}. -> {robot: Consignes}."""
        etats = etats or {}
        presents = [r for r in self.robots if r in poses]
        out = {r: Consignes() for r in presents}

        # --- Robot devant et face à face ---
        for a in presents:
            proches = [relatif(poses[a], poses[b])[0] for b in presents
                       if b != a and self.devant(poses[a], poses[b])]
            out[a].robot_devant = min(proches) if proches else None
            for b in presents:
                if b == a or self.robots.index(b) > self.robots.index(a):
                    continue   # seul le moins prioritaire des deux fait demi-tour
                pa, pb = poses[a], poses[b]
                if (relatif(pa, pb)[0] <= self.p.portee_face_a_face
                        and self.devant(pa, pb) and self.devant(pb, pa)
                        and math.cos(pa.cap - pb.cap) < self.p.cos_face_a_face):
                    out[a].face_a_face = True

        # --- Réservation des intersections ---
        for nom, centre in self.p.carrefours.items():
            titulaire = self.reservations.get(nom)
            if titulaire is not None and (titulaire not in poses
                                          or not self.en_approche(poses[titulaire], centre)):
                titulaire = None   # sorti de l'intersection (ou disparu) : libérée
            elif (titulaire is not None
                  and not self.dans_intersection(poses[titulaire], centre)
                  and (etats.get(titulaire) in ETATS_SANS_RESERVATION
                       or self.derriere(titulaire, poses, centre))):
                titulaire = None   # arrêté au stop ou au feu avant d'entrer : il cède
            candidats = [r for r in presents
                         if self.en_approche(poses[r], centre)
                         and etats.get(r) not in ETATS_SANS_RESERVATION
                         and (self.dans_intersection(poses[r], centre)
                              or not self.derriere(r, poses, centre))]
            if titulaire is None and candidats:
                titulaire = min(candidats, key=lambda r: (
                    math.hypot(poses[r].x - centre[0], poses[r].y - centre[1]),
                    self.robots.index(r)))
            if titulaire is None:
                self.reservations.pop(nom, None)
                continue
            self.reservations[nom] = titulaire
            out[titulaire].carrefour = nom
            for r in presents:
                if (r != titulaire and self.en_approche(poses[r], centre)
                        and not self.dans_intersection(poses[r], centre)):
                    out[r].ceder = True
        return out
