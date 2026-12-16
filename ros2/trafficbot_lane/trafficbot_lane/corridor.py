"""Analyse du LiDAR et commande pour le suivi de couloir, sans dépendance à ROS.

Le couloir fait 30 cm, bordé de murs à hauteur du LiDAR. Angles en degrés dans le
repère du robot : 0 devant, +90 à gauche, -90 à droite.

- Mur latéral : droite ajustée (moindres carrés) sur les points du LiDAR d'un
  secteur autour de ±90° : distance perpendiculaire et angle du mur par rapport
  au cap du robot.
- Côté ouvert : médiane brute des rayons du secteur latéral > side_open_dist.
- Tout droit ouvert : au moins un rayon du cône avant (±front_half_deg) va plus
  loin que front_open_dist. Dans un virage, un mur est toujours devant à 30-45 cm,
  mais des rayons du cône filent le long du couloir : ce n'est pas un cul-de-sac.
- Choix de branche (#10) : à une intersection, la décision publie gauche, tout_droit
  ou droite (/traffic/branch_choice). Tout droit : on longe le mur qui continue. Gauche
  ou droite : on avance jusqu'à être en face de l'ouverture (le centre de l'ouverture,
  vu par le LiDAR, atteint ±90°), puis on pivote sur place de 90° (mesurés à l'odométrie)
  et le suivi de couloir reprend dans la branche.
- Cul-de-sac : ni tout droit, ni gauche, ni droite, et les diagonales (25° à 65°)
  bloquées aussi. Au pied d'un T, le mur du fond est proche et les murs latéraux
  sont encore là, mais ils s'arrêtent avant le fond : les rayons en diagonale
  filent dans les branches. Tant que le robot n'est pas dans l'intersection, une
  diagonale ouverte est publiée comme tout_droit (le chemin continue).
- Erreur latérale : dL - dR quand les deux murs sont vus ; s'il n'en reste qu'un,
  l'autre est remplacé par un mur virtuel à corridor_width (on longe le mur vu).
- Erreur de commande (entrée du PID) : angle des murs + atan(k_lateral · erreur
  latérale), c'est-à-dire l'écart entre le cap du robot et un cap qui le ramène
  vers le centre du couloir. Régler seulement l'écart latéral ne suffit pas : un
  cap de travers ne se voit sur l'écart qu'une fois le robot près du mur.
- Secteur aveugle : le gpu_lidar de Gazebo calcule le scan avec quatre caméras de
  90° ; sur certaines cartes graphiques, quand un mur frôle le bord du champ d'une
  caméra, tout son quart du scan vaut -inf (« plus près que range_min ») alors que
  rien n'est si proche. Un vrai LDS-01 ne produit jamais ça : au moins
  inf_block_min (80) rayons -inf consécutifs sont traités comme « pas de mesure ».
  Un bloc plus court (vrai mur à moins de 12 cm) reste un obstacle très proche. Sans aucun rayon valide devant, le
  devant est inconnu : ni cul-de-sac ni arrêt, le robot continue sur les murs
  latéraux à vitesse réduite (blind_speed_ratio).
"""

import math
from dataclasses import dataclass

GAUCHE, TOUT_DROIT, DROITE = 'gauche', 'tout_droit', 'droite'


@dataclass
class Params:
    corridor_width: float = 0.60      # m, entre les faces intérieures des murs
    side_center_deg: float = 90.0
    side_half_deg: float = 15.0       # secteur latéral : 75° à 105° (ouvertures)
    side_open_dist: float = 0.80      # m, au-delà : ouverture latérale
    fit_half_deg: float = 40.0        # secteur de l'ajustement des murs : 50° à 130°
    fit_max_range: float = 0.90       # m, points plus lointains ignorés (ouvertures)
    fit_min_points: int = 8
    # Un mur latéral est presque parallèle au cap : un ajustement plus incliné ou
    # dispersé vient d'un mur perpendiculaire (bord d'une ouverture), il est rejeté.
    fit_max_angle_deg: float = 30.0
    fit_max_residual: float = 0.015   # m, écart type des points à la droite
    front_half_deg: float = 25.0      # cône avant pour « tout droit »
    speed_half_deg: float = 10.0      # cône avant pour la vitesse
    front_open_dist: float = 0.90     # m
    diag_min_deg: float = 25.0        # diagonales : de 25° à 65° de chaque côté
    diag_max_deg: float = 65.0
    diag_open_dist: float = 0.90      # m
    # Entrée d'intersection devant : un secteur diagonal (45° à 65°) d'un côté file
    # loin : l'ouverture latérale commence ~20 cm devant le LiDAR. La décision s'y arrête
    # (stop, feu) : at_intersection ne vient qu'une fois le robot dans l'intersection.
    # Pas en dessous de 45° : dans un virage de rayon 1 m, le rayon à 40-45° frôle le
    # mur intérieur et file jusqu'au mur extérieur (1,6 m) comme dans une branche.
    junction_min_deg: float = 45.0
    junction_max_deg: float = 65.0
    junction_open_dist: float = 0.80  # m, médiane du secteur
    # Centre de l'ouverture latérale : rayons de 35° à 150° de chaque côté plus longs
    # que side_open_dist (en deçà de 35°, le mur d'un couloir de 60 cm est lui-même
    # au-delà de la distance d'ouverture)
    gap_min_deg: float = 35.0
    gap_max_deg: float = 150.0
    gap_min_beams: int = 3
    k_lateral: float = 4.0            # rad par m d'erreur latérale (cap de retour)
    kp: float = 3.5                   # PID sur l'erreur de commande (rad -> rad/s)
    ki: float = 0.0
    kd: float = 0.2
    max_angular: float = 1.2          # rad/s
    max_linear: float = 0.15          # m/s
    junction_speed: float = 0.10      # m/s, vitesse maximale dans une intersection
    min_linear_ratio: float = 0.6     # vitesse minimale (fraction) près d'un mur devant
    # La roulette arrière du Burger (URDF du prof) est un patin fixe : si une roue
    # s'arrête presque, le robot frotte et ne tourne plus. Le braquage est borné pour
    # que la roue intérieure garde au moins min_wheel_speed vers l'avant.
    wheel_separation: float = 0.16    # m
    min_wheel_speed: float = 0.02     # m/s
    slow_dist: float = 0.20           # m : vitesse minimale quand le mur devant est là
    slow_span: float = 0.40           # m : vitesse maximale à slow_dist + slow_span
    dead_end_stop: float = 0.22       # m (rayon avant le plus court) : arrêt en cul-de-sac
    dead_end_speed: float = 0.08      # m/s, approche du fond du cul-de-sac
    turn_rate: float = 0.8            # rad/s, rotation sur place côté préféré
    turn_end_angle_deg: float = 10.0  # sans odométrie : la rotation s'arrête sur un mur aligné
    # à moins de ça
    # Rotation vers une branche : angle de la branche, et marge (le robot continue de
    # tourner un peu après l'arrêt de la commande)
    branch_angle_deg: float = 90.0
    turn_yaw_margin_deg: float = 6.0
    # en face de l'ouverture : centre de l'ouverture à ±(90 - tol)° ou plus, soit environ 7 cm
    # avant le centre de l'intersection (à 75°, ce serait 19 cm : trop près du mur de la branche)
    abeam_tol_deg: float = 5.0
    # T pris par le pied sans choix : avancer jusqu'au centre de l'intersection (mur du
    # fond à turn_front_dist du LiDAR) avant de tourner sur place
    turn_front_dist: float = 0.33     # m
    turn_approach_speed: float = 0.08 # m/s
    preferred_turn: str = DROITE      # sans aucun mur latéral et sans tout droit
    # secteur aveugle du gpu_lidar (voir en tête) : rayons -inf consécutifs à partir
    # desquels le bloc est ignoré (0 : jamais), et vitesse quand le devant est inconnu.
    # Le bug efface des quarts entiers (90 rayons) ; un vrai mur à moins de 12 cm
    # couvre ~55 rayons au plus tant que le robot ne le touche pas : 80 les sépare.
    inf_block_min: int = 80
    blind_speed_ratio: float = 0.5
    # Entrée dans une intersection : les ouvertures apparaissent l'une après l'autre
    # (la seconde environ 0,5 s après la première). at_intersection et openings ne
    # sont publiés qu'une fois les ouvertures inchangées pendant settle_scans scans.
    settle_scans: int = 3
    # Après une rotation vers une branche : at_intersection reste vrai jusqu'à cette
    # durée (en scans) sans ouverture latérale ; les battements du carrefour sont ignorés.
    exit_scans: int = 4
    # ... et pas avant d'avoir parcouru cette distance depuis la rotation : en se
    # recentrant, le robot perd l'ouverture de vue quelques scans alors qu'il est
    # encore dans l'intersection (demi-largeur de la route)
    exit_distance: float = 0.30       # m


@dataclass
class Analysis:
    d_left: float          # distance perpendiculaire au mur gauche (m)
    d_right: float
    left_open: bool
    right_open: bool
    front_open: bool
    front_min: float       # rayon le plus court du cône de vitesse (m)
    front_max: float       # rayon le plus long du cône avant (m)
    # angle du mur par rapport au cap (rad). None : pas de mur fiable de ce côté à ce
    # scan (ouverture ou bord d'ouverture) ; la commande n'utilise que les murs fiables
    a_left: float = None
    a_right: float = None
    diag_open: bool = False  # un rayon des diagonales va loin
    # aucun rayon valide dans le cône avant (secteur aveugle) : front_open est alors
    # supposé vrai et front_min infini, la commande ralentit
    front_blind: bool = False
    junction_ahead: bool = False  # l'ouverture d'une intersection commence juste devant
    # angle (degrés, signé) du centre de l'ouverture latérale la plus large, None sans
    # ouverture : atteint ±90° quand le robot est en face de la branche
    gap_left: float = None
    gap_right: float = None

    @property
    def at_intersection(self):
        return self.left_open or self.right_open

    @property
    def dead_end(self):
        return not (self.at_intersection or self.front_open or self.diag_open)

    @property
    def openings(self):
        out = []
        if self.left_open:
            out.append(GAUCHE)
        if self.front_open or (self.diag_open and not self.at_intersection):
            out.append(TOUT_DROIT)
        if self.right_open:
            out.append(DROITE)
        return out


def beams(ranges, angle_min, angle_increment, range_min, range_max, a0, a1):
    """Rayons dont l'angle (degrés, ramené dans [-180, 180[) est dans [a0, a1].

    Les rayons trop courts (-inf ou < range_min) comptent comme très proches, les
    rayons sans retour (+inf ou >= range_max) comme lointains, NaN est ignoré.
    """
    out = []
    for i, r in enumerate(ranges):
        a = math.degrees(angle_min + i * angle_increment)
        a = (a + 180.0) % 360.0 - 180.0
        if not a0 <= a <= a1:
            continue
        if math.isnan(r):
            continue
        if r == -math.inf or r < range_min:
            r = range_min
        elif r == math.inf or r >= range_max:
            r = range_max
        out.append((a, r))
    return out


def mask_inf_blocks(ranges, min_run):
    """Remplace par NaN (ignoré) les suites d'au moins min_run rayons -inf.

    Le scan fait le tour complet : une suite peut passer de la fin au début. Les
    -inf isolés ou en petits groupes sont gardés (obstacle très proche).
    """
    r = list(ranges)
    n = len(r)
    if min_run <= 0 or n == 0:
        return r
    neg = [v == -math.inf for v in r]
    if all(neg):
        return [math.nan] * n
    start = neg.index(False)                # départ sur un rayon valide : pas de coupure
    i = 0
    while i < n:
        j = (start + i) % n
        if not neg[j]:
            i += 1
            continue
        run = 0
        while i + run < n and neg[(start + i + run) % n]:
            run += 1
        if run >= min_run:
            for k in range(run):
                r[(start + i + k) % n] = math.nan
        i += run
    return r


def median(values):
    v = sorted(values)
    if not v:
        return math.inf
    n = len(v)
    return v[n // 2] if n % 2 else 0.5 * (v[n // 2 - 1] + v[n // 2])


def fit_wall(bs, max_range, min_points, max_angle_deg=90.0, max_residual=math.inf):
    """Droite y = m·x + b ajustée sur les points (repère du robot).

    Renvoie (distance perpendiculaire, angle du mur en rad) ou None si trop peu de
    points, ou si la droite est trop inclinée ou les points trop dispersés.
    """
    pts = [(r * math.cos(math.radians(a)), r * math.sin(math.radians(a)))
           for a, r in bs if r < max_range]
    if len(pts) < min_points:
        return None
    n = len(pts)
    mx = sum(x for x, _ in pts) / n
    my = sum(y for _, y in pts) / n
    sxx = sum((x - mx) ** 2 for x, _ in pts)
    if sxx < 1e-6:
        return None
    m = sum((x - mx) * (y - my) for x, y in pts) / sxx
    b = my - m * mx
    angle = math.atan(m)
    if abs(math.degrees(angle)) > max_angle_deg:
        return None
    resid = math.sqrt(sum((y - (m * x + b)) ** 2 for x, y in pts) / n) * math.cos(angle)
    if resid > max_residual:
        return None
    return abs(b) * math.cos(angle), angle


def gap_center(args, sign, p):
    """Angle (degrés) du centre de l'ouverture latérale la plus large d'un côté.

    sign = +1 à gauche, -1 à droite. Ouverture = série de rayons consécutifs au-delà de
    side_open_dist. None s'il n'y en a pas (au moins gap_min_beams rayons).
    """
    if sign > 0:
        bs = beams(*args, p.gap_min_deg, p.gap_max_deg)
    else:
        bs = list(reversed(beams(*args, -p.gap_max_deg, -p.gap_min_deg)))   # de -35° à -150°
    best, run = None, []
    for a, r in bs + [(None, 0.0)]:
        if a is not None and r > p.side_open_dist:
            run.append(a)
            continue
        if len(run) >= p.gap_min_beams and (best is None or len(run) > len(best)):
            best = run
        run = []
    return None if best is None else 0.5 * (best[0] + best[-1])


def analyse(scan, p=Params()):
    """scan : objet avec ranges, angle_min, angle_increment, range_min, range_max."""
    ranges = mask_inf_blocks(scan.ranges, p.inf_block_min)
    args = (ranges, scan.angle_min, scan.angle_increment, scan.range_min, scan.range_max)
    c, h, f = p.side_center_deg, p.side_half_deg, p.fit_half_deg

    def side(sign):
        sector = [r for _, r in beams(*args, sign * c - h, sign * c + h)]
        if not sector:
            # secteur aveugle : pas de mesure, donc ni mur ni ouverture connus
            return math.inf, None, False
        raw = median(sector)
        fit = fit_wall(beams(*args, sign * c - f, sign * c + f), p.fit_max_range,
                       p.fit_min_points, p.fit_max_angle_deg, p.fit_max_residual)
        if fit is None:
            # pas de mur latéral fiable de ce côté (ouverture, bord d'ouverture) :
            # angle None, la commande longe l'autre mur
            return math.inf, None, raw > p.side_open_dist
        return fit[0], fit[1], raw > p.side_open_dist

    d_left, a_left, left_open = side(1)
    d_right, a_right, right_open = side(-1)
    fr = [r for _, r in beams(*args, -p.front_half_deg, p.front_half_deg)]
    dg = [r for _, r in beams(*args, p.diag_min_deg, p.diag_max_deg)]
    dg += [r for _, r in beams(*args, -p.diag_max_deg, -p.diag_min_deg)]
    sp = [r for _, r in beams(*args, -p.speed_half_deg, p.speed_half_deg)]
    def junction(a0, a1):
        sector = [r for _, r in beams(*args, a0, a1)]
        return bool(sector) and median(sector) > p.junction_open_dist

    jmin, jmax = p.junction_min_deg, p.junction_max_deg
    junction_ahead = junction(jmin, jmax) or junction(-jmax, -jmin)
    # secteur aveugle : sans rayon valide devant, on suppose la voie ouverte tant qu'un
    # mur latéral guide le robot (couloir, virage) ; sinon le devant reste fermé
    blind = (not fr or not sp) and (a_left is not None or a_right is not None)
    front_min = min(sp) if sp else math.inf
    front_max = max(fr) if fr else math.inf
    return Analysis(d_left, d_right, left_open, right_open,
                    blind or (bool(fr) and front_max > p.front_open_dist), front_min, front_max,
                    None if left_open else a_left, None if right_open else a_right,
                    any(r > p.diag_open_dist for r in dg), blind, junction_ahead,
                    gap_center(args, 1, p), gap_center(args, -1, p))


def lateral_error(an, p=Params()):
    """Erreur > 0 quand le robot est trop à droite (il doit tourner à gauche).

    None quand aucun mur latéral n'est vu.
    """
    left = an.a_left is not None
    right = an.a_right is not None
    if left and right:
        return an.d_left - an.d_right
    if right:                                       # longer le mur droit
        return p.corridor_width - 2.0 * an.d_right
    if left:                                        # longer le mur gauche
        return 2.0 * an.d_left - p.corridor_width
    return None


def heading_error(an):
    """Angle moyen des murs vus (rad) : > 0 quand le couloir part vers la gauche."""
    angles = [a for a in (an.a_left, an.a_right) if a is not None]
    return sum(angles) / len(angles) if angles else None


def control_error(an, p=Params()):
    """Entrée du PID (rad) : cap du couloir + cap de retour vers le centre."""
    lat = lateral_error(an, p)
    if lat is None:
        return None
    head = heading_error(an)
    return (head or 0.0) + math.atan(p.k_lateral * lat)


class Pid:
    def __init__(self, kp, ki, kd, limit):
        self.kp, self.ki, self.kd, self.limit = kp, ki, kd, limit
        self.integral = 0.0
        self.prev = None

    def reset(self):
        self.integral = 0.0
        self.prev = None

    def __call__(self, err, dt):
        deriv = 0.0 if self.prev is None or dt <= 0 else (err - self.prev) / dt
        self.prev = err
        if dt > 0:
            self.integral += err * dt
        out = self.kp * err + self.ki * self.integral + self.kd * deriv
        return max(-self.limit, min(self.limit, out))


def wrap_deg(a):
    return (a + 180.0) % 360.0 - 180.0


class TurnState:
    """État gardé entre deux scans : choix de branche et rotation sur place en cours.

    choice : dernier /traffic/branch_choice (gauche, tout_droit, droite ou ''), remis
             à '' en sortie d'intersection et à la fin d'une rotation.
    yaw    : cap du robot (degrés, odométrie), None si inconnu.

    Une rotation commencée continue jusqu'à son terme : à mi-rotation, le cône avant
    voit la branche en diagonale et la règle « tout droit » relancerait le robot de
    biais vers un mur.
    """

    def __init__(self):
        self.choice = ''
        self.yaw = None
        self.turning = False
        self.sign = -1.0          # +1 vers la gauche, -1 vers la droite
        self.start_yaw = None
        self.target_deg = 90.0

    def side_wanted(self):
        return {GAUCHE: 1.0, DROITE: -1.0}.get(self.choice, 0.0)

    def start_turn(self, sign, target_deg):
        self.turning, self.sign, self.target_deg = True, sign, target_deg
        self.start_yaw = self.yaw

    def turn_finished(self, an, p):
        if self.yaw is not None and self.start_yaw is not None:
            done = abs(wrap_deg(self.yaw - self.start_yaw))
            return done >= self.target_deg - p.turn_yaw_margin_deg
        # sans odométrie : on s'arrête sur un mur latéral aligné
        return any(a is not None and abs(math.degrees(a)) < p.turn_end_angle_deg
                   for a in (an.a_left, an.a_right))


def limit_turn(v, w, p):
    """Borne le braquage pour que la roue intérieure garde min_wheel_speed vers l'avant."""
    w_lim = max(0.0, (v - p.min_wheel_speed) / (p.wheel_separation / 2))
    return max(-w_lim, min(w_lim, w))


def command(an, pid, dt, p=Params(), state=None):
    """(vitesse linéaire, vitesse angulaire) pour cette analyse.

    state : TurnState gardé entre deux appels (None : sans mémoire, pour les tests).
    """
    state = state or TurnState()

    # 1. rotation en cours : on la termine
    if state.turning:
        if not state.turn_finished(an, p):
            return 0.0, state.sign * p.turn_rate
        state.turning = False
        state.choice = ''                             # le choix est exécuté
        pid.reset()

    # 2. branche gauche / droite demandée : en face de l'ouverture, on pivote
    side = state.side_wanted()
    if side and an.at_intersection:
        opened = an.left_open if side > 0 else an.right_open
        gap = an.gap_left if side > 0 else an.gap_right
        if opened and gap is not None and abs(gap) >= 90.0 - p.abeam_tol_deg:
            state.start_turn(side, p.branch_angle_deg)
            pid.reset()
            return 0.0, side * p.turn_rate

    err = control_error(an, p)
    if an.dead_end:
        # on s'approche du fond puis on s'arrête : le demi-tour est une autre brique (#8)
        if an.front_min <= p.dead_end_stop or err is None:
            pid.reset()
            return 0.0, 0.0
        v = p.dead_end_speed
        return v, limit_turn(v, pid(err, dt), p)

    if err is None:                                 # aucun mur latéral
        pid.reset()
        if an.front_open:                            # carrefour : tout droit
            v = min(p.max_linear, p.junction_speed)
            if an.front_blind:
                v = min(v, p.max_linear * p.blind_speed_ratio)
            return v, 0.0
        if an.front_min > p.turn_front_dist:
            return p.turn_approach_speed, 0.0        # T : avancer au centre
        state.start_turn(side or (1.0 if p.preferred_turn == GAUCHE else -1.0),
                         p.branch_angle_deg)
        return 0.0, state.sign * p.turn_rate         # puis tourner sur place

    w = pid(err, dt)
    k = (an.front_min - p.slow_dist) / p.slow_span
    v = p.max_linear * max(p.min_linear_ratio, min(1.0, k))
    if an.front_blind:
        v = p.max_linear * p.blind_speed_ratio
    if an.at_intersection:
        v = min(v, p.junction_speed)                 # plus de temps pour choisir la branche
    return v, limit_turn(v, w, p)


class IntersectionSettle:
    """Publie at_intersection et openings seulement quand les ouvertures sont stables.

    En entrant dans un T par le pied, une seule ouverture est vue d'abord (`droite`),
    l'autre apparaît environ 0,5 s plus tard. Publier tout de suite ferait décider la
    décision sur des ouvertures incomplètes (une branche interdite, plus aucune
    autorisée : demi-tour à tort).

    update(at_intersection, openings) -> (at_intersection publié, openings à
    publier ou None). Les ouvertures ne sont retenues que tant qu'une intersection
    se forme ; hors intersection, elles passent à chaque changement.
    """

    def __init__(self, scans):
        self.scans = scans
        self.seen = None          # dernières ouvertures vues
        self.stable = 0           # scans consécutifs identiques
        self.at_published = False
        self.published = None     # dernières ouvertures publiées

    def update(self, at_intersection, openings):
        if openings == self.seen:
            self.stable += 1
        else:
            self.seen, self.stable = openings, 0
        if at_intersection:
            if not self.at_published and self.stable >= self.scans:
                self.at_published = True
        else:
            self.at_published = False
        forming = at_intersection and not self.at_published
        out = None
        if not forming and openings != self.published:
            self.published = out = openings
        return self.at_published, out


class ExitLatch:
    """Garde at_intersection vrai de la rotation jusqu'à la vraie sortie.

    Au milieu du carrefour les ouvertures battent : la décision verrait une nouvelle
    intersection, republierait le choix et le robot pivoterait une seconde fois. La
    sortie demande exit_scans scans sans ouverture ET exit_distance parcourus depuis
    la rotation (sans odométrie : les scans seuls). Un cul-de-sac libère tout de suite.
    """

    def __init__(self, scans, distance):
        self.scans, self.distance = scans, distance
        self.latched = False
        self.free = 0             # scans consécutifs sans ouverture
        self.origin = None        # (x, y) de la rotation

    def update(self, turning, opened, dead_end, position):
        """-> True tant que at_intersection doit rester vrai."""
        if turning:
            self.latched, self.free, self.origin = True, 0, position
        elif self.latched:
            self.free = 0 if opened else self.free + 1
            far = (self.origin is None or position is None
                   or math.dist(position, self.origin) >= self.distance)
            if dead_end or (far and self.free >= self.scans):
                self.latched = False
        return self.latched


class Debounce:
    """Booléen qui ne change qu'après n valeurs identiques consécutives."""

    def __init__(self, n, initial=False):
        self.n, self.value, self.count = n, initial, 0

    def __call__(self, x):
        if x == self.value:
            self.count = 0
        else:
            self.count += 1
            if self.count >= self.n:
                self.value, self.count = x, 0
        return self.value
