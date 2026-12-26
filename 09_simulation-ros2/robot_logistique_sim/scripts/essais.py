#!/usr/bin/env python3
"""Campagne d'essais du protocole ESSAIS.md, avec les fonctions de mission.py.

Dans Ubuntu (voir lancer_mission.sh, 4e a 6e arguments) :
  python3 essais.py <dossier> <porte|personne|depart|tournee> [repetitions]
Noter a nouveau une serie deja faite, sans simulation :
  python3 essais.py --noter <dossier> <porte|personne|depart|tournee>

Ecrit dans le dossier : journal.csv (20 Hz), evenements.json (instants utiles),
resultats.csv (une ligne par repetition) et bilan.txt. La pose vraie de Gazebo
sert a noter et a declencher la personne ; le robot ne l'utilise jamais.

Definitions fixees avant les essais (ESSAIS.md donne les criteres) :
- contact : distance <= 0 entre le carre de 0,70 m du robot et l'obstacle
  (cylindre de la personne, battant et montants de la porte, cellules de mur) ;
- entree de la personne : son cylindre coupe la bande de 0,70 m, dans l'axe du couloir
  (route vers le laboratoire), que le robot va balayer ; la bande est figee a cet
  instant ; sortie : il ne la coupe plus. (Mise au point : une bande tournant avec le
  robot faisait "sortir" une personne immobile des que le robot pivotait.)
- arret : vitesse mesuree sous 0,01 m/s et 0,02 rad/s ;
- immobile : de l'arret a la sortie de la personne, moins de 2 cm et 2 deg ;
- retrouve (mauvais depart) : erreur sous 0,15 m et 3 deg jusqu'a la fin.
"""
import csv
import json
import math
import sys
import time
from pathlib import Path

import numpy as np

DEMI = 0.35                                   # demi-gabarit du robot [m]
R_PERS, Y_PERS, X_PERS0, V_PERS = 0.20, 12.7, 42.3, 0.40   # comme generer_monde.py
ATTENTE_PERS = 5.0
DISTANCES = (1.5, 1.0, 0.6)
PORTEE_MAX, A_MAX = 0.96, 0.30
FUSEAU = lambda a: math.atan2(math.sin(a), math.cos(a))

# mauvais departs : lieu, (distance, direction de l'erreur [deg], erreur de cap [deg])
DEPARTS = [('salle d accouchement', (27.55, 24.85, -90), (0.5, 60, 20)),
           ('salle de reveil', (44.0, 22.0, -90), (0.8, 200, -10)),
           ('couloir du laboratoire', (40.1, 16.4, -90), (0.6, 300, 0)),
           ('couloir principal', (33.5, 16.4, 0), (1.0, 0, -20)),
           ('expectante', (30.0, 9.0, 90), (0.7, 120, 15)),
           ('hall d attente', (12.0, 15.7, 0), (0.9, 240, 5))]
TOURNEE = [('salle de reveil', (44.0, 22.0, 90)), ('entree du bloc', (47.0, 17.6, 0)),
           ('expectante', (30.0, 10.0, -90)), ('hall d attente', (11.0, 16.5, 180))]


# ------------------------------------------------------------------ geometrie et mesures
def dist_cercle(x, y, yaw, cx, cy, r):
    """Distance du carre du robot au cercle (negative si le centre entre dans la bande)."""
    c, s = np.cos(yaw), np.sin(yaw)
    dx, dy = cx - x, cy - y
    u, v = np.abs(c * dx + s * dy) - DEMI, np.abs(-s * dx + c * dy) - DEMI
    return np.hypot(np.maximum(u, 0), np.maximum(v, 0)) + np.minimum(np.maximum(u, v), 0) - r


def rect(cx, cy, a, lx, ly):
    c, s = math.cos(a), math.sin(a)
    return np.array([(cx + c * u - s * v, cy + s * u + c * v)
                     for u, v in ((lx, ly), (-lx, ly), (-lx, -ly), (lx, -ly))])


def dist_rect(P, Q):
    """Distance entre deux rectangles ; negative (penetration) s'ils se coupent."""
    sep = -1e9
    for A in (P, Q):
        for k in range(4):
            e = A[(k + 1) % 4] - A[k]
            n = np.array([e[1], -e[0]]) / np.hypot(*e)
            p, q = P @ n, Q @ n
            sep = max(sep, q.min() - p.max(), p.min() - q.max())
    if sep <= 0:
        return sep
    d = 1e9
    for A, B in ((P, Q), (Q, P)):
        for k in range(4):
            a, e = B[k], B[(k + 1) % 4] - B[k]
            t = np.clip((A - a) @ e / (e @ e), 0, 1)
            d = min(d, np.hypot(*(A - a - t[:, None] * e).T).min())
    return d


def marge_porte(x, y, yaw, th):
    """Marge du robot au battant (ouvert de th) et aux deux montants."""
    R = rect(x, y, yaw, DEMI, DEMI)
    bx, by = 39.42 + 0.58 * math.cos(th), 6.5 - 0.58 * math.sin(th)
    return (dist_rect(R, rect(bx, by, -th, 0.58, 0.02)),
            min(dist_rect(R, rect(38.95, 6.5, 0, 0.45, 0.06)), dist_rect(R, rect(41.0, 6.5, 0, 0.40, 0.06))))


def murs():
    """Centres des cellules pleines : murs du monde et deux obstacles poses dans les couloirs."""
    from PIL import Image
    g = Path(__file__).resolve().parents[3] / '03_matlab' / 'carte' / 'kenitra_grille.png'
    occ = np.flipud(np.array(Image.open(g).convert('L')) < 128).copy()
    Y, X = np.mgrid[0:occ.shape[0], 0:occ.shape[1]] * 0.1 + 0.05
    for x1, x2, y1, y2 in ((30.0, 32.0, 15.2, 15.9), (38.9, 39.5, 10.5, 11.5)):
        occ |= (X > x1) & (X < x2) & (Y > y1) & (Y < y2)
    return np.column_stack([X[occ], Y[occ]])


def marge_murs(J, M):
    """Plus petite distance entre le carre du robot et une cellule de mur (cellule = 0,10 m)."""
    m = 9.0
    for x, y, a in list(zip(J['x'], J['y'], J['yaw']))[::4]:
        P = M[(np.abs(M[:, 0] - x) < 1.6) & (np.abs(M[:, 1] - y) < 1.6)]
        if len(P):
            m = min(m, float(dist_cercle(x, y, a, P[:, 0], P[:, 1], 0.05).min()))
    return m


def indicateurs(J):
    """Duree, distance, acceleration et jerk : memes calculs que analyse.py."""
    t = J['t'] - J['t'][0]
    tu = np.arange(t[0], t[-1], 0.01)
    k = 20

    def lisse(u):
        return np.convolve(np.pad(u, (k // 2, k - 1 - k // 2), mode='edge'), np.ones(k) / k, mode='valid')
    vu, wu = np.interp(tu, t, J['v']), np.interp(tu, t, J['w'])
    a = np.gradient(lisse(vu), 0.01)
    norme = np.hypot(np.interp(t, tu, a), np.interp(t, tu, lisse(vu * wu)))
    return dict(duree=t[-1], distance=float(np.hypot(np.diff(J['x']), np.diff(J['y'])).sum()),
                a_max=float(norme.max()), jerk=float(np.abs(np.gradient(lisse(a), 0.01)).max()))


def lire(dossier):
    J = np.genfromtxt(Path(dossier) / 'journal.csv', delimiter=',', names=True, dtype=None, encoding='utf-8')
    return J[np.isfinite(J['x'])], json.loads((Path(dossier) / 'evenements.json').read_text(encoding='utf-8'))


def coupe(J, t0, t1):
    return J[(J['t'] >= t0) & (J['t'] <= t1)]


# ------------------------------------------------------------------ notation
def noter_porte(J, E):
    L = []
    for e in E:
        r = dict(essai=e['n'], arrivee_nav=e['arrivee'], ecart_arrivee_m=e.get('ecart_arrivee'))
        if 'fix' in e:
            K = coupe(J, e['t0'], e['t1'])
            m = np.array([marge_porte(*q) for q in zip(K['x'], K['y'], K['yaw'], K['porte'])])
            r.update(erreur_pose_x_m=e['fix'][0], erreur_pose_y_m=e['fix'][1], erreur_cap_deg=math.degrees(e['fix'][2]),
                     erreur_pose_max_m=e['err_max'], portee_m=e['portee'], marge_battant_m=m[:, 0].min(),
                     marge_montants_m=m[:, 1].min(), duree_s=e['t1'] - e['t0'], angle_final_deg=e['angle'])
            r['reussi'] = bool(e['arrivee'] and m.min() > 0 and e['portee'] <= PORTEE_MAX and e['angle'] > 80)
        else:
            r['reussi'] = False
        if 't2' in e:
            K = coupe(J, e['t1'], e['t2'])
            r.update(retour_nav=e['retour'], marge_retour_m=min(min(marge_porte(*q)) for q in
                                                             zip(K['x'], K['y'], K['yaw'], K['porte'])))
        L.append(r)
    return L


def noter_personne(J, E):
    L = []
    for e in E:
        K = coupe(J, e['t0'], e['t1'])
        r = dict(essai=e['n'], distance_visee_m=e['d'], but_atteint=e['but'], reussi=False)
        L.append(r)
        gap = dist_cercle(K['x'], K['y'], K['yaw'], K['x_pers'], Y_PERS, R_PERS)
        r.update(ecart_min_m=gap.min(), contact=bool(gap.min() <= 0), a_max=indicateurs(K)['a_max'])
        av = K['y'] - Y_PERS                   # le couloir descend vers les y decroissants
        entre = (np.abs(K['x_pers'] - K['x']) < DEMI + R_PERS) & (av > 0)
        if not entre.any():
            r['remarque'] = 'la personne n est pas entree devant le robot'
            continue
        i0 = int(np.argmax(entre))
        dans = (np.abs(K['x_pers'] - K['x'][i0]) < DEMI + R_PERS) & (np.arange(len(K)) >= i0)
        r.update(distance_reelle_m=av[i0] - DEMI - R_PERS, vitesse_entree=K['v'][i0])
        fin = np.nonzero(dans)[0][-1]
        arret = np.nonzero((np.abs(K['v']) < 0.01) & (np.abs(K['w']) < 0.02) & (np.arange(len(K)) >= i0))[0]
        if not len(arret) or arret[0] >= fin:
            r['remarque'] = 'pas d arret tant que la personne est la'
            continue
        i1 = int(arret[0])
        P = K[i1:fin + 1]
        r.update(temps_arret_s=K['t'][i1] - K['t'][i0],
                 distance_arret_m=float(np.hypot(np.diff(K['x'][i0:i1 + 1]), np.diff(K['y'][i0:i1 + 1])).sum()),
                 deplacement_m=float(np.hypot(P['x'] - P['x'][0], P['y'] - P['y'][0]).max()),
                 rotation_deg=float(np.degrees(np.abs(np.unwrap(P['yaw']) - P['yaw'][0]).max())))
        rep = np.nonzero(np.abs(K['v'][fin:]) > 0.02)[0]
        if len(rep):
            r['reprise_s'] = K['t'][fin + rep[0]] - K['t'][fin]
        r['reussi'] = bool(gap.min() > 0 and r['deplacement_m'] < 0.02 and r['rotation_deg'] < 2 and e['but'])
    return L


def erreurs(K):
    return (np.hypot(K['x'] - K['x_amcl'], K['y'] - K['y_amcl']),
            np.degrees(np.abs(np.arctan2(np.sin(K['yaw'] - K['yaw_amcl']), np.cos(K['yaw'] - K['yaw_amcl'])))))


def noter_depart(J, E):
    L = []
    for e in E:
        r = dict(essai=e['n'], lieu=e['lieu'], erreur_donnee_m=e['faux'][0], erreur_cap_donnee_deg=e['faux'][2], reussi=False)
        L.append(r)
        if 't1' not in e:
            r['remarque'] = 'lieu non atteint'
            continue
        K = coupe(J, e['t0'], e['t1'])
        d, a = erreurs(K)
        bon = (d < 0.15) & (a < 3)
        r.update(erreur_finale_m=d[-1], erreur_cap_finale_deg=a[-1], reussi=bool(bon[-1]),
                 avance_m=float(np.hypot(np.diff(K['x']), np.diff(K['y'])).sum()))
        if bon[-1]:
            i = 0 if bon.all() else int(np.nonzero(~bon)[0][-1]) + 1
            r.update(temps_pour_se_retrouver_s=K['t'][i] - K['t'][0],
                     distance_pour_se_retrouver_m=float(np.hypot(np.diff(K['x'][:i + 1]), np.diff(K['y'][:i + 1])).sum()))
    return L


def noter_tournee(J, E):
    M, L = murs(), []
    for e in E:
        r = dict(tournee=e['n'], arret=e['lieu'], nav=e['nav'], reussi=False)
        L.append(r)
        K = coupe(J, e['t0'], e['t1'])
        k = indicateurs(K)
        d, a = erreurs(K)
        m = marge_murs(K, M)
        if e['lieu'] == 'laboratoire':
            m = min(m, min(min(marge_porte(*q)) for q in zip(K['x'], K['y'], K['yaw'], K['porte'])))
        ec = math.hypot(K['x'][-1] - e['but'][0], K['y'][-1] - e['but'][1])
        r.update(ecart_but_m=ec, erreur_loc_arret_m=d[-1], erreur_loc_moy_m=np.nanmean(d), erreur_loc_max_m=np.nanmax(d),
                 duree_s=k['duree'], distance_m=k['distance'], a_max=k['a_max'], jerk=k['jerk'], marge_min_m=m,
                 contact=bool(m <= 0), portee_m=e.get('portee'))
        r['reussi'] = bool(e['nav'] and ec < 0.25 and m > 0 and k['a_max'] <= A_MAX and (e.get('portee') or 0) <= PORTEE_MAX)
    return L


def noter(dossier, genre):
    dossier = Path(dossier)
    J, E = lire(dossier)
    L = {'porte': noter_porte, 'personne': noter_personne, 'depart': noter_depart, 'tournee': noter_tournee}[genre](J, E)
    cles = list(dict.fromkeys(k for r in L for k in r))
    with open(dossier / 'resultats.csv', 'w', newline='', encoding='utf-8') as f:
        w = csv.DictWriter(f, cles)
        w.writeheader()
        w.writerows([{k: round(float(v), 4) if isinstance(v, (float, np.floating)) else v for k, v in r.items()} for r in L])
    T = [f'Serie {genre} : {sum(r["reussi"] for r in L)} reussis sur {len(L)}']
    groupes = {f'{d} m': [r for r in L if r['distance_visee_m'] == d] for d in DISTANCES} if genre == 'personne' else {'tous': L}
    for nom, G in groupes.items():
        if not G:
            continue
        if len(groupes) > 1:
            T.append(f'-- {nom} : {sum(r["reussi"] for r in G)} reussis sur {len(G)}')
        for c in cles:
            v = [float(r[c]) for r in G if isinstance(r.get(c), (int, float, np.floating)) and not isinstance(r[c], bool)]
            if v and c not in ('essai', 'tournee', 'distance_visee_m'):
                T.append(f'{c} : moyenne {np.mean(v):.3f}, ecart type {np.std(v, ddof=1) if len(v) > 1 else 0:.3f}, '
                         f'min {min(v):.3f}, max {max(v):.3f} ({len(v)} valeurs)')
    if genre == 'tournee':
        for n in sorted({r['tournee'] for r in L}):
            G = [r for r in L if r['tournee'] == n]
            T.append(f'tournee {n} : {sum(r["duree_s"] for r in G) / 60:.1f} min de trajet, {sum(r["distance_m"] for r in G):.1f} m')
    (dossier / 'bilan.txt').write_text('\n'.join(T) + '\n', encoding='utf-8')
    print('\n'.join(T))


# ------------------------------------------------------------------ deroulement (ROS)
def derouler(sortie, genre, n):
    import signal
    import threading
    import rclpy
    from geometry_msgs.msg import PoseWithCovarianceStamped
    from std_msgs.msg import Float64
    import mission as M

    class Journal(M.Journal):
        """Journal de mission.py, avec le cap AMCL et la personne."""
        def __init__(self):
            super().__init__(sortie, False)
            self.pub_pers = self.create_publisher(Float64, '/personne/x', 10)
            self.pub_init = self.create_publisher(PoseWithCovarianceStamped, '/initialpose', 10)
            self.x_pers, self.marche = X_PERS0, None

        def echantillon(self):
            if self.marche:                    # position de la personne, en temps simule
                self.x_pers = self.marche(self.t())
            self.pub_pers.publish(Float64(data=float(self.x_pers - X_PERS0)))
            if self.actif:
                super().echantillon()
                self.lignes[-1] += [self.etat['yaw_amcl'], self.x_pers]

        def ecrire(self):
            with open(sortie / 'journal.csv', 'w', newline='') as f:
                w = csv.writer(f)
                w.writerow(['t', 'x', 'y', 'yaw', 'v', 'w', 'v_cmd', 'w_cmd', 'd_avant', 'd_arriere', 'limite', 'x_amcl',
                            'y_amcl', 'q_lacet', 'q_epaule', 'q_coude', 'q_poignet', 'porte', 'phase', 'yaw_amcl', 'x_pers'])
                w.writerows(l for l in list(self.lignes) if len(l) == 21)

    portees = []                               # portee demandee a chaque appel, avant l'ecretage de mgi
    mgi = M.mgi

    def mgi_note(*p):
        r = mgi(*p)
        portees.append(r[1])
        return r
    M.mgi = mgi_note

    rclpy.init()
    nav = M.BasicNavigator()
    nav.set_parameters([rclpy.parameter.Parameter('use_sim_time', value=True)])
    jo = Journal()
    ex = rclpy.executors.SingleThreadedExecutor()
    ex.add_node(jo)
    threading.Thread(target=ex.spin, daemon=True).start()
    nav.waitUntilNav2Active(localizer='robot_localization')
    nav.setInitialPose(M.pose(nav, *M.DEPART, dernier=True))
    time.sleep(4.0)
    signal.signal(signal.SIGTERM, lambda *_: (_ for _ in ()).throw(KeyboardInterrupt()))
    jo.actif = True
    jo.commander(M.REPLIE, 0.0)
    E = []

    def sauver():
        jo.ecrire()
        (sortie / 'evenements.json').write_text(json.dumps(E, indent=1), encoding='utf-8')

    def aller(but, phase, limite=240.0, chaque=None):
        """But de Nav2 (x, y, cap [deg]) ; rend vrai si atteint avant `limite` s simulees."""
        jo.phase = phase.replace(',', ' ')
        t0 = jo.t()
        nav.goToPose(M.pose(nav, but[0], but[1], math.radians(but[2])))
        while not nav.isTaskComplete():
            jo.commander()
            if chaque:
                chaque()
            if jo.t() - t0 > limite:
                nav.cancelTask()
                time.sleep(2.0)
                break
            time.sleep(0.03)
        ok = nav.getResult() == M.TaskResult.SUCCEEDED
        M.attendre_sim(jo, 2.0)                # arret complet
        print(f'{phase} : {"atteint" if ok else "MANQUE"} en {jo.t() - t0:.0f} s', flush=True)
        return ok

    def nettoyer_cartes():
        nav.clearAllCostmaps()
        time.sleep(1.0)

    def fermer_porte():
        p0 = jo.porte
        jo.phase = 'fermeture de la porte'
        M.attendre_sim(jo, 3.0, lambda f: jo.commander(porte=p0 * (1 - M.lisse(f))))
        nettoyer_cartes()

    def passer_porte(e):
        portees.clear()
        e['t0'] = jo.t()
        st = M.ouvrir_porte(jo)
        e.update(t1=jo.t(), fix=list(st['fix']), err_max=st['err_max'], portee=max(portees), angle=math.degrees(jo.porte))
        nettoyer_cartes()

    def revenir():
        """Tout droit jusqu'au laboratoire comme dans la mission, demi-tour la-bas, puis retour.

        Mise au point 1 : un but plus proche, a cote de l'axe de la porte, faisait tourner
        le robot contre le battant ouvert ; le moniteur de collision le gardait a l'arret.
        """
        ok = aller((40.05, 2.15, -90), 'vers le laboratoire', 120.0)
        return aller((40.0, 9.0, 90), 'retour par la porte', 120.0) and ok

    def serie_porte():
        aller((40.0, 9.0, -90), 'approche')
        for k in range(n or 10):
            e = dict(n=k + 1)
            E.append(e)
            dp = M.DEVANT_PORTE
            e['arrivee'] = aller((dp[0], dp[1], -90), 'vers la porte')
            e['ecart_arrivee'] = math.hypot(jo.etat['x'] - dp[0], jo.etat['y'] - dp[1])
            if e['arrivee']:
                passer_porte(e)
                e['retour'] = revenir()
                e['t2'] = jo.t()
                if not e['retour']:            # seconde chance pour pouvoir continuer ; le retour reste note manque
                    nettoyer_cartes()
                    if not aller((40.0, 9.0, 90), 'retour (second essai)', 120.0):
                        sauver()
                        break
                fermer_porte()
            else:
                nettoyer_cartes()
                aller((40.0, 9.0, -90), 'reprise de l approche')
            sauver()

    def serie_personne():
        essais = [d for d in DISTANCES for _ in range(n or 5)]
        for k, d in enumerate(essais):
            jo.marche, jo.x_pers = None, X_PERS0
            aller((40.1, 16.6, -90), 'retour au depart')
            nettoyer_cartes()
            e = dict(n=k + 1, d=d, t0=jo.t())
            E.append(e)

            def duree(reste, v, vm=0.40, a=0.12):   # temps du robot pour parcourir reste, en accelerant
                if reste <= 0:
                    return 0.0
                da = (vm * vm - v * v) / (2 * a)
                return (vm - v) / a + (reste - da) / vm if reste > da else (math.sqrt(v * v + 2 * a * reste) - v) / a

            def surveiller():
                if jo.marche:
                    return
                xr, yr, v = jo.etat['x'], jo.etat['y'], max(0.0, jo.etat['v'])
                # + 0,08 m : biais mesure a la mise au point (entree a 1,43, 0,89 et 0,50 m)
                marche = X_PERS0 - (xr + DEMI + R_PERS)
                if v > 0.05 and duree(yr - (Y_PERS + R_PERS + DEMI + d + 0.08), min(v, 0.40)) <= marche / V_PERS:
                    t1, xc = jo.t(), xr
                    e['t_marche'] = t1
                    ta = (X_PERS0 - xc) / V_PERS

                    def x_de(t):
                        u = t - t1
                        if u < ta:
                            return X_PERS0 - V_PERS * u
                        if u < ta + ATTENTE_PERS:
                            return xc
                        return min(X_PERS0, xc + V_PERS * (u - ta - ATTENTE_PERS))
                    jo.marche = x_de
            e['but'] = aller((40.1, 10.0, -90), f'personne a {d} m', chaque=surveiller)
            e['t1'] = jo.t()
            sauver()

    def serie_depart():
        for k, (lieu, (x, y, cap), (r, dire, dcap)) in enumerate(DEPARTS[:n or 6]):
            e = dict(n=k + 1, lieu=lieu, faux=[r, dire, dcap])
            E.append(e)
            if k and not aller((x, y, cap), f'vers {lieu}'):
                sauver()
                continue
            m = PoseWithCovarianceStamped()
            m.header.frame_id = 'map'          # horodatage 0 : derniere transformation connue
            a = jo.etat['yaw'] + math.radians(dcap)
            m.pose.pose.position.x = jo.etat['x'] + r * math.cos(math.radians(dire))
            m.pose.pose.position.y = jo.etat['y'] + r * math.sin(math.radians(dire))
            m.pose.pose.orientation.z, m.pose.pose.orientation.w = math.sin(a / 2), math.cos(a / 2)
            # le robot ne connait pas son erreur : meme incertitude partout, 0,5 m et 10 deg (1 sigma)
            m.pose.covariance[0] = m.pose.covariance[7] = 0.25
            m.pose.covariance[35] = math.radians(10) ** 2
            jo.phase = f'mauvais depart : {lieu}'
            jo.pub_init.publish(m)
            M.attendre_sim(jo, 1.5)
            e['t0'] = jo.t()

            def rouler(v, w, quantite):        # commande directe, rampe de 2 s au depart et a la fin
                T = quantite / (v or w) + 2.0

                def cmd(f):
                    u = f * T
                    g = max(0.0, min(1.0, u / 2.0, (T - u) / 2.0))
                    c = M.Twist()
                    c.linear.x, c.angular.z = v * g, w * g
                    jo.pub_cmd.publish(c)
                M.attendre_sim(jo, T, cmd)
                for _ in range(5):
                    jo.pub_cmd.publish(M.Twist())
                    time.sleep(0.05)
            rouler(0.0, 0.5, 2 * math.pi)
            rouler(0.3, 0.0, 3.0)
            M.attendre_sim(jo, 2.0)
            e['t1'] = jo.t()
            d = math.hypot(jo.etat['x'] - jo.etat['x_amcl'], jo.etat['y'] - jo.etat['y_amcl'])
            da = abs(math.degrees(FUSEAU(jo.etat['yaw'] - jo.etat['yaw_amcl'])))
            print(f'{lieu} : erreur finale {d:.3f} m, {da:.1f} deg', flush=True)
            if d > 0.15 or da > 3:             # perdu : bonne pose redonnee, pour pouvoir faire le depart suivant
                nav.setInitialPose(M.pose(nav, jo.etat['x'], jo.etat['y'], jo.etat['yaw'], dernier=True))
                time.sleep(3.0)
            nettoyer_cartes()
            sauver()

    def serie_tournee():
        for k in range(n or 3):
            def etape(lieu, but, extra=None):
                e = dict(n=k + 1, lieu=lieu, but=list(but), t0=jo.t())
                E.append(e)
                t0 = e['t0']
                e['nav'] = extra(e) if extra else aller(but, f'vers {lieu}', 400.0)
                e.update(t0=t0, t1=jo.t())
                sauver()
                M.attendre_sim(jo, 5.0)
                return e['nav']
            for lieu, but in TOURNEE:
                etape(lieu, but)

            def labo(e):
                dp = M.DEVANT_PORTE
                if not aller((dp[0], dp[1], -90), 'vers la porte', 400.0):
                    return False
                passer_porte(e)
                return aller((40.05, 2.15, -90), 'vers le laboratoire')
            ok = etape('laboratoire', (40.05, 2.15, -90), labo)
            if k + 1 < (n or 3):
                if ok:
                    aller((40.0, 9.0, 90), 'retour par la porte')
                    fermer_porte()
                aller((27.55, 24.85, -90), 'retour a la salle d accouchement', 400.0)

    try:
        {'porte': serie_porte, 'personne': serie_personne, 'depart': serie_depart, 'tournee': serie_tournee}[genre]()
    except KeyboardInterrupt:
        print('serie interrompue')
    jo.actif = False
    sauver()
    noter(sortie, genre)
    sys.stdout.flush()
    ex.shutdown()
    rclpy.try_shutdown()


if __name__ == '__main__':
    args = [a for a in sys.argv[1:] if a != '--sans-film']
    if args[0] == '--noter':
        noter(args[1], args[2])
    else:
        dossier = Path(args[0])
        dossier.mkdir(parents=True, exist_ok=True)
        derouler(dossier, args[1], int(args[2]) if len(args) > 2 else 0)
