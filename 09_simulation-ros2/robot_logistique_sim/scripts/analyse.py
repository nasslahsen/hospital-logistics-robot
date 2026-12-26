"""Analyse de la mission ROS 2 / Gazebo : memes indicateurs que trajectoire.m.

Lit 09_simulation-ros2/resultats/<essai>/journal.csv et plan.csv (ecrits par
mission.py), ecrit resultats/<essai>/bilan_analyse.txt et la figure du
rapport 06_rapport-final/figures/29_simulation-ros2.pdf.

Lancer depuis ce dossier : python analyse.py [essai]   (defaut : nominal)
"""
import sys
from pathlib import Path

import numpy as np
from PIL import Image
from scipy import ndimage

ICI = Path(__file__).resolve().parent
PROJET = ICI.parents[2]
sys.path.insert(0, str(PROJET / '06_rapport-final' / 'figures' / 'scripts'))
from um6ss_plot import plt, setup, french_axes, save, PALETTE  # noqa: E402

RES, R_ROBOT, A_MAX = 0.10, 0.35, 0.30
ARRIVEE = np.array([40.05, 2.15])
OBSTACLES = [(30.0, 32.0, 15.2, 15.9), (38.9, 39.5, 10.5, 11.5)]


def couloir(x, y):
    return ((x >= 20.9) & (x <= 38.7) & (y >= 15.0) & (y <= 17.8)) | \
           ((x >= 38.5) & (x <= 41.4) & (y <= 17.8))


def dist_polyligne(P, Q):
    """Distance de chaque point de Q a la polyligne P."""
    A, B = P[:-1], P[1:]
    AB = B - A
    L2 = np.maximum((AB ** 2).sum(1), 1e-12)
    d = np.empty(len(Q))
    for k, q in enumerate(Q):
        t = np.clip(((q - A) * AB).sum(1) / L2, 0, 1)
        d[k] = np.sqrt(((A + t[:, None] * AB - q) ** 2).sum(1)).min()
    return d


def main():
    essai = sys.argv[1] if len(sys.argv) > 1 else 'nominal'
    dos = PROJET / '09_simulation-ros2' / 'resultats' / essai
    J = np.genfromtxt(dos / 'journal.csv', delimiter=',', names=True, dtype=None, encoding='utf-8')
    P = np.genfromtxt(dos / 'plan.csv', delimiter=',', names=True)
    P = np.column_stack([P['x'], P['y']])
    J = J[np.isfinite(J['x'])]
    # avant la premiere consigne, le robot se pose apres l'apparition (vitesses
    # parasites de 1 a 3 m/s sur 0,1 s) : on part de la premiere consigne
    J = J[np.argmax(np.abs(J['v_cmd']) > 0.005):]
    t = J['t'] - J['t'][0]
    X = np.column_stack([J['x'], J['y']])
    v, w = J['v'], J['w']

    # grille : murs + obstacles temporaires (comme trajectoire.m)
    occ = np.flipud(np.array(Image.open(PROJET / '03_matlab' / 'carte' / 'kenitra_grille.png').convert('L')) < 128)
    ny, nx = occ.shape
    XC, YC = np.meshgrid((np.arange(nx) + 0.5) * RES, (np.arange(ny) + 0.5) * RES)
    for x1, x2, y1, y2 in OBSTACLES:
        occ |= (XC >= x1) & (XC <= x2) & (YC >= y1) & (YC <= y2)
    D = ndimage.distance_transform_edt(~occ) * RES
    ix = np.clip((X[:, 0] / RES).astype(int), 0, nx - 1)
    iy = np.clip((X[:, 1] / RES).astype(int), 0, ny - 1)
    marge = D[iy, ix] - RES / 2 - R_ROBOT

    # accelerations de la charge (moyenne glissante de 0,2 s : bruit de l'odometrie).
    # Le journal n'est pas echantillonne a pas constant (0,02 a 0,08 s) : on
    # reechantillonne a 0,01 s avant de moyenner et de deriver, sinon deux
    # echantillons rapproches font un faux pic (essai 26 : 0,32 au lieu de 0,17).
    dt = np.median(np.diff(t))
    tu = np.arange(t[0], t[-1], 0.01)
    k = 20
    noyau = np.ones(k) / k

    def lisse(u):                        # moyenne glissante, bords prolonges (pas de chute a zero)
        return np.convolve(np.pad(u, (k // 2, k - 1 - k // 2), mode='edge'), noyau, mode='valid')
    vu, wu = np.interp(tu, t, v), np.interp(tu, t, w)
    a_lon_u = np.gradient(lisse(vu), 0.01)
    a_lon = np.interp(t, tu, a_lon_u)
    jerk = np.abs(np.gradient(lisse(a_lon_u), 0.01)).max()   # derivee de l'acceleration, moyennee sur 0,2 s
    a_lat = np.interp(t, tu, lisse(vu * wu))
    a_norm = np.hypot(a_lon, a_lat)
    e = dist_polyligne(P, X)
    # zones de soins lues dans le masque du filtre de vitesse de Nav2 (178 = 30 %)
    masque = np.flipud(np.array(Image.open(PROJET / '09_simulation-ros2' / 'robot_logistique_sim'
                                           / 'maps' / 'zones_vitesse.pgm')))
    pct = np.round(100 * (255 - masque.astype(float)) / 255)
    mx = np.clip((X[:, 0] / 0.1).astype(int), 0, masque.shape[1] - 1)
    my = np.clip((X[:, 1] / 0.1).astype(int), 0, masque.shape[0] - 1)
    v_lim = np.where(pct[my, mx] > 0, pct[my, mx] / 100, 1.0)
    soins = v_lim < 1.0
    dist = np.sum(np.hypot(np.diff(X[:, 0]), np.diff(X[:, 1])))
    lid = np.fmin(J['d_avant'], J['d_arriere'])

    lignes = [
        f"Essai {essai} : ROS 2 Jazzy + Gazebo Harmonic, Nav2 (A* Smac 2D, Regulated Pure Pursuit)",
        f"Duree {t[-1]:.1f} s ; distance parcourue {dist:.2f} m ; longueur du plan A* {np.sum(np.hypot(*np.diff(P, axis=0).T)):.2f} m",
        f"Ecart final au but {np.linalg.norm(X[-1] - ARRIVEE):.3f} m",
        f"Ecart au chemin planifie : RMS {np.sqrt(np.mean(e**2)):.3f} m, max {e.max():.3f} m",
        f"Vitesse max par zone : " + ", ".join(f"limite {l:.2f} -> {v[v_lim == l].max():.2f} m/s" for l in np.unique(v_lim)) + "",
        f"Acceleration (moyenne 0,2 s) : longitudinale max {np.abs(a_lon).max():.3f}, laterale max {np.abs(a_lat).max():.3f}, "
        f"norme max {a_norm.max():.3f} m/s^2 ; duree au-dessus de {A_MAX} : {dt*np.sum(a_norm > A_MAX + 1e-3):.2f} s",
        f"Jerk longitudinal max (acceleration moyennee sur 0,2 s) : {jerk:.2f} m/s^3",
        f"Marge minimale gabarit / obstacle : {marge.min():.3f} m en ({X[marge.argmin(),0]:.1f} ; {X[marge.argmin(),1]:.1f}) m ; "
        f"contact : {'oui' if marge.min() < 0 else 'non'}",
        f"Distance minimale lue par les lidars : {np.nanmin(lid):.2f} m",
    ]
    (dos / 'bilan_analyse.txt').write_text('\n'.join(lignes) + '\n', encoding='utf-8')
    print('\n'.join(lignes))

    # figure : (a) trajet sur le plan, colore par la vitesse ; (b) vitesse et limite de zone
    setup()
    # dessinee a la taille d'impression (0,78 x 16 cm) : les polices ne sont pas reduites
    fig = plt.figure(figsize=(4.95, 2.6))
    gs = fig.add_gridspec(1, 2, width_ratios=[1.35, 1])
    ax = fig.add_subplot(gs[0])
    fond = np.ones((ny, nx, 3))
    if pct.shape == (ny, nx):            # zones lues dans le masque de Nav2
        fond[pct == 30] = (0.88, 0.92, 0.97)
        fond[pct == 40] = (0.74, 0.82, 0.92)
    else:
        fond[~couloir(XC, YC)] = (0.90, 0.93, 0.97)
    fond[occ] = (0.25, 0.25, 0.25)
    ax.imshow(fond, origin='lower', extent=[0, nx * RES, 0, ny * RES], interpolation='nearest')
    ax.plot(P[:, 0], P[:, 1], ':', color='k', lw=0.9, label='plan A* (Nav2)')
    sc = ax.scatter(X[:, 0], X[:, 1], c=v, s=2, cmap='viridis', vmin=0, vmax=max(0.45, round(v.max() + 0.05, 1)), label='robot (Gazebo)')
    if 'phase' in J.dtype.names:         # porte du laboratoire, ouverte par le bras
        ax.plot([39.4, 40.6], [6.5, 6.5], color=PALETTE['porange'], lw=2.2, solid_capstyle='butt')
        ax.annotate('porte', (39.4, 6.5), (36.0, 4.0), fontsize=7, ha='right', va='center',
                    bbox=dict(boxstyle='round,pad=0.15', fc='w', ec='none'),
                    arrowprops=dict(arrowstyle='->', lw=0.7, color=PALETTE['porange']))
    i_max = e.argmax()                   # plus grand ecart au plan (virage coupe)
    ax.annotate(f'écart max {e[i_max]:.2f} m'.replace('.', ','), X[i_max], (31.0, 11.0),
                fontsize=7, ha='center', va='center', bbox=dict(boxstyle='round,pad=0.15', fc='w', ec='none'),
                arrowprops=dict(arrowstyle='->', lw=0.7, color='k'))
    ax.set_xlim(19, 43); ax.set_ylim(0, 26.5); ax.set_aspect('equal')
    ax.set_xlabel('x [m]'); ax.set_ylabel('y [m]'); french_axes(ax)
    cb = fig.colorbar(sc, ax=ax, fraction=0.04, pad=0.02); cb.set_label('v [m/s]')
    cb.ax.yaxis.set_major_formatter(plt.FuncFormatter(lambda u, _: f'{u:.1f}'.replace('.', ',')))
    ax.set_title('(a) Trajet simulé', fontsize=9)
    from matplotlib.patches import Patch
    poignees, noms = ax.get_legend_handles_labels()
    poignees += [Patch(color=(0.88, 0.92, 0.97)), Patch(color=(0.74, 0.82, 0.92))]
    noms += ['limite 0,3 m/s', 'couloir, virages 0,4 m/s']
    poignees[1] = plt.Line2D([], [], marker='o', ls='', ms=3, color=plt.get_cmap('viridis')(0.6))
    fig.legend(poignees, noms, loc='lower center', ncol=4, fontsize=6.5, frameon=False,
               columnspacing=1.0, handlelength=1.4, bbox_to_anchor=(0.5, 0.0))
    ax2 = fig.add_subplot(gs[1])
    ax2.plot(t, v, color=PALETTE['pblue'], lw=1.2, label='vitesse')
    ax2.plot(t, v_lim, '--', color=PALETTE['porange'], lw=1.0, label='limite de zone')
    if 'phase' in J.dtype.names:         # arret devant la porte et passage, bras deploye
        porte = np.array([p not in ('navigation', 'arrivee', 'fermeture de la porte') for p in J['phase']])
        if porte.any():
            ax2.axvspan(t[porte].min(), t[porte].max(), color=PALETTE['pgrey'], alpha=0.18, lw=0,
                        label='porte (bras)')
    ax2.set_xlabel('t [s]'); ax2.set_ylabel('v [m/s]')
    ax2.set_ylim(0, 1.45 * max(v.max(), v_lim.max())); french_axes(ax2)
    ax2.legend(loc='upper center', fontsize=6.5, ncol=2, columnspacing=0.8, handlelength=1.4)
    ax2.set_title('(b) Vitesse et limite de zone', fontsize=9)
    fig.tight_layout(rect=(0, 0.05, 1, 1))
    save(fig, '29_simulation-ros2')


if __name__ == '__main__':
    main()
