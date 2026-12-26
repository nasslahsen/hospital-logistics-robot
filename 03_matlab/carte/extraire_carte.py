"""Grille d'occupation a partir d'un plan d'etage reel (HGR Al Idrissi, Kenitra).

Source : JICA, rapport d'etude du concept de base (2006), plan n° 2
« Plan d'Etage, El Idrisi HGR, Kenitra » (page 53 du PDF range dans
01_enonce-et-references/). Le plan est cote : 52,5 m entre axes extremes.

Methode : rendu de la page a 300 dpi, seuillage, fermeture (fusion des
doubles traits des murs) puis ouverture (suppression des traits fins :
mobilier, cotes, arcs de porte). Les etiquettes de texte isolees sont
retirees, l'exterieur du batiment est marque occupe. Grille finale a
0,1 m, ecrite dans carte/ : kenitra_grille.png (noir = occupe) et
kenitra_plan.png (plan d'origine recadre, meme cadrage).

Lancer depuis 03_matlab :  python carte/extraire_carte.py
Dependances : pymupdf, opencv-python, numpy.
"""
import io
import cv2
import numpy as np
import pymupdf

PDF = '../01_enonce-et-references/JICA_2006_maroc_concept-de-base_plans.pdf'
PAGE = 22                       # index 0 : page 53 du rapport
S = 47.257                      # pixels par metre a 300 dpi (52,5 m = 2481 px)

doc = pymupdf.open(PDF)
pix = doc[PAGE].get_pixmap(dpi=300, colorspace=pymupdf.csGRAY)
im = cv2.imdecode(np.frombuffer(pix.tobytes('png'), np.uint8), cv2.IMREAD_GRAYSCALE)
im = cv2.rotate(im, cv2.ROTATE_90_CLOCKWISE)          # page imprimee a l'italienne
c = im[600:1935, 420:3015]                            # cadrage sur le batiment
H, W = c.shape

dark = (c < 140).astype(np.uint8)
walls = cv2.morphologyEx(dark, cv2.MORPH_CLOSE, np.ones((7, 7), np.uint8))
walls = cv2.morphologyEx(walls, cv2.MORPH_OPEN, np.ones((9, 9), np.uint8))

# Enveloppe du batiment (pixels du cadrage) : aile principale, extension du
# bloc operatoire a l'est, passage vers le batiment existant au sud.
poly = (np.array([(133, 35), (1050, 35), (1050, 80), (1272, 80), (1272, 310),
                  (1228, 310), (1228, 445), (978, 445), (978, 640), (913, 640),
                  (913, 493), (133, 493)]) * 2).astype(np.int32)
inside = np.zeros_like(walls)
cv2.fillPoly(inside, [poly], 1)

for _ in range(3):                                    # etiquettes de texte isolees
    n, lab, st, _ = cv2.connectedComponentsWithStats(walls, 8)
    for i in range(1, n):
        x, y, w, h, a = st[i]
        comp = (lab == i).astype(np.uint8)
        d = cv2.dilate(comp, np.ones((15, 15), np.uint8))
        voisin = ((lab > 0) & (lab != i) & (d > 0)).any()
        barre = w > 2.5 * h and h / S < 0.32 and w / S < 2.8
        petit = max(w, h) / S < 0.7 and a / S**2 < 0.15
        if ((barre or petit) and not voisin) or not inside[y + h // 2, x + w // 2]:
            walls[lab == i] = 0

walls[inside == 0] = 1
cv2.polylines(walls, [poly], True, 1, thickness=12)   # murs exterieurs, 0,25 m

cell = S * 0.1
gw, gh = int(round(W / cell)), int(round(H / cell))
grille = cv2.resize(walls.astype(np.float32), (gw, gh), interpolation=cv2.INTER_AREA) > 0.15
cv2.imwrite('carte/kenitra_grille.png', np.where(grille, 0, 255).astype(np.uint8))
cv2.imwrite('carte/kenitra_plan.png', cv2.resize(c, (W // 2, H // 2), interpolation=cv2.INTER_AREA))
print(f'grille {gw} x {gh} cellules, {gw/10:.1f} m x {gh/10:.1f} m')
