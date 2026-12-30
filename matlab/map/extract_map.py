"""Occupancy grid from a real floor plan (HGR Al Idrissi, Kenitra).

Source: JICA, basic design study report (2006), plan no. 2
"Plan d'Etage, El Idrisi HGR, Kenitra" (page 53 of the PDF, which is not
in this repository). The plan has dimensions: 52.5 m between the outer axes.

Method: page rendered at 300 dpi, threshold, closing (merges the double
lines of the walls), then opening (removes thin lines: furniture,
dimensions, door arcs). Isolated text labels are removed and the outside of
the building is marked as occupied. Final grid with a 0.1 m step, written to
map/: kenitra_grid.png (black = occupied) and kenitra_plan.png (the
original plan, cropped the same way).

Run from the matlab folder:  python map/extract_map.py
Needs pymupdf, opencv-python and numpy.
"""
import io
import cv2
import numpy as np
import pymupdf

PDF = 'JICA_2006_floor_plans.pdf'  # put the report here first
PAGE = 22                       # index 0: page 53 of the report
S = 47.257                      # pixels per metre at 300 dpi (52.5 m = 2481 px)

doc = pymupdf.open(PDF)
pix = doc[PAGE].get_pixmap(dpi=300, colorspace=pymupdf.csGRAY)
im = cv2.imdecode(np.frombuffer(pix.tobytes('png'), np.uint8), cv2.IMREAD_GRAYSCALE)
im = cv2.rotate(im, cv2.ROTATE_90_CLOCKWISE)          # page printed in landscape
c = im[600:1935, 420:3015]                            # cropped to the building
H, W = c.shape

dark = (c < 140).astype(np.uint8)
walls = cv2.morphologyEx(dark, cv2.MORPH_CLOSE, np.ones((7, 7), np.uint8))
walls = cv2.morphologyEx(walls, cv2.MORPH_OPEN, np.ones((9, 9), np.uint8))

# Outline of the building (pixels of the crop): main wing, extension of the
# operating theatre to the east, passage to the existing building to the south.
poly = (np.array([(133, 35), (1050, 35), (1050, 80), (1272, 80), (1272, 310),
                  (1228, 310), (1228, 445), (978, 445), (978, 640), (913, 640),
                  (913, 493), (133, 493)]) * 2).astype(np.int32)
inside = np.zeros_like(walls)
cv2.fillPoly(inside, [poly], 1)

for _ in range(3):                                    # isolated text labels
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
cv2.polylines(walls, [poly], True, 1, thickness=12)   # outer walls, 0.25 m

cell = S * 0.1
gw, gh = int(round(W / cell)), int(round(H / cell))
grille = cv2.resize(walls.astype(np.float32), (gw, gh), interpolation=cv2.INTER_AREA) > 0.15
cv2.imwrite('map/kenitra_grid.png', np.where(grille, 0, 255).astype(np.uint8))
cv2.imwrite('map/kenitra_plan.png', cv2.resize(c, (W // 2, H // 2), interpolation=cv2.INTER_AREA))
print(f'grille {gw} x {gh} cellules, {gw/10:.1f} m x {gh/10:.1f} m')
