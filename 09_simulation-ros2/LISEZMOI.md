# Simulation ROS 2 du robot logistique

Simulation du trajet salle d’accouchement → laboratoire de l’hôpital de Kénitra avec
**ROS 2 Jazzy**, **Gazebo Harmonic** et **Nav2**. Le robot a les valeurs du
rapport (gabarit 0,70 × 0,70 m, roues de 150 mm, voie 0,50 m, 130 kg, deux
lidars à 275° à deux coins opposés). Le plan de l’étage est celui de
`03_matlab/carte/`.

## Résultat (essai 31, `resultats/essai31_portee_corrigee/`)

Le robot part de la salle d’accouchement, s’arrête devant la porte battante
du couloir du laboratoire, suit avec son bras le battant qui s’ouvre sur commande, la franchit puis finit la
mission avec Nav2. Devant la porte, il n’utilise que ses propres capteurs :
distance et cap face au battant fermé par le lidar avant, position latérale
par AMCL, puis odométrie pendant le passage. La pose vraie de Gazebo ne sert
qu’à mesurer les erreurs.

| Mesure | Valeur | Exigence |
|---|---|---|
| Issue | mission réussie, but atteint à 0,20 m | |
| Distance parcourue / plans A* (deux étapes) | 30,06 m / 30,46 m | |
| Durée (temps simulé) | 145 s, dont 41,2 s pour la porte | E3 ≤ 10 min |
| Écart au chemin planifié | RMS 0,19 m, max 0,64 m au premier virage (plan A* non lissé) | |
| Accélération de la charge (norme long. + lat.) | max 0,211 m/s², jamais au-dessus de 0,3 | E1 ≤ 0,3 m/s² |
| Jerk longitudinal (accélération moyennée sur 0,2 s) | max 1,2 m/s³ (non limité par Nav2) | 0,5 m/s³ au chapitre 3 |
| Vitesse max en zone 0,3 / zone 0,4 | 0,30 / 0,40 m/s | limite de la zone |
| Marge minimale gabarit / obstacle | 0,27 m, aucun contact ; battant ouvert à 0,13 m du lidar arrière à 0,19 m/s, dans son champ de protection (0,17 m) : champ à réduire près de la porte | |
| Localisation (AMCL, écart à la vérité terrain) | moyenne 0,07 m, max 0,21 m | |
| Pose estimée devant la porte (lidar + AMCL) | 4,8 cm d’erreur latérale, distance et cap exacts | |
| Bras : portée utilisée | 0,89 m sur 0,96 m | |

**Essai 33** (`resultats/essai33_rayon1pc_nouveau_robot/`, `bash lancer_mission.sh essai33_rayon1pc_nouveau_robot false 0.01`) :
mêmes réglages, roue droite 1 % plus grande que pour l’odométrie (essai 3 du
rapport). Mission réussie ; l’odométrie seule dériverait de 7,5 m
(intégration du journal ; 0,8 m sans erreur de rayon, part due au pas
d’échantillonnage), AMCL reste à 0,09 m en moyenne et 0,25 m au plus ;
accélération max 0,202 m/s², bras à 0,91 m.

Figure du rapport : `06_rapport-final/figures/29_simulation-ros2.pdf`
(écrite par `analyse.py`). Film : `docs/film.mp4`, sur le site du projet (essai 31 rejoué ; le trait au sol est le chemin planifié d’un essai précédent).
L’essai 20 (`resultats/essai20_final/`, sans porte ni bras : 30,0 m en 77 s,
0,274 m/s² au plus) reste la référence du trajet seul.

## Lancer

Dans Ubuntu 24.04 (WSL) avec ROS 2 Jazzy, le paquet lié dans
`~/ros2_ws/src` (pour une installation ailleurs que dans `/opt/ros/jazzy`, donner son
chemin : `ROS_PREFIXE=... bash lancer_mission.sh nominal`) :

```bash
bash lancer_mission.sh nominal          # simulation + Nav2 + mission, sorties dans resultats/nominal
bash lancer_film.sh essai31_portee_corrigee 25    # film rejoué avec ombres et caméra de suivi
python robot_logistique_sim/scripts/analyse.py essai31_portee_corrigee   # sous Windows : bilan + figure 29
python robot_logistique_sim/scripts/generer_monde.py           # sous Windows : cartes et mondes
```

### Voir et piloter la simulation en direct

```bash
bash lancer_interactif.sh            # fenêtres Gazebo + RViz
bash lancer_interactif.sh mission    # idem, la mission complète se déroule seule
```

Les fenêtres s’ouvrent sous Windows 11 (WSLg). Essai du 14 décembre en mode `mission` : réussie, porte ouverte par le bras (39,6 s), 140,6 s simulées (`resultats/direct_mission/bilan.txt`). Avec le rendu logiciel de WSLg, Gazebo ne tourne qu’à environ 20 % du temps réel : la mission dure une dizaine de minutes à l’écran ; pour l’oral, montrer plutôt `../docs/film.mp4`. Dans RViz, le bouton
**Nav2 Goal** puis un clic-glisser sur la carte envoie le robot où l’on veut
(orientation donnée par le glissé) ; on voit le chemin planifié, les cartes de
coûts et les deux balayages lidar. Dans Gazebo, on peut déplacer un objet ou
poser une boîte devant le robot pour le voir contourner. Ce mode tourne en
temps réel (monde `kenitra_direct.sdf`, lisseur de Nav2 réglé pour 1 ×), alors
que les essais mesurés tournent à 0,35 × pour une accélération exacte.

`lancer_mission.sh` arrête d’abord toute simulation restante (y compris les
verrous FastDDS de `/dev/shm`), reconstruit le paquet, lance Gazebo, attend
l’odométrie, puis lance Nav2 et `mission.py`.

## Fichiers

| Fichier | Rôle |
|---|---|
| `scripts/generer_monde.py` | carte Nav2 (murs minces, cloison du labo), masque des zones de vitesse, mondes Gazebo `kenitra.sdf`, `kenitra_film.sdf` et `kenitra_direct.sdf`, porte battante du laboratoire |
| `scripts/regler_nav2.py` | écrit `config/nav2_params.yaml` à partir des paramètres par défaut de Nav2 |
| `scripts/mission.py` | arrêt devant la porte, ouverture par le bras (modèle géométrique inverse), puis but du laboratoire ; journal à 20 Hz (`journal.csv`, `plan.csv`, `bilan.txt`) |
| `scripts/garde_personne.py` | arrêt doux et attente devant une personne, entre le lisseur de vitesse et le moniteur de collision |
| `scripts/analyse.py` | bilan chiffré et figure 29 |
| `scripts/rejouer.py` | film : replace le robot pose par pose et filme avec la caméra de suivi |
| `scripts/verifier_scan.py` | contrôle lidar / carte à une pose connue (`resultats/controle_lidar/`) |
| `scripts/verifier_dh.py` | table DH du bras comparée au robot simulé sur 2 000 poses ; sans ROS, avec numpy |
| `urdf/robot.urdf.xacro` | robot avec bras à 4 axes (lacet, épaule, coude, poignet, segments de 0,48 m, pince) ; la caméra de suivi n’existe qu’avec `camera:=true` (film) |
| `lancer_interactif.sh` | simulation en direct avec Gazebo et RViz |

## Réglages et pourquoi

- **Planificateur A\* (Smac 2D)** : NavFn échouait près des murs.
- **Suivi Regulated Pure Pursuit**, 1 m/s, anticipation proportionnelle à la vitesse.
- **Zones de vitesse** (filtre de vitesse de Nav2, masque `maps/zones_vitesse.pgm`) :
  zones de soins et abords du laboratoire à 30 %, virages et approche du
  laboratoire à 40 %. À 1 m/s dans le virage du laboratoire, l’accélération
  latérale atteignait 0,75 m/s² (essai 15) ; à 0,4 m/s, v²/R ≈ 0,2 m/s².
  Nav2 lit une copie du masque (`zones_vitesse_nav.pgm`) où chaque zone lente
  commence 0,4 m plus tôt : le robot y entre déjà ralenti. L’analyse vérifie
  les vitesses sur les zones exactes (`zones_vitesse.pgm`).
- **Lisseur de vitesse** à 0,12 m/s² : avec la latérale des virages (0,2 au
  plus), la norme reste sous 0,3 m/s², même quand Gazebo ralentit un instant
  sous 0,35 × (essai 24 : 0,35 m/s² avec 0,20 ; essai 27 : 0,33 m/s² au
  départ avec 0,15).
- **Accélération mesurée** sur le journal rééchantillonné à 0,01 s puis
  moyenné sur 0,2 s : le journal n’est pas à pas constant et deux
  échantillons rapprochés donnaient un faux pic (essai 26 : 0,32 au lieu
  de 0,17 m/s² sur une rampe régulière).
- **Porte** : Nav2 s’arrête à 0,10 m près ; le robot se recale ensuite à
  1,5 cm sur le battant, mesuré au lidar avant (droite ajustée sur les
  points devant lui), car le bras n’a que 4 cm de marge de portée. Après la
  porte, les cartes de coûts sont effacées : le battant y laissait des
  obstacles fantômes (essai 21).
- **Mouvement du battant** : il suit une consigne d’angle (`/porte/angle`)
  synchronisée avec le bras. L’essai vérifie la portée du bras et le passage
  du gabarit, pas l’effort de poussée.
- **Simulation à 0,35 × temps réel, fixe** : le lisseur de Nav2 compte en
  temps réel ; ses limites sont multipliées par 0,35. À 0,5, Gazebo ne tenait
  pas toujours la cadence et l’accélération montait à 0,46 m/s².
- **Carte à murs minces** (0,3 m) : avec des murs pleins, AMCL plaçait le
  robot dans le mur au bout du couloir du laboratoire (dérive de 1,3 à 2,5 m).
- **Filtre de vitesse dans la carte locale** : il ne publie la limite que
  lorsqu’elle change ; dans la carte globale, la première publication partait
  avant l’abonnement du contrôleur.
- **Zone d’arrêt** du moniteur de collision (réglage d’origine) à 5 cm du robot de
  0,70 m, soit 4 cm de l’empreinte Nav2 de 0,72 m : trop courte devant une
  personne (`resultats/campagne_personne/avant/`, 1 réussite sur 15). Elle reste
  en place comme dernier recours, derrière la garde ci-dessous.
- **Garde devant les personnes** (`garde_personne.py`) : un point vu par un lidar
  et absent de la carte des murs est un obstacle inconnu. S’il est dans la bande que
  le robot va balayer (1,8 m au moins, plus longue quand la vitesse monte), le robot
  s’arrête avec la décélération juste suffisante, ne pivote plus, et repart quand la
  bande est libre depuis 1 s. Après 15 s sans bouger, l’obstacle est pris pour un
  objet posé et Nav2 le contourne. Nav2 patiente pendant ce temps
  (`failure_tolerance` 30 s, `movement_time_allowance` 40 s).

Traversées de personne, même protocole (`ESSAIS.md`, série C) :

| Personne à | Avant (réglage du rapport) | Avec la garde | Écart minimal avec la garde | Accélération maximale avec la garde |
|---|---|---|---|---|
| 1,5 m | 0 sur 5, un contact | 8 sur 8 | 0,68 à 1,05 m | 0,23 m/s² |
| 1,0 m | 1 sur 5 | 8 sur 8 | 0,24 à 0,52 m | 0,34 m/s² |
| 0,6 m | 0 sur 5 | 5 sur 5 | 0,09 à 0,28 m | 0,99 m/s² |

La série prévue comptait 15 traversées. L’ordinateur a redémarré pendant la 13e : les 12
terminées sont gardées (`campagne_personne/apres/`), et 9 autres ont été faites ensuite avec
les mêmes réglages (`campagne_personne/apres_2/`). Aucune n’a été écartée. À 0,6 m, l’arrêt
demande plus que les 0,3 m/s² de l’exigence E1 : la personne passe avant les prélèvements.

## Historique des essais (`resultats/`)

| Essai | Issue | Ce qu’il a appris |
|---|---|---|
| 7 | arrêt à 25 m | dérive latérale d’AMCL de 1,26 m |
| 8 | arrêt à 3,5 m du but | zone d’approche du moniteur : à-coups à 4,8 m/s² |
| 9 | 1,86 m du but | couloir jumeau à 2,3 m : AMCL se trompe de couloir |
| 11, 12 | 0,61 m / 3,0 m du but | murs pleins de la carte : AMCL dans le mur |
| 13, 14 | réussis | filtre de vitesse inopérant (1 m/s en zone de soins) |
| 15 | réussi | 0,3 / 1 m/s respectés ; latérale 0,75 m/s² en virage |
| 16, 17 | bloqués | régulation par courbure (R min 3,4 m) : blocage aux portes |
| 18, 19 | réussis | zones de virage ; norme max 0,95 puis 0,40 m/s² |
| 20 | réussi | norme max 0,274 m/s², E1 respectée sur tout le trajet (sans porte) |
| 21 | porte ouverte, puis bloqué | battant marqué dans les cartes de coûts ; bras trop court de 6 cm |
| 22 | réussi | recalage et effacement des cartes ; mais 1 m/s jusqu’à la porte : 1,7 m/s² au freinage |
| 23 | réussi | approche à 40 % ; reste 1 m sans limite entre les virages (0,49 m/s²) |
| 24 | réussi | zones anticipées : vitesses tenues ; Gazebo ralenti : 0,35 m/s² |
| 25 | non démarré | mission bloquée à l’attente de Nav2 (découverte ROS), relancé |
| 26 | réussi | porte ouverte par le bras, 0,285 m/s² ; recalage sur la pose vraie de Gazebo |
| 27 | réussi | porte sur la pose estimée (lidar + AMCL, 6,8 cm) ; Gazebo ralenti au départ : 0,33 m/s² |
| 28 | réussi | roue droite +1 % : AMCL 8 / 25 cm, 0,216 m/s² |
| 29 | réussi | porte sur la pose estimée, lisseur 0,12 m/s² : 0,236 m/s², E1 respectée |
| 30 | réussi, bras hors de portée | nouveau robot, bras à gauche : 0,98 m demandés sur 0,96 m |
| **31** | **réussi** | **la pince glisse plus tard le long du battant : 0,89 m, 0,211 m/s², E1 respectée** |
| 32 | bloqué à 0,40 m du but | roue droite +1 % ; carte des limites de vitesse non chargée : 1 m/s partout. Le lancement la vérifie désormais |
| 33 | réussi | essai 32 refait : AMCL 9 / 25 cm, 0,202 m/s² |
| 34 | bloqué après la porte | garde ajoutée ; pose estimée fausse de 11 cm : Nav2 tourne contre le battant ouvert, coin à 7 cm |
| 35 | réussi | après la porte, 1,1 m tout droit avant de rendre la main à Nav2 : 150,7 s, 0,227 m/s², battant à 11 cm au plus près |

Limites : simulation seule (pas de glissement des roues réel) ; la personne est un
cylindre qui traverse toujours au même endroit, à 0,4 m/s. Une personne collée à un mur
(moins de 0,25 m) ou devant le battant du laboratoire n’est vue que par le moniteur de
collision, pas par la garde.
