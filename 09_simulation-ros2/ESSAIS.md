# Protocole d’essais du robot dans la simulation

Les critères sont fixés avant les essais. Chaque essai est noté avec la
position vraie de Gazebo, que le robot n’utilise jamais pour se déplacer.
Un essai raté reste dans `resultats/` et compte dans le total.

| Essai | Ce qui est fait | Répétitions | Critère |
|---|---|---|---|
| A. Tournée | Salle d’accouchement, puis salle de réveil (44,0 ; 22,0), entrée du bloc (47,0 ; 17,6), expectante (30,0 ; 10,0), hall d’attente (11,0 ; 16,5), et enfin laboratoire (40,05 ; 2,15) avec la porte | 1 tournée de 5 arrêts, refaite 2 fois | arrêt à moins de 0,25 m du but, aucun contact, E1 ≤ 0,3 m/s² |
| B. Mauvais départ | La position donnée au robot est fausse de 0,5 à 1,0 m et de 0 à 20°, il tourne sur place puis avance de 3 m | 6 départs différents | erreur finale sous 0,15 m et 3° |
| C. Personne sur le chemin | Une personne (cylindre de 0,40 m) entre dans le couloir devant le robot à 0,4 m/s, à 1,5 m, 1,0 m et 0,6 m, reste 5 s, puis repart | 5 par distance | aucun contact, robot immobile tant qu’elle est là, trajet repris ensuite |
| D. Porte | Le robot ouvre la porte, passe, revient, et recommence | 10 | porte ouverte sans contact, portée du bras ≤ 0,96 m |

Mesures notées :

- A : écart au but et erreur de localisation à chaque arrêt, durée, distance, accélération, jerk, marge aux murs.
- B : erreur de position et de cap avant et après, durée et distance pour se retrouver.
- C : temps entre l’entrée de la personne dans la zone et l’arrêt, distance parcourue, écart minimal, durée avant la reprise. À comparer à la distance d’arrêt calculée par `03_matlab/distance_arret.m`.
- D : erreur de la pose estimée, portée du bras, marge du battant, durée ; moyenne, écart type et pire cas.

La durée de la tournée est comparée aux 45 min de tenue au froid du conteneur (`03_matlab/bilan_thermique.m`).

Non prévu : prise d’objets par le bras et ouverture des tiroirs, que le modèle ne contient pas.

La méthode (essais courts, vérité terrain réservée à la notation, limites
énoncées) s’inspire de la page
[AIBOMED](https://aibomech.com/projects/medical-disinfection-robot/) de Basheer Al-Tawil.
