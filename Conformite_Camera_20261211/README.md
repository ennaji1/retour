# Correspondance caméra réelle et caméra Gazebo

Cette étude reproduit **26 photographies réelles** dans Gazebo Classic. Pour chaque photographie, la pose complète de la caméra est estimée à partir du marqueur ArUco, puis une caméra virtuelle est placée à cette pose. Les quatre coins détectés dans le rendu sont comparés aux quatre coins réels rectifiés.

## Résultats

| Grandeur | Valeur |
|---|---:|
| Photos analysées, poses PnP valides et rendus comparés | 26 / 26 |
| Correspondances de coins | 104 |
| RMS global des distances entre coins | **0,925 px** |
| Distance médiane | 0,795 px |
| Percentile 95 des distances | 1,499 px |
| Plus grande distance entre deux coins correspondants | **1,659 px** |
| Coins sous 1 pixel | 70 / 104 |
| Coins sous 2 pixels | 104 / 104 |

Ces valeurs sont calculées sur les **26 photos**, sans retrait d'un cas défavorable. Les six paires d'images de la planche illustrent des distances, des côtés et des résidus différents ; elles ne définissent pas le sous-ensemble utilisé pour calculer les résultats.

![Déroulement de la méthode](figures/01_deroulement_methode.png)

## 1. Acquisition des observations réelles

La caméra est installée sur un support. L'utilisateur prend plusieurs photographies à des positions et orientations libres, avec le marqueur entièrement visible. Aucun déplacement du robot n'est commandé. Le repère est **ArUco ID 23, DICT_4X4_100**, avec un carré noir de **10 cm** de côté.

Les images et la calibration sont utilisées à **1920 × 1080 pixels**. Un appui sur Espace enregistre une image brute ; Q termine la capture et lance les calculs. Les mesures au mètre de la campagne précédente ne sont pas utilisées ici. L'inclinaison fixe précédemment estimée n'est pas imposée non plus : chaque photo possède sa propre rotation PnP.

Les intrinsèques proviennent de la calibration de Zhang du 9 décembre 2026. La matrice utilisée est :

```text
K = [1409.272436     0          993.852394
        0        1412.091283   525.036944
        0           0            1      ]
```

Les coefficients de distorsion sont conservés dans `donnees/calibration.yaml`. Les coordonnées sont comparées dans le repère pixel associé à ce K, avant toute réduction d'image destinée à la présentation.

## 2. Détection des quatre coins et estimation PnP

Le détecteur fournit les quatre coins ordonnés du carré. Ils sont associés aux quatre points métriques du marqueur, dans un repère centré sur le carré : X vers la droite, Y vers le haut et Z sortant de la face imprimée.

Pour un côté a = 0,10 m, les points sont :

```text
P0 = (−a/2, +a/2, 0)       P1 = (+a/2, +a/2, 0)
P3 = (−a/2, −a/2, 0)       P2 = (+a/2, −a/2, 0)
```

PnP recherche une rotation R et une translation t reliant les points du marqueur au repère optique :

```text
P_optique = R P_marqueur + t
```

La projection de ces points, avec K et la distorsion, doit approcher les pixels détectés. Le solveur examine les solutions planes IPPE_SQUARE et une solution itérative ; un raffinement local réduit la reprojection. Les profondeurs doivent être positives et la caméra devant la face imprimée. La solution retenue minimise le résidu parmi les candidats admissibles. Les ambiguïtés d'une pose plane ne disparaissent pas parce que ce résidu est petit.

## 3. Passage de la pose PnP à Gazebo

La translation t n'est pas directement la position de la caméra dans le repère du marqueur. Celle-ci est obtenue par inversion de la transformation :

```text
C_marqueur = −Rᵀ t
```

![Passage de la pose PnP à Gazebo](figures/02_pose_camera.png)

Le repère optique utilise les axes droite, bas, avant. La caméra Gazebo utilise avant, gauche, haut. La matrice A convertit un vecteur caméra Gazebo en vecteur optique :

```text
A = [[0, −1, 0], [0, 0, −1], [1, 0, 0]]
R_camera_Gazebo_dans_marqueur = Rᵀ A
```

La position C et le quaternion de cette rotation sont transmis au service de placement de Gazebo. Le monde contient un marqueur fixe et une caméra libre. Il ne contient pas de châssis à compenser : aucun décalage essieu–caméra n'intervient dans ce test.

La caméra virtuelle rend une nouvelle image après chaque placement. Plusieurs images nouvelles sont attendues avant la sauvegarde pour ne pas comparer la photographie précédente à la pose suivante. Les coins simulés proviennent d'une nouvelle détection dans le **rendu Gazebo**, et non simplement de la projection analytique des points 3D.

## 4. Comparer les deux images dans le même repère pixel

La photographie réelle contient la distorsion de l'objectif, alors que ce monde Gazebo emploie un rendu pinhole. Les coins réels sont donc rectifiés par `undistortPoints(K, distorsion, P=K)`.

Les intrinsèques natives publiées par Gazebo sont lues dans `camera_info`. Si elles diffèrent des valeurs demandées, les coins simulés sont convertis de K_native vers K. Les pixels comparés ont ainsi la même signification. Les images destinées à la planche sont rectifiées de la même manière.

Cette distinction évite de mélanger une erreur de rendu, un changement d'intrinsèques et la distorsion réelle. Le contrôle « rendu / projection idéale » est enregistré séparément du contrôle « réel rectifié / rendu ».

## 5. Lecture des erreurs

Pour la photo j et le coin i, on définit :

```text
Δu = u_Gazebo − u_réel_rectifié
Δv = v_Gazebo − v_réel_rectifié
e(j,i) = sqrt(Δu² + Δv²)
RMS_global = sqrt( somme e(j,i)² / 104 )
```

Le RMS global porte sur des distances **euclidiennes de coins**, exprimées en pixels. Il ne s'agit ni d'une erreur métrique en centimètres, ni d'un taux de réussite de docking. Le maximum de 1,659 px est le maximum des 104 distances entre coins correspondants.

![Erreurs par photo](figures/03_erreurs_par_photo.png)

Le premier panneau présente le RMS de chaque photo et son coin le plus éloigné. Le second sépare deux résidus : l'ajustement PnP sur l'image réelle et l'écart entre le rendu et la projection idéale de sa pose. Ces mesures ne doivent pas être confondues avec le RMS global réel–Gazebo.

![Distribution des erreurs](figures/04_distribution_erreurs.png)

La moitié des coins présente un écart inférieur à 0,795 px ; 95 % des écarts sont inférieurs à 1,499 px. Les 104 correspondances restent sous 2 px.

![Correspondances et résidus signés](figures/05_correspondance_pixels.png)

Les coordonnées horizontales et verticales suivent la diagonale réel = Gazebo. Le nuage des résidus signés permet de rechercher un décalage systématique, qui serait moins visible dans une seule valeur RMS.

![Positions et distances observées](figures/06_positions_observees.png)

Les distances normales estimées par PnP s'étendent approximativement de **0,263 à 1,144 m**. Elles décrivent la couverture reconstruite de cette campagne, pas des distances indépendamment mesurées.

## 6. Exemples d'images

![Six reproductions de photographies](figures/07_comparaisons_images.jpg)

Chaque paire montre la même région dans l'image réelle rectifiée et le rendu Gazebo. Les contours sont ceux détectés dans chaque image. L'éclairage et les couleurs ne sont pas reproduits à l'identique : l'évaluation porte sur la géométrie des coins. Le recadrage et la réduction servent uniquement à rendre les coins lisibles ; les erreurs numériques restent calculées à la résolution d'origine.

## Conclusion de l'essai

Le rendu Gazebo reproduit les coins des 26 photographies avec un écart global de **0,925 pixel RMS**. La chaîne détection → PnP → conversion des repères → placement → rendu → rectification est donc cohérente sur ces observations.

La pose PnP est calculée avec la même matrice K que celle utilisée pour reconstruire la scène. Le résultat évalue cette cohérence conditionnée par K ; il ne fournit pas une validation métrique indépendante des positions, ni une performance de navigation. Les résultats de la précédente campagne au mètre restent distincts.

## Contenu du dossier

- `figures/` : six figures en PNG/PDF et une planche d'images.
- `donnees/` : les 104 écarts, les résultats par photo, les poses compactes, les coins simulés et la calibration.
- `code/` : les scripts utiles à la capture, au calcul PnP, au rendu et à la comparaison ; régénération des figures numériques incluse.
- `etude_camera.tex` et `main.tex` : texte et figures compilables en PDF avec pdfLaTeX.

Les 26 photographies originales, les rendus bruts et les longues listes de candidats PnP restent dans la session locale `pnp_arbitraire_20261211T192840Z_73b896`. Le dossier publié conserve les données numériques complètes et des exemples visuels, sans dupliquer toute la collecte.

## Réutiliser le programme

Dans un environnement équipé de Gazebo Classic et ROS 2 Humble (ou avec le conteneur `ewslni_gpu` utilisé dans le projet) :

```bash
bash code/lancer_photos_pnp.sh
```

Espace enregistre une photo, Q lance l'analyse et les rendus. `PYTHON_CAMERA` permet de choisir le Python contenant OpenCV ArUco, NumPy, SciPy, PyYAML et Matplotlib. Dans ce dossier autonome, la calibration fournie est utilisée par défaut. La nouvelle capture s'enregistre dans `captures/` et ne remplace pas les résultats des 26 photos.

```bash
python code/regenerer_graphiques.py
```

Cette seconde commande régénère les figures numériques et les schémas à partir des fichiers compacts fournis. La planche de six comparaisons est livrée comme image ; sa régénération demande les photographies originales et les rendus de la session locale.
