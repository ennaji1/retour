# Retour station par vision

## Modèle retenu — 12 décembre 2026

La nouvelle chaîne **réseau V2 + supervision géométrique visuelle** a réussi **30 essais Gazebo consécutifs**, avec des départs tirés avant exécution, sans suppression de cas et sans symétrisation. Le réseau seul obtient 187/200 départs numériques ; la chaîne complète 200/200 numériques. Le résiduel appris n’est pas retenu.

Entrées : quatre coins rectifiés et dix couples de vitesses mesurées aux roues. Sorties : v et ω. La pose mondiale sert uniquement à l’évaluation. Géométrie : entraxe 51,5 cm, rayon 10 cm, caméra centrée 17 cm devant l’essieu et 31 cm au-dessus du sol, roue folle arrière.

- [Chapitre PDF mis à jour, 28 pages](chapitre/main.pdf)
- [Sources Overleaf](Retour_Station_Overleaf.zip)
- [Modèle, configuration et code](solutions/neuronal/)
- [Sélection et empreintes](solutions/neuronal/selection.json)
- [Les 30 essais : images, traces et contrôle indépendant](archives/resultats_30_Gazebo_20261212.zip)
- [Vidéo de la caméra Gazebo](medias/demonstrations_gazebo.mp4)

## Lancer la simulation et la vue caméra

Avec le conteneur du projet `ewslni_gpu` (ROS 2 Humble / Gazebo Classic) :

```bash
cd solutions/neuronal
bash installer_vision_gazebo.sh
bash lancer_gazebo.sh --episodes 30 --seed 121234
```

Dans un deuxième terminal, depuis le même dossier :

```bash
bash voir_camera.sh
```

Q ferme la vue. Elle enregistre les images reçues dans `medias/`. La vidéo principale est un montage accéléré des vues caméra archivées des 30 essais, du départ à la cible. Une capture continue supplémentaire de la vue ouverte est fournie dans `medias/camera_directe.mp4`, avec v et ω. L’encodage à 15 images/s ne mesure pas le temps physique.

Pour construire l’environnement depuis ce dépôt :

```bash
docker build -t retour-station .
xhost +si:localuser:root
docker run --rm -it -e DISPLAY="$DISPLAY" -e LIBGL_ALWAYS_SOFTWARE=1 -v /tmp/.X11-unix:/tmp/.X11-unix -v "$PWD":/travail retour-station -lc 'bash lancer_simulation.sh neuronal 30 121234'
```

## Calibration et comparaison réelle–Gazebo

L’étude [Conformite_Camera_20261211](Conformite_Camera_20261211/README.md) conserve les 26 photos comparées, 104 coins, RMS 0,925 px et maximum 1,659 px. Elle est intégrée de manière condensée au nouveau chapitre. Les poses PnP utilisent le même K que le rendu : il s’agit d’une cohérence géométrique conditionnée par cette calibration.

## Préparer le robot réel

Le portage conserve les poids et le contrôleur de la campagne des 30 essais ; le contexte vient cette fois des encodeurs Arduino, à environ 100 ms. Le firmware reprend les PID du robot et le brochage confirmé (gauche DIR2/PWM3/encodeur19–18 ; droite DIR4/PWM5/encodeur20–21), sans MPU. Il a été compilé pour Mega 2560 ; les nouveaux essais moteurs restent à réaliser.

Depuis `solutions/neuronal` :

```bash
bash installer_reel.sh
```

Téléverser [`reel/arduino_retour/arduino_retour.ino`](solutions/neuronal/reel/arduino_retour/arduino_retour.ino) sur la Mega, puis fermer le moniteur série.

Aperçu caméra et encodeurs :

```bash
bash lancer_reel.sh --duree 120
```

Pour le jour de l’essai réel :

```bash
bash lancer_reel.sh --execute --vitesse 0.15 --duree 120
```

R démarre, Espace suspend, Q quitte. La Logitech et l’Arduino sont recherchés automatiquement ; `--camera` et `--port` permettent de préciser les périphériques. Voir [le protocole, les paramètres et les enregistrements](solutions/neuronal/reel/README.md).

## Rapport Word modifiable

- [Document Word principal — thème clair et texte automatique](chapitre/Retour_station_editable.docx)
- [Variante Word sombre](chapitre/Retour_station_sombre.docx)
- [Guide des versions et de l’édition](chapitre/README_WORD.md)

Même contenu et notations que le PDF : 21 figures, 9 tableaux, équations Word éditables et numérotation conservée. Le rendu de contrôle fait 27 pages pour Word et 28 pour le PDF LaTeX ; la pagination dépend du lecteur et des polices.

## Deuxième solution historique : IA + PnP

Le dossier `solutions/distance/` conserve son modèle longueur/cap puis alignement PnP, distinct de la chaîne retenue ci-dessus. Ses résultats historiques ne sont pas les 30 essais du nouveau modèle. `bash lancer_simulation.sh distance 4` rejoue sa campagne.

Le chapitre conserve les observations de terrain des anciennes plateformes et réserve les tableaux des prochains essais réels. Licence GPL-3.0.
