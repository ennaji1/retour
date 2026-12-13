# Retour autonome à la station de recharge

Une seule méthode est retenue : un réseau d’imitation propose `(v, ω)` à partir des quatre coins ArUco et des vitesses réellement mesurées ; une correction géométrique maintient la visibilité et ajuste l’approche. Les commandes d’avance sont positives ou nulles, sans phase de recul ni relais de docking PnP.

- [Rapport PDF](rapport/Retour_station.pdf)
- [Rapport Word](rapport/Retour_station_camera_complete.docx)
- [Vidéo caméra Gazebo, lecture accélérée](medias/demonstration_gazebo.mp4)
- [Modèle et programmes](modele_retenu/)
- [Validation de la caméra](validation_camera/)

Le dossier du rapport contient uniquement les versions PDF et Word du même chapitre. Les équations sont conservées au format Word. Les graphiques Word conservent leurs classeurs de données intégrés. Les six schémas sont des groupes de formes et de textes Word modifiables. Les photographies conservent leurs pixels d’origine. Télécharger le fichier Word pour modifier les graphiques et les formes dans l’application de bureau. Les titres de niveaux 1 à 3 sont des styles de titres Word, reconnus par la table des matières lors de l’intégration au rapport commun. La partie caméra présente la projection homogène, la distorsion et les 26 vues du damier avant les paramètres calibrés. Les calculs détaillés de calibration sont regroupés en annexe.

## Configuration sélectionnée

Poids uniques : `modele_retenu/modeles/avance25_arret20_v2/modele_numpy.npz`.
SHA-256 : `7672a17c76684223430dddb20fe1e7a325f5842d3d84e0ed1061d05bf2070637`.

Les 28 entrées externes sont les huit coordonnées rectifiées des coins et dix couples de vitesses encodeurs. La calibration, la pose caméra, la référence visuelle et les empreintes des sources sont dans `modele_retenu/config/` et `selection.json`. Le traitement fonctionne à environ 10 Hz ; la liaison série entretient les consignes à 20 Hz.

La vitesse maximale est 0,25 m/s et l’arrêt visuel utilise 20 pixels sur la grille 1280 × 720. Les limites du champ, les rotations et le freinage peuvent réduire la commande. La vitesse « réseau », la vitesse corrigée, la vitesse transmise et la mesure encodeur sont enregistrées séparément.

## Résultats et périmètre

Sur les mêmes 200 départs numériques, le réseau seul obtient 119 arrivées et la chaîne corrigée 200. Les résultats concernent un angle de position de ±30° et une distance longitudinale de 1 à 2,556 m. Les rapports d’exécution distinguent ces calculs cinématiques des rendus et de la dynamique Gazebo.

La comparaison optique porte sur 26 photographies, soit 104 coins : RMS de 0,925 pixel entre coins réels rectifiés et coins rendus. Les poses PnP étant estimées avec le même K, cette mesure vérifie la cohérence de reproduction et ne remplace pas une comparaison avec des poses physiques mesurées indépendamment.

La correction anticipe le freinage avant la cible et la rampe utilise le temps réellement écoulé entre décisions. La vitesse maximale reste à 25 cm/s. Les six nouveaux départs Gazebo réussissent en 13,05 à 28,05 secondes ; les fichiers de validation distinguent chaque campagne et ses sources.

Un exemple réel enregistré atteint le seuil avec une erreur maximale de 14,41 pixels. Il précède le dernier réglage de finition. Les versions historiques des méthodes et des essais restent dans l’historique Git ; la branche principale présente uniquement cette sélection.

## Robot réel

Sous Linux, installer Python 3.10 ou plus récent et les dépendances système :

```bash
sudo apt install python3-venv libgl1 libglib2.0-0 fonts-dejavu-core
cd modele_retenu
bash installer_reel.sh
```

Téléverser `reel/arduino_brochage_verifie/arduino_brochage_verifie.ino` sur une Mega 2560. Le profil vérifié utilise :

| Roue | DIR | PWM | Encodeur A–B |
|---|---:|---:|---:|
| Gauche | 7 | 6 | 21–20 |
| Droite | 2 | 3 | 19–18 |

Les signes moteur et encodeur sont définis dans le firmware. L’entraxe de calcul encodeur du firmware est 0,520 m ; celui de la géométrie d’apprentissage est 0,515 m. Ces deux valeurs sont conservées et explicitement distinguées.

Pour accéder au port série, ajouter une fois l’utilisateur au groupe puis rouvrir sa session :

```bash
sudo usermod -aG dialout "$USER"
```

Aperçu caméra et calcul sans commande moteur :

```bash
bash lancer_reel.sh --profil verifie --omega-sign 1 --vitesse 0.25 --duree 120
```

Exécution :

```bash
bash lancer_reel.sh --profil verifie --omega-sign 1 --execute --vitesse 0.25 --duree 120
```

**R** démarre, **Espace** suspend, **Q** arrête. Les options `--camera /dev/video2` et `--port /dev/ttyACM0` remplacent la détection automatique si nécessaire. Les images et les journaux sont sauvegardés dans `donnees/reel/`.

## Gazebo

Le Dockerfile utilise ROS 2 Humble et Gazebo Classic :

```bash
docker build -t retour-station .
docker run -dit --name ewslni_gpu --network host \
  -e DISPLAY="$DISPLAY" -v /tmp/.X11-unix:/tmp/.X11-unix retour-station
xhost +si:localuser:root
cd modele_retenu
bash lancer_gazebo.sh --episodes 30 --seed 121307 --angle-max 30 --distance-min 1
```

Dans un second terminal, ouvrir la caméra :

```bash
cd modele_retenu
bash voir_camera.sh
```

`--episodes 30` définit le nombre de départs à essayer ; ce paramètre ne constitue pas une affirmation de 30 réussites. Les résultats, images et traces sont conservés dans `donnees/gazebo_*`.

## Perspectives

Le rapport relie l’optimisation du profil de vitesse à celle du calcul sur le PC : délai acquisition–traitement–commande, variabilité de ce délai, fraîcheur des images et marge du marqueur dans le champ. Ce sont des pistes d’amélioration ; le profil adaptatif complet reste à développer.

## Apprentissage et évaluation

Les sources de génération Bézier, d’apprentissage par imitation et d’évaluation sont présentes. Le réseau a été affiné à partir d’une architecture existante sur 81 607 exemples, pendant 100 époques. Aucun résiduel appris n’est actif. La correction est une loi géométrique distincte des poids.

Le fichier de configuration d’entraînement conserve l’empreinte de l’initialisation historique. Seuls les poids retenus pour l’exécution sont distribués ; ce paquet ne prétend pas régénérer à l’identique l’initialisation et toutes les données d’origine.

Pour recalculer la comparaison numérique après installation :

```bash
.venv-reel/bin/python evaluer_cinematique.py modeles/avance25_arret20_v2/modele_numpy.npz --seed 121303 --n 200
.venv-reel/bin/python evaluer_cinematique.py modeles/avance25_arret20_v2/modele_numpy.npz --hybride --seed 121303 --n 200
```
