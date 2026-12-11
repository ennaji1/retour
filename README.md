# Retour station par vision

Deux solutions documentées, un modèle retenu pour chacune :

| Solution | Poids | Entrée | Sortie |
|---|---|---|---|
| Bézier + résiduel | `solutions/neuronal/modeles/camera_centre_v2/modele.npz` | 4 coins et 10 couples de vitesses mesurées | v, ω |
| IA + PnP | `solutions/distance/modeles/distance_angle/modele.npz` | 4 coins rectifiés | longueur et correction de cap, puis séquence PnP |

Le chapitre LaTeX intégrable est dans `chapitre/`. Il regroupe calibration, cinématique, simulation, apprentissage et essais dans « Retour station ». La rubrique **Test de calibrage** est réservée à la comparaison réelle–Gazebo ultérieure.

## Résultats et images

La série de démonstration est choisie après observation des essais : **4/4 arrivées par solution sur les départs sélectionnés**. Elle n'est pas un taux sur tous les départs. La campagne neuronale complète donne 5/6 ; IA–PnP donne 4/4 avec son propre critère terminal. Les critères diffèrent : seuil visuel de 8 px pour le réseau, distance/lateral/observation récente pour la séquence. Les erreurs finales complètes sont conservées.

Voir `selection_demonstration.json`, les `solutions/*/donnees/nouvelle_campagne/episodes.json`, et `archives/`. Aucun essai échoué n'est supprimé. Les paramètres et poids de chaque chaîne restent associés.

Les captures brutes et diagnostics complets sont regroupés dans `archives/captures_gazebo_completes.zip`, avec leurs chemins de collecte.

Les photos sous `medias/` sont des captures des nouvelles exécutions Gazebo du 11 décembre 2026. La vidéo est un montage de ces captures espacées, avec les trajectoires correspondantes ; elle n'est pas une capture continue à fréquence native.

## Relancer dans Gazebo Classic / ROS 2 Humble

Ubuntu 22.04 avec ROS 2 Humble, Gazebo Classic et `ros-humble-gazebo-ros-pkgs`, Python NumPy/SciPy/OpenCV contrib. Le monde est inclus ; aucun téléchargement de modèle n'est nécessaire.

```bash
bash lancer_simulation.sh neuronal 4
bash lancer_simulation.sh distance 4
```

Ces commandes lancent le serveur Gazebo, exécutent les modèles et enregistrent les nouvelles traces dans un dossier daté. Elles utilisent des domaines ROS et ports Gazebo distincts. Elles n'ouvrent aucun port Arduino. Avec un affichage X11 compatible, ajouter un client `gzclient` sur le même `GAZEBO_MASTER_URI` est possible ; le rendu des caméras exige aussi un serveur X ou Xvfb même sans interface.

### Conteneur reproductible

```bash
docker build -t retour-station .
xhost +si:localuser:root
docker run --rm -it -e DISPLAY="$DISPLAY" -e LIBGL_ALWAYS_SOFTWARE=1 -v /tmp/.X11-unix:/tmp/.X11-unix -v "$PWD":/travail retour-station -lc 'bash lancer_simulation.sh neuronal 4'
```

Pour un serveur sans écran, installer `xvfb` dans le conteneur et lancer le script sous `xvfb-run`. Le fonctionnement dépend de la disponibilité du rendu OpenGL dans l'environnement.

## Entraînement

Les scripts `generer.py`, `entrainer.py` et les professeurs sont conservés dans la solution correspondante. Les données de toutes les étapes historiques ne sont pas distribuées ici : les poids retenus permettent directement l'inférence et la reproduction des parcours. Pour réentraîner, générer un jeu dans la même géométrie et conserver une validation par départ. Dépendances supplémentaires : `requirements_entrainement.txt`. Modifier la géométrie impose de régénérer les données et les poids ; le chargeur contrôle son empreinte.

## Provenance

Sources du projet ArUco_Docking et comparaison avec `ennaji1/ghaweslni`, commit `56f13ceaa85ad5ffa80360854ffdf04387ae9c4f`. Les simulations complètes historiques sont conservées dans le dossier de travail d'origine ; le bilan est fourni ici. Adaptations de diffusion : compatibilité détecteur OpenCV 4/5, chemins relatifs et sortie des rejouements séparée des archives. Aucune modification des poids. Licence héritée du projet : GPL-3.0, voir LICENSE.

## Chapitre et démonstration

- [Chapitre Retour station — PDF](chapitre/main.pdf)
- [Sources Overleaf](Retour_Station_Overleaf.zip)
- [Vidéo : captures Gazebo et trajectoires](medias/demonstrations_gazebo.mp4)

| Commande neuronale | IA + PnP |
|---|---|
| ![Approche neuronale](medias/N3_depart.jpg) | ![Approche IA PnP](medias/P1_depart.jpg) |
| ![Arrivée neuronale](medias/N3_arrivee.jpg) | ![Arrivée IA PnP](medias/P1_arrivee.jpg) |

Pour récupérer le dossier : `git clone https://github.com/ennaji1/retour.git`.


## Correspondance caméra réelle – Gazebo (26 photos)

Le dossier [Conformite_Camera_20261211](Conformite_Camera_20261211/README.md) explique la méthode complète avec deux schémas, les graphes des 104 coins et six comparaisons d’images. Résultat sur les 26 photos : **0,925 px RMS**, maximum **1,659 px**. Les poses sont estimées par PnP avec la même calibration que celle du rendu.

- [Lire l’étude PDF (7 pages)](Conformite_Camera_20261211/etude_camera.pdf)
- [Voir le déroulement de la méthode](Conformite_Camera_20261211/figures/01_deroulement_methode.png)
- [Voir les comparaisons d’images](Conformite_Camera_20261211/figures/07_comparaisons_images.jpg)

