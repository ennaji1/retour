# Retour à la station — nouveau montage caméra

La chaîne retenue a réussi **30 essais Gazebo consécutifs** le 12 décembre 2026. Les départs, les images et les critères sont vérifiés dans [le contrôle indépendant](../../chapitre/donnees/verification_30.json).

Le modèle utilise quatre coins rectifiés et dix couples de vitesses des roues. Il associe le réseau `manoeuvres_base_v2` à une supervision géométrique depuis ces observations. **Aucune symétrisation** n'est utilisée. Le résiduel appris a été évalué et écarté. La base seule réussit 187/200 départs numériques ; la chaîne complète 200/200 numériques et 30/30 dans Gazebo.

- [Chapitre PDF](../../chapitre/main.pdf) : calibration, dérivation de H, PnP, correspondance réelle–Gazebo, nouveau modèle, résultats et historique matériel.
- [Source du chapitre](../../chapitre/chapitre_retour_station.tex), avec le préambule du chapitre précédent.
- [Sélection et empreintes](selection.json).
- [Géométrie](config/geometrie.json) : entraxe 51,5 cm, rayon 10 cm, caméra centrée à 17 cm devant l'essieu et 31 cm du sol, roue folle arrière.
- [Les 30 essais et leurs images](../../archives/resultats_30_Gazebo_20261212.zip).
- [Inventaire du terrain](terrain/inventaire_terrain.csv) et [tableau à compléter pour les prochains essais réels](terrain/essais_docking/a_completer.csv).

## Reproduire les essais

Le conteneur `ewslni_gpu` doit fournir Gazebo Classic, ROS 2 Humble, Python 3.10, NumPy et SciPy. La version de vision est isolée dans le conteneur :

```bash
bash installer_vision_gazebo.sh
bash lancer_gazebo.sh --episodes 30 --seed 121234
```

Chaque exécution crée un nouveau dossier dans `donnees/`. Le domaine ROS 97 et le serveur Gazebo 11497 sont propres à cette simulation. Le lanceur vérifie les empreintes de la sélection avant de démarrer.

Le dossier contient le monde déjà construit et son maillage. `construire_monde.py` permet de reconstruire ce même monde avec les mesures archivées. Les anciens poids et les essais de développement sont conservés séparément.

## Organisation

`src/` contient la projection, l'inférence, le professeur et la détection. `generer.py` produit des démonstrations numériques avec la géométrie calibrée ; `entrainer_manoeuvres.py` entraîne le réseau et le résiduel candidat. Les mesures de validation viennent des images réellement rendues et des joints de Gazebo. `selection.json` donne l'état final ; les configurations d'entraînement gardent leur statut au moment de leur export.

Le chapitre se concentre sur ce nouveau modèle. Les essais réels décrits dans son historique précèdent ce réentraînement ; la rubrique des nouveaux essais matériels est réservée à leurs futurs relevés.

## Robot réel

Le portage et son firmware sont décrits dans [reel/README.md](reel/README.md). `bash installer_reel.sh`, puis `bash lancer_reel.sh --duree 120` pour l’aperçu. Pour le jour du test : `bash lancer_reel.sh --execute --vitesse 0.15 --duree 120`. R démarre ; Espace suspend ; Q quitte.
