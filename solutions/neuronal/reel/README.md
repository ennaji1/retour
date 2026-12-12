# Modèle retenu sur le robot réel

Même fichier de poids et même `HybridPolicy` que la campagne Gazebo des 30 essais. Le code de simulation n'est pas modifié. Ce portage a été vérifié par compilation Mega et tests logiciels ; les nouveaux essais matériels restent à enregistrer.

## Installation sur le PC Linux

Depuis `solutions/neuronal` dans le dépôt publié (ou depuis le dossier local `Retour_Station_Nouvel_Apprentissage_20261211`) :

```bash
bash installer_reel.sh
```

Le PC doit autoriser l'accès utilisateur au port série (`dialout`) et à la caméra (`video`). Les dépendances système usuelles sont `python3-venv`, `libgl1`, `libglib2.0-0` et `fonts-dejavu-core`.

## Programme Arduino Mega 2560

Téléverser `reel/arduino_retour/arduino_retour.ino`, puis fermer le moniteur série. Aucune bibliothèque Arduino supplémentaire. `PROFIL_DEPOT=0` est le brochage confirmé :

| Élément | Gauche | Droite |
|---|---:|---:|
| DIR | 2 | 4 |
| PWM | 3 | 5 |
| Encodeur A | 19 | 20 |
| Encodeur B | 18 | 21 |

Pas de MPU/I²C. Entraxe 0,515 m ; rayon 0,10 m. Les constantes de résolution sont `64 × 131 = 8384` comptes par tour, reprises du programme fourni. `ENCODER_G`, `ENCODER_D`, `MOTOR_G`, `MOTOR_D` permettent d'ajuster les conventions de câblage. Le sens moteur droit est inversé comme dans le code d'origine ; les comptes sont signés, sans valeur absolue.

Le programme conserve les gains PID et feedforward du `arduino.ino` fourni : Kp=4, Ki=20, Kd=0,02, Kf=2, correction angulaire Kp=0,8/Ki=1,5, zone PWM 20 et démarrage 45. Il utilise le temps réellement écoulé, et non `1000/128` arrondi en millisecondes. Il s'agit du programme dédié au docking/moteurs ; il ne reprend pas les fonctions batterie, relais ou IMU du fichier d'origine.

## Aperçu

```bash
bash lancer_reel.sh --duree 120
```

La Logitech et l'Arduino sont recherchés via leurs identifiants USB. Ports explicites si nécessaire : `--camera /dev/video2 --port /dev/ttyACM0`. Cet aperçu lit les encodeurs et affiche les prédictions, sans armer les moteurs.

## Essai réel, le jour du test

```bash
bash lancer_reel.sh --execute --vitesse 0.15 --duree 120
```

R démarre depuis l'image courante ; Espace suspend ; Q quitte. Le sens positif de ω est vers la gauche. `--omega-sign -1` change simultanément le signe envoyé et celui du retour angulaire si la convention câblée l'exige ; ce n'est pas une correction de trajectoire.

## Retour des encodeurs

Le message `ENC:sequence,dt_ms,delta_gauche,delta_droite` est émis environ toutes les 100 ms. Avec N comptes/tour et r le rayon :

```
vG = deltaG × 2πr / (NG × dt)
vD = deltaD × 2πr / (ND × dt)
v = (vG + vD)/2
omega = (vD − vG)/entraxe
```

Chaque séquence est consommée une seule fois. Les dix derniers couples mesurés, chronologiques, sont transmis au modèle. Les consignes ne les remplacent pas. Gazebo fournit le même type d'entrée à partir de ses articulations ; la simulation ne lit pas le port Arduino.

La liaison conserve le protocole `M<v>:<omega>` à 57600 bauds et entretient les consignes à 20 Hz. Le firmware demande ARM et s'arrête sans consigne pendant 500 ms. Le PC arrête la commande en cas de mesure/image périmée. La géométrie et le brochage annoncés par l'Arduino sont contrôlés avant l'armement.

Les essais s'enregistrent dans `donnees/reel/` : configuration et empreintes, trames USB, images, coins, erreurs, sortie brute du réseau, commande envoyée, retours des roues et historique effectivement fourni au modèle.
