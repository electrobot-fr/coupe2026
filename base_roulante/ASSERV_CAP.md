# Asservissement en cap — base roulante

Notes de travail sur l'asservissement en cap de la base roulante avec le BNO055 :
état actuel, réglages, procédure de test, et pistes d'amélioration.

## État actuel

### Capteur

- **BNO055 en UART** sur le connecteur `J1` de `carte_moteurs` (prévu pour l'OLED).
- Le sens TX/RX est détecté au démarrage : la base essaie RX=GPIO18 / TX=GPIO21, puis inverse si le BNO ne répond pas.
- Côté BNO055 : **PS1 à 3V3, PS0 à GND** (mode UART).
- **Mode IMU** (`0x08`) : gyro + accéléromètre, sans magnétomètre. Le cap 0 correspond à l'orientation du robot au démarrage de la base.

| `J1` | Signal carte | BNO055 |
|---|---|---|
| 1 (pastille carrée) | GND | GND |
| 2 | 3V3 | VIN |
| 3 | GPIO18 | SCL |
| 4 | GPIO21 | SDA |

### Consigne

- Le joystick de rotation (A0) est envoyé directement dans `message.rotation`, centré sur 0. La base le convertit en vitesse de rotation demandée, jusqu'à 90°/s, avec une zone morte de ±50.
- Les boutons de la télécommande envoient les caps absolus dans `message.z`; la base suit ces caps puis les maintient.
- Le format du paquet est partagé entre la télécommande, la base roulante et la carte actionneurs.

### Asservissement (`base_roulante/src/main.cpp`)

- Boucle à 50 Hz (`CTRL_PERIOD` = 20 ms) avec une boucle PI sur la vitesse de lacet mesurée par le gyroscope Z du BNO055. Le signe du gyro est calé sur les variations du cap Euler.
- `message.rotation` commande directement la vitesse de rotation. Au relâchement, la base capture son cap actuel et le maintient pour freiner sans dérive.
- Les changements de `message.z` supérieurs à 30° correspondent aux commandes de cap par bouton et sont suivis comme des consignes absolues.
- Le maintien du cap et les consignes absolues convertissent l'erreur d'angle en vitesse demandée. X/Y restent pilotés directement par le joystick, dans le repère du robot.
- La lecture UART du BNO est non bloquante. Si la dernière mesure a plus de 80 ms, la correction de rotation est désactivée.
- Le watchdog (200 ms sans paquet) arrête les moteurs et suspend l'asservissement.

| Constante | Valeur | Rôle |
|---|---|---|
| `KR` / `KI` | 80 / 35 | gains proportionnel et intégral de l'erreur de vitesse (steps/s par °/s) |
| `KP_DEG` | 3 | conversion d'erreur d'angle en vitesse demandée (°/s par degré) |
| `MAX_RATE_DPS` | 90°/s | vitesse de rotation maximale demandée |
| `ANGLE_DEADBAND` | 1° | zone morte de l'erreur d'angle |
| `ROT_SIGN` | -1 | sens de la correction |

### Télémétrie Wi-Fi

- La base envoie toutes les 50 ms une trame ESP-NOW (Wi-Fi, canal 1) contenant les mesures BNO055 disponibles, l'état de calibration, les compteurs d'erreur et les valeurs de l'asservissement.
- `emetteur` reçoit cette trame et affiche les mesures principales sur son port série à 10 Hz ; les autres axes, le quaternion et les mesures complémentaires sont affichés à 2 Hz. Le transfert prioritaire des commandes vers le robot est traité avant l'affichage de la télémétrie.
- Les impressions de diagnostic série de la base sont désactivées par défaut pour ne pas retarder la boucle de commande. Pour les activer temporairement, décommenter `DEBUG_SERIAL` dans `base_roulante/src/main.cpp`.

### Retours visuels

- **LED intégrée (GPIO2)** :
  - elle change d'état à chaque mesure valide du BNO ;
  - elle reste éteinte si le watchdog de la télécommande est déclenché.
- **Télémétrie** : consulter le port série USB de `emetteur` pour suivre les mesures reçues par ESP-NOW.
- `DEBUG_SERIAL` sur la base est désactivé par défaut ; l'activer seulement pour un diagnostic ponctuel, car les écritures série sont bloquantes.

### Problèmes constatés

- **Retour mou** : environ 2 s entre le relâchement du joystick et l'arrêt du mouvement.
- **Saccades** pendant la rotation.
- Essai abandonné : un D calculé sur la mesure, avec une zone morte progressive. Retiré parce qu'il n'apportait pas d'amélioration nette (« bof pas ouf »).

## Procédure de test

### Enregistrer un log

Depuis `base_roulante`, avec `DEBUG_SERIAL` activé :

```bash
PYTHONUNBUFFERED=1 pio device monitor -b 115200 --raw | tee asserv.log
```

- `PYTHONUNBUFFERED=1` est **indispensable**. Sans lui, la sortie de pio reste en mémoire et le log est vide après Ctrl+C.
- Appuie sur EN/RST après avoir lancé la commande, pour avoir l'init dans le log.
- Ne pas commiter `asserv.log`.

### Séquence de mouvements

Robot au sol, télécommande allumée, environ 40 s :

1. **Repos 3 s** sans toucher à rien. Ça donne une référence pour le bruit et les vibrations.
2. **Coup bref à droite** : joystick Z à fond environ 0,5 s, relâche, puis attends 3 s.
3. **Coup bref à gauche**, pareil, puis attends 3 s.
4. **Maintien à fond à droite pendant 3 s**, relâche, puis attends 4 s.
5. **Maintien à fond à gauche pendant 3 s**, relâche, puis attends 4 s.
6. **Joystick à moitié à droite pendant 3 s**, relâche, puis attends 4 s.
7. **Perturbation** : tourne le robot à la main d'environ 45°, lâche-le, puis attends 4 s.
8. **Ctrl+C**

Note à quelle étape apparaît chaque saccade ou dépassement.

### Lire les courbes

- **`reponse` bloquée à ±3000 pendant un mouvement** : le robot ne peut pas tourner plus vite. Baisse `MAX_RATE_DPS` dans la base.
- **`reponse` loin du max mais `mesure` en retard** : monte `KP`, ou ajoute l'anticipation (fix B).
- **`reponse` qui fait des marches toutes les 50 ms** : ce sont les paliers de consigne. Fixes A, C et D.
- **Le robot dépasse la consigne ou oscille** : augmente `KD`, ou baisse `KP`.
- **Vibrations à l'arrêt** : `KP` est trop haut pour la mécanique.

## Réduction du retard et des à-coups

La télécommande envoie directement la valeur du joystick de rotation; la base la convertit en vitesse demandée sans reconstruire cette vitesse depuis des angles entiers. La vitesse mesurée par le gyroscope est suivie par une boucle PI. Au relâchement, le cap courant devient la consigne de maintien. L'intégrateur est réinitialisé à la perte de liaison. La lecture UART du BNO est non bloquante.

Pour régler le comportement sur le robot, comparer les champs `vitesse` (vitesse demandée), `yaw` (vitesse mesurée) et `rot` (commande moteurs) dans la télémétrie. Si `vitesse` réagit sans retard mais que `yaw` suit lentement, ajuster les gains `KR` et `KI` par petits pas. Vérifier également que `rot` ne reste pas saturé à `MAX_ROT`.

## Améliorations du comportement et du pilotage

- **Pilotage dans le repère du terrain** : on fait tourner (X, Y) du joystick du cap mesuré. « Avant » reste alors toujours le même côté du terrain, quelle que soit l'orientation du robot.
- **Recalage au premier paquet** : aujourd'hui, si la base ou la télécommande redémarre seule, le robot pivote brutalement vers l'ancien 0. La base peut aligner la consigne sur son cap actuel quand la liaison revient.
- **Bouton « zéro cap »** sur la télécommande : il remet la consigne et le cap à 0, par exemple pour se caler contre une bordure. Il faut un champ dans le `STRUCT`, ou une case libre de `compteur[]`.
- **Limiter l'avance de la consigne** côté base : au-delà de 180° d'avance sur le robot, celui-ci repart dans l'autre sens. Plafonner la vitesse de la consigne suivie évite ce cas.

## Choix de l'organe de commande du cap

La question à se poser : est-ce que le pilote commande une **vitesse de rotation** ou une **orientation** ?

| Organe | Ce qu'il commande | + | − |
|---|---|---|---|
| **Joystick** (actuel) | Une vitesse de rotation, que la télécommande intègre | Intuitif pour « tourner un peu », déjà câblé | La consigne court pendant qu'on le tient et prend de l'avance sur le robot ; difficile de viser un angle précis ; légère dérive si le centre bouge |
| **Potentiomètre** | Un angle absolu | Simple : une position du bouton = un cap | Course limitée à environ 270°, donc pas de tour complet ; ou 270° étirés sur 360°, et ce n'est plus du 1:1 |
| **Codeur rotatif à crans** (type KY-040) | Des pas d'angle (ex. 1 cran = 15°) | Tours infinis, précis, reproductible, aucune dérive ; le bouton-poussoir intégré peut servir de zéro cap | Ne dit pas où il « pointe » ; il faut compter les crans |
| **Bouton magnétique absolu** (AS5600 + aimant) | Un angle absolu sur 360° | Vrai 1:1 : le robot regarde là où pointe le bouton, tours infinis | Un aimant à fixer sur l'axe ; I²C |

### Recommandation : le codeur rotatif à crans

- Il permet de se mettre à 0°, 90° ou 180° vite et juste.
- Il n'y a plus de consigne qui prend de l'avance.
- Le zéro cap est gratuit, grâce au bouton-poussoir intégré.
- Il coûte environ 1 €.

**Broches libres sur la télécommande (Uno)** :
- **A1** : déclarée en entrée mais jamais lue ;
- **A4 et A5** : libres, et ce sont aussi les broches I²C pour un AS5600 ;
- D2 et D3 (les entrées d'interruption) sont prises par l'afficheur TM1637. On lit donc le codeur en scrutation ou par interruption sur changement de broche.

### Variantes en gardant le joystick

- **Joystick + boutons ±90°** : le joystick pour l'ajustement fin, deux boutons pour les quarts de tour.
- **Joystick en position** : la direction du joystick donne le cap, comme dans un jeu vidéo à deux sticks. Il faut un joystick 2 axes dédié et un seuil.

**Changer d'organe ne règle pas tout côté base.** Avec des crans, la consigne fait des sauts nets. Il faut quand même les fixes A et C, sinon chaque cran donne un à-coup.

## Robustesse du BNO055

- **Lectures UART bloquantes** : jusqu'à 100 ms par échec, ce qui fige toute la boucle, moteurs compris. On peut réduire le délai d'attente (une trame dure environ 1 ms), réessayer une fois, puis réinitialiser le BNO après N échecs.
- **Vérifier le calibrage** (registre 0x35, `CALIB_STAT`) : le gyro doit être calibré, robot immobile au démarrage. On peut afficher l'état sur la LED pendant l'init.
- **Dérive du mode IMU** (sans magnétomètre) : quelques degrés par minute, acceptable pour un match.

## Multithread (FreeRTOS) ?

**Pas pour l'instant.** Le mou et les saccades viennent de la loi de commande, pas d'un manque de temps de calcul.

### Ce qui tourne déjà en parallèle

- **La génération des pas moteurs** : FastAccelStepper la confie au matériel de l'ESP32 et à sa propre tâche. Même si `loop()` ralentit, les pas restent réguliers.
- **`loop()`** : un paquet SerialTransfer à décoder, une lecture du BNO d'environ 1 ms toutes les 20 ms, quelques calculs. Le processeur (240 MHz, 2 cœurs) est occupé à moins de 10 %.

### Ce que ça apporterait

| Gain | Ça compte ici ? |
|---|---|
| **Une période d'asservissement exacte** (`vTaskDelayUntil`) | Peu. La boucle n'est pas bloquante, la variation est d'environ 1 ms. À vérifier avec `>t:` dans le log. |
| **Le BNO ne bloque plus la réception des paquets** | Oui : les lectures sont non bloquantes ; seule l'initialisation/réinitialisation du capteur attend une réponse. |
| **Lire le BNO à 100 Hz**, indépendamment de l'asservissement | Faible gain. |

### Ce que ça coûterait

- **Des variables partagées entre tâches** (cap, gyro, consigne) : il faut un mutex ou une section critique. Sinon, on lit des valeurs à moitié écrites, et ces bugs sont intermittents.
- **FastAccelStepper ne doit être appelé que depuis une seule tâche.**
- **`Serial1` réservé à une seule tâche.**
- **Un débogage plus dur** pendant le réglage de l'asservissement.

La lecture BNO non bloquante est déjà en place : la boucle envoie une requête UART, puis traite les octets reçus sans attente active. Une réponse manquante est comptée comme une erreur, sans bloquer la réception des commandes.

### Ordre de travail

1. **A + B + C** : ça règle le comportement.
2. **La lecture BNO non bloquante** : ça règle la robustesse.
3. **Le multithread** : seulement si `>t:` montre une période irrégulière, ou si on ajoute des traitements lourds sur la base (odométrie, écran…).

## Système global

- **`STRUCT` partagé** : il est copié dans chaque projet. `ecureuil/src/main.cpp:162` lit encore `message.z` comme un joystick brut (0–1023), donc il est déjà incohérent avec la consigne d'angle. Un en-tête commun (`lib/` partagé via `lib_extra_dirs`) plus un octet de version dans le paquet éviteraient ces décalages.
- **Latence** télécommande → émetteur → ESP-NOW → récepteur → base : à mesurer au moins une fois. Le watchdog de 200 ms ne laisse passer que 4 paquets perdus à 50 ms.
- **Carte moteurs, révision B** (voir `carte_moteurs/REVUE_REV_A.md`) :
  - **tirage de `EN` vers `VIO`** pour que les drivers soient désactivés par défaut. C'est un point de sécurité : aujourd'hui, le robot peut démarrer tout seul à la mise sous tension ;
  - `OLED_SCL` sur GPIO22 au lieu de GPIO18 ;
  - un vrai connecteur dédié à l'IMU au lieu de celui de l'OLED.
- **Hygiène** :
  - couper `DEBUG_SERIAL` avant le match ;
  - ajouter `.vscode/` et `*.log` au `.gitignore` ;
  - supprimer l'une des deux installations de PlatformIO (6.1.18 et 6.2.0).
