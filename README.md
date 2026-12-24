# mBot2 — Cartographie de chambre (base cousin, correction angles 2026-12-24)

Cartographie autonome d'une chambre avec un **mBot2 / CyberPi** et un PC.
Cette version reprend la base des programmes du cousin
(`serveur_com_v5.py` côté PC, `POO_mbot_v10.py` côté robot) : même
protocole, mêmes classes, même scan — avec les bugs corrigés, un scan
environ 4 fois plus rapide, et un cerveau PC nettement plus solide.

| Fichier | Rôle |
|---|---|
| `serveur_pc.py` | À lancer sur le PC : carte, navigation, page web |
| `mbot_cyberpi.py` | À téléverser sur le CyberPi (mBlock / mPython) |
| `serveur_pc.txt`, `mbot_cyberpi.txt` | Copies identiques en `.txt` (téléchargement tablette) |
| `carte_chambre.json` | Carte sauvegardée automatiquement (JSON, pas de pickle) |

## Protocole (inchangé par rapport au cousin)

TCP **port 5001**, un message JSON par ligne :

```json
{"id": 12, "type": "consigne", "donnees": {"cons": "avance", "val": 30}, "ack": true}
```

Types : `affiche`, `capteurs` (`avant` = **141 mesures en cm**, servo
20°→160°, plus `scan_id`, `bas`, `arriere`, `ligne`, `gyro_deg`,
`drift_deg`, `accel`/`accel_disponible`),
`consigne` (`{"cons": "avance"/"tourne"/"stop", "val": cm ou degrés}`),
`result_act`, `ack` (`donnees = "OK"`).

Nouveauté compatible : `result_act` renvoie un dictionnaire de mesures
réelles (`id_consigne`, `ok`, `raison`, `distance_encodeurs_cm`,
`distance_gauche_cm`, `distance_droite_cm`,
`rotation_encodeurs_deg`, `angle_gyro_deg`, `distance_arriere_cm`,
`gyro_deg`, `drift_deg`, `duree_s`, `ligne`, `bas`, `arriere`,
`accel`). Le serveur accepte aussi l'ancien format du cousin
(`donnees` = juste l'id de la consigne).

Classes conservées des deux côtés : `Capteurs`, `Communication`,
`Mbot`, plus `Carte` côté PC.

## Mise en route

1. **Robot** : dans `mbot_cyberpi.py`, remplir les 3 lignes en haut
   (`NOM_WIFI`, `MOT_DE_PASSE_WIFI`, `IP_PC` = adresse du PC sur le
   réseau local). ⚠️ Ne jamais partager ce fichier une fois rempli.
   Téléverser sur le CyberPi.
2. **PC** : lancer le serveur (Python 3, aucune bibliothèque à installer) :

   ```
   python serveur_pc.py
   ```

   Options : `--case 1` pour des cases de 1 cm (défaut 2 cm),
   `--charger` pour reprendre `carte_chambre.json`,
   `--avance-max 30` pour des pas plus courts,
   `--http-port 8765` pour la page web.
3. Ouvrir la carte en temps réel : <http://localhost:8765>
   (cases libre / obstacle / inconnu en net, **aucun rayon dessiné**,
   pause, avance max, enregistrer, nouvelle carte).
4. Poser le robot au sol, dégagé devant, appuyer sur le **bouton B** :
   il se connecte, scanne, et le PC le guide tout seul.
   **Bouton A** = arrêt immédiat + redémarrage, à tout moment.

## Ce qui a été corrigé par rapport à la version d'origine

**Communication (les deux côtés)**
- Buffer de réception **persistant** : deux messages collés dans un seul
  `recv()` ne sont plus perdus, un message coupé en deux est réassemblé
  (c'était le bug qui faisait « disparaître » des messages).
- Un message utile reçu pendant l'attente d'un `ack` est mis en file,
  pas jeté. Retransmissions bornées, timeouts partout.
- Wi-Fi / PC injoignable : erreurs affichées sur l'écran du robot,
  réessais automatiques, **pas de crash ni d'extinction**. Si le robot
  se déconnecte, le PC garde la carte et attend sa reconnexion.

**Robot**
- Scan 20°→160° = **141 mesures**, mais sens alterné à chaque scan
  (20→160 puis 160→20, liste toujours renvoyée dans l'ordre 20…160) et
  stabilisation **0,025 s** par pas au lieu de 0,1 s :
  ~**3,5 s par scan au lieu de ~14 s**, sans retour à vide du servo.
- Servo : attente bornée (timeout), plus jamais de boucle infinie.
- Rotation gyro : tolérance **2°** (l'original exigeait 0° pile),
  vitesse bornée avec minimum, timeout.
- Avance : encodeurs EM1/EM2, gyro + estimation de **drift**,
  correction **mur latéral** (servo 30°), recalibration par la distance
  **arrière** (comme le cousin), vitesse bornée avec minimum anti-calage,
  **arrêt si obstacle devant** (< 14 cm), timeout, unités en cm partout.
- Bouton B départ, bouton A stop/restart, capteur de ligne lu et envoyé.

**PC**
- Pose **continue** (x, y en cm, cap en degrés), pas seulement cardinale.
- Cases **2 cm** par défaut (1 cm en option), occupation
  **probabiliste** (log-odds) affichée en net : obstacle / libre / inconnu.
- **Scan-matching** avant intégration : la pose est recalée sur les murs
  déjà connus (±6 cm, ±6°, seulement si le gain est réel), ce qui corrige
  une partie de la dérive au lieu de l'accumuler.
- Libre en cône fiable jusqu'à **150 cm** (poids décroissant avec la
  distance), obstacle jusqu'à **200 cm**. **Pics lointains isolés filtrés**,
  mais un **point proche isolé (pied de chaise) est conservé** et bloque
  la navigation (obstacles gonflés du rayon du robot).
- Murs droits : segments alignés sur l'orientation dominante, seulement
  là où des cases obstacle les soutiennent — rien n'est inventé ni prolongé.
- Navigation **frontier + Dijkstra/A\*** sur le libre connu uniquement
  (jamais de chemin « derrière un mur »), cible persistante anti-voltige,
  pénalité des endroits déjà visités, liste noire après avance écourtée,
  **avance franche 20–40 cm** pour minimiser les scans, jamais deux
  rotations sur place de suite.
- Sauvegarde **JSON** atomique à chaque cycle, page HTML temps réel
  avec réglages simples. Aucun pickle.

## Tests synthétiques (avant tout essai réel)

Pièce simulée 2,8 m × 2,6 m avec chaise, bruit de mesure, pics
parasites, dérive d'odométrie — ancien algorithme (approximation du
cousin) contre nouveau, mêmes poses :

| Mesure | Ancien | Nouveau |
|---|---|---|
| Couverture libre connue | 99,9 % | 99,5 % |
| Chaise reconnue obstacle (surface) | 10,9 % | 30,7 % |
| Fausses cases obstacle (1 cm vs 2 cm) | 84 | 66 |
| Temps de scan | ~14,1 s | ~3,5 s |
| Scans pour 6 m de trajet | ~60 (pas de 10 cm) | ~20 (pas ~30 cm) |

Exploration autonome complète en simulation (dérive incluse) :
**35 scans, 18 avances (36 cm en moyenne), 16 rotations, couverture
libre 98,2 %, arrêt autonome** quand il ne reste plus de frontière.
Scan-matching : erreur de pose 6,4 cm / 5° réduite à 4,1 cm / 1° en un scan.
Vérifiés aussi : `py_compile` des deux fichiers, protocole TCP complet
avec un robot simulé parlant l'ancien format (`result_act` = id) puis le
nouveau (dict), messages collés/coupés des deux côtés, page HTTP +
`/api/etat` + réglages, absence de pickle et de secret dans les fichiers.

## Limites honnêtes

- **Version corrigée non retestée sur le vrai robot** : la version
  précédente a été testée le 2026-12-23 (angles bloqués, carte en
  arcs) ; la correction ci-dessus est prouvée en simulation seulement.
  Signes gyro/moteurs repris du cousin, stabilisation servo 0,025 s à
  revalider (si mesures floues, `STAB_SCAN_S` à 0,04). Premier essai :
  petit espace dégagé, main près du bouton A.
- **Accéléromètre** : nom d'API exact non vérifié dans la doc publique
  consultée ; le robot sonde défensivement et rapporte
  `accel_disponible`. Si la page HTML affiche « non exposé », ce
  capteur n'est pas branché et le choc ne déclenchera pas d'évasion.
- La carte ne voit que les surfaces : l'intérieur d'une chaise reste
  « inconnu », mais il est entouré d'obstacles gonflés, donc évité.
- Au-delà de 150 cm le libre n'est plus garanti, au-delà de 200 cm les
  obstacles ne sont pas posés : les très grandes pièces demanderont
  plusieurs positions, ce que la navigation fait toute seule.
- La dérive est réduite (encodeurs + gyro + drift + scan-matching),
  pas supprimée : sur une longue exploration, la carte peut rester
  décalée de quelques centimètres par endroits.


## Correction du test réel du 2026-12-23 (angles, capteurs, journal)

Le test réel avait montré : oscillation parfaite `tourne +60 / -60`
répétée dans un angle, boucles `stop` + reconnexion, carte déformée
en arcs. Cause racine trouvée dans le code : quand l'avance devenait
impossible, le PC tournait de ±60° vers le côté libre **et inversait
l'angle si la consigne précédente était déjà un tourne**. Aucun état
d'évasion, aucun recul, aucune mémoire du côté choisi.

Correction, sans repartir de zéro (base cousin conservée) :

- **Machine d'états d'évasion d'angle bornée** : devant bloqué
  (< 30 cm), vide capteur bas, choc accéléromètre, oscillation de
  rotations ou 6 cycles sans progression → évasion. Recul d'abord si
  le capteur arrière le permet (marge 18 cm gardée), **un seul côté
  d'évasion choisi sur le dégagement latéral puis verrouillé**,
  rotation 75° puis 45° du même côté si besoin, avance franche de
  sortie dès 38 cm de dégagement, zone devant mise en liste noire
  temporaire. **Interdiction stricte d'alterner +60/-60.** Borne dure
  6 cycles d'évasion, ensuite **stop terminal expliqué** : jamais
  5 minutes dans un angle.
- **Stop terminal propre** : le PC consomme le résultat, ferme la
  session, le robot affiche « Terminé » et attend le **bouton B**.
  Plus de boucle reconnexion/stop.
- **Journal anti-confusion** console + page HTML : à chaque cycle,
  état navigation (exploration/évasion/stop), consigne commandée,
  capteurs, puis mesure réelle : distance encodeurs, angle gyro,
  rotation encodeurs différentielle, drift estimé, écarts
  commandé/gyro et gyro/encodeurs. On voit donc si le robot a tourné
  parce qu'on le lui a demandé, ou s'il a dérivé/patiné.
- **Carte** : scan intégré une seule fois (`scan_id`, doublon après
  reconnexion ignoré), libre fiable ramené à 120 cm, obstacle à
  180 cm, cône libre réduit, médiane locale au loin seulement,
  scan-matching borné ±5 cm / ±4° avec gain exigé plus strict,
  obstacle proche (pied de chaise) protégé 30 scans contre
  l'effacement par les rayons libres suivants.

### Rôle de chaque capteur (aucun décoratif)

| Capteur | Rôle réel |
|---|---|
| Ultrason avant servo 141 mesures | Carte, dégagement devant/latéral, choix du côté d'évasion |
| Ultrason arrière | Recul d'évasion sécurisé, recalibration distance du cousin, arrêt recul |
| Distance bas | Vide/bord : arrêt avance/recul, déclenche évasion |
| Quad RGB ligne | Repère sol journalisé à chaque transition, pas prudent 20 cm au cycle de transition |
| Gyroscope | Cap, rotation mesurée, maintien de cap en avance |
| Encodeurs EM1/EM2 | Distance, rotation différentielle, écart gyro/encodeurs = patinage |
| Accéléromètre | Choc → évasion, **si** l'API CyberPi l'expose ; sinon `accel_disponible=false` affiché honnêtement, aucune mesure inventée |
| Boutons A/B | A arrêt/restart immédiat, B départ et reprise après stop terminal |

### Procédure de test réel après correction

1. Petit espace dégagé, main près du bouton A, avance max 25 cm.
2. Mettre volontairement le robot face à un angle à ~20 cm : il doit
   reculer, tourner **une fois** du côté libre, puis avancer. Si la
   console montre `+60/-60` alternés, arrêter et signaler : ce n'est
   plus le comportement attendu.
3. Vérifier le journal : consigne `tourne 75` puis mesure gyro proche
   de 75 et rotation encodeurs ; un gros écart gyro/encodeurs =
   patinage, un écart commandé/gyro = rotation incomplète.
4. Laisser finir ou bloquer complètement l'évasion : stop terminal
   expliqué, robot en attente du bouton B, pas de reconnexions.
5. Seulement ensuite, chambre complète et pied de chaise au milieu.

### Tests synthétiques de la correction (2026-12-24)

Simulation déterministe, sortie 0 : ancienne règle reproduite
(+60/-60, 26 cycles sans sortie) ; nouvel angle arrière libre sorti
en 3 consignes (`avance -25`, `tourne +75`, `avance +30`) ; arrière
bloqué sorti en 3 consignes du même côté (`tourne +75`, `tourne +45`,
`avance +30`) ; évasion impossible arrêtée proprement en 3 consignes ;
scan doublon ignoré ; stop terminal 1 consigne sans boucle ; capteur
bas, choc accéléromètre et transition ligne déclenchent/journalisent ;
chambre synthétique 300×240 cm, 9 scans, 11 192 cases libres,
585 cases obstacle, pied de chaise conservé. `py_compile` serveur +
robot OK. **Non retesté sur le vrai mBot2 après correction.**

## Correction « Nouvelle carte » noire (2026-12-24)

Retour réel : carte affichée au démarrage, clic **Nouvelle carte** →
écran noir, puis robot qui tourne sans carte en live.

Causes prouvées en reproduction :

- Un seul scan ne dépassait les seuils d'affichage confirmé
  (libre < -0,3 / obstacle > 0,6) que près du robot : sur un mur à
  170 cm, **4 051 cases sur 4 654 restaient invisibles**, dont tout
  le mur (poids obstacle 0,45). La carte paraissait noire/vide alors
  que le scan était intégré.
- La page avalait toutes les erreurs en silence (`catch(e){}`) et ne
  dessinait même pas le robot quand aucune case confirmée n'existait :
  aucun diagnostic possible.
- Le reset ne levait pas la pause, ne sauvegardait pas la carte vide
  (l'ancienne pouvait revenir avec `--charger`), et ne distinguait
  ni session robot ni époque de carte : un `scan_id` reparti à 1
  après redémarrage pouvait être confondu avec un doublon, et un
  résultat de consigne d'avant le reset pouvait déplacer la pose de
  la nouvelle carte.

Correction :

- **Cases provisoires affichées dès le premier scan** : libre
  provisoire bleu clair, obstacle provisoire rouge clair. Les seuils
  confirmés restent ceux de la navigation, rien n'est inventé, on
  voit simplement ce que le premier scan sait déjà.
- Robot dessiné même sans aucune case, message visible
  « Nouvelle carte : en attente du premier scan », erreurs page/API
  affichées en rouge dans le panneau, diagnostic serveur en jaune.
- **Époque de carte** incrémentée à chaque Nouvelle carte +
  **session robot** envoyée par le CyberPi à chaque départ bouton B :
  premier scan toujours accepté après reset ou redémarrage, seule une
  retransmission exacte est ignorée. Ancien programme robot sans
  `session_id`/`scan_id` toujours accepté.
- Reset complet : carte, pose, cycle, cible, évasion, journal,
  compteurs, pause levée, capteurs périmés effacés, carte vide
  sauvegardée immédiatement, offset gyro resynchronisé au premier scan.

### Procédure exacte « Nouvelle carte »

1. Cliquer **Nouvelle carte** et confirmer.
2. **Replacer le robot au point de départ, cap dans la direction de
   départ** : le serveur repart de la pose (0, 0, cap de départ) et
   ne peut pas deviner où le robot physique se trouve. Sans ça, la
   nouvelle carte sera tournée/décalée, ce n'est pas un bug d'écran.
3. Appuyer sur le **bouton B** si le robot attend, sinon le scan
   suivant suffit : la carte doit apparaître immédiatement, d'abord
   en couleurs provisoires, puis confirmées au fil des scans.
4. Si l'écran reste noir, lire le panneau avant de tout redémarrer :
   - « en attente du premier scan » + scans reçus à 0 : le robot n'a
     pas encore envoyé de scan (bouton B, Wi-Fi, serveur PC lancé ?).
   - scans reçus > 0 mais intégrés à 0 : regarder le diagnostic jaune
     et les scans ignorés.
   - erreur rouge page/API : serveur PC arrêté ou page à recharger
     (Ctrl+F5) après mise à jour du serveur.
   - compteurs : **reçus** = messages scan arrivés au PC,
     **intégrés** = scans réellement ajoutés à la carte,
     **ignorés** = doublons exacts, **cases affichées** = confirmé +
     provisoire, **epoch** = numéro de la carte courante.
5. Redémarrage complet seulement si le diagnostic ne suffit pas :
   arrêter le serveur PC, relancer `python serveur_pc.py` **sans**
   `--charger` pour une carte vierge, recharger la page, robot au
   départ, bouton B.

Tests : `python3 test_nouvelle_carte.py` (sortie 0) reproduit le mur
à 170 cm invisible avant correction, le reset pendant pause, le
premier scan visible après reset, le redémarrage robot `scan_id=1`,
l'ancien format sans `scan_id`, l'évasion d'angle et le pied de
chaise en chambre synthétique. **Non retesté sur le vrai mBot2 après
cette correction.**
