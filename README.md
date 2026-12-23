# mBot2 — Cartographie de chambre (base cousin, corrigée et accélérée)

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
20°→160°, plus `bas`, `arriere`, `ligne`, `gyro_deg`, `drift_deg`),
`consigne` (`{"cons": "avance"/"tourne"/"stop", "val": cm ou degrés}`),
`result_act`, `ack` (`donnees = "OK"`).

Nouveauté compatible : `result_act` renvoie un dictionnaire de mesures
réelles (`id_consigne`, `ok`, `raison`, `distance_encodeurs_cm`,
`distance_arriere_cm`, `angle_tourne_deg`, `gyro_deg`, `drift_deg`,
`duree_s`, `ligne`). Le serveur accepte aussi l'ancien format du cousin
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

- **Non testé sur le vrai robot** : signes du gyro et des moteurs repris
  du cousin, stabilisation servo 0,025 s à valider (si les mesures
  deviennent floues, passer `STAB_SCAN_S` à 0,04 dans `mbot_cyberpi.py`).
  Premier essai : petit espace dégagé, main près du bouton A.
- La carte ne voit que les surfaces : l'intérieur d'une chaise reste
  « inconnu », mais il est entouré d'obstacles gonflés, donc évité.
- Au-delà de 150 cm le libre n'est plus garanti, au-delà de 200 cm les
  obstacles ne sont pas posés : les très grandes pièces demanderont
  plusieurs positions, ce que la navigation fait toute seule.
- La dérive est réduite (encodeurs + gyro + drift + scan-matching),
  pas supprimée : sur une longue exploration, la carte peut rester
  décalée de quelques centimètres par endroits.
