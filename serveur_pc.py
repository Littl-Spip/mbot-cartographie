#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
Serveur PC - cartographie de chambre mBot2 / CyberPi (base cousin).

Protocole conserve : TCP port 5001, un message JSON par ligne
    {"id": int, "type": str, "donnees": ..., "ack": bool}
Types : "affiche", "capteurs" {avant: 141 mesures cm, bas, arriere,...},
        "consigne" {"cons": "avance"/"tourne"/"stop", "val": cm ou deg},
        "result_act" (dict de mesures reelles, ancien format id accepte),
        "ack" (donnees = "OK").

Classes du cousin conservees : Carte, Communication, Capteurs, Mbot.
Ameliorations :
- buffer de reception persistant (messages colles / coupes geres),
  timeouts et reconnexion du robot sans perdre la carte ;
- pose continue (x, y en cm, cap en degres), pas seulement cardinale ;
- cases de 2 cm par defaut (1 cm possible : --case 1) ;
- occupation probabiliste (log-odds) affichee en net :
  obstacle / libre / inconnu, aucun rayon dessine ;
- scan-matching avant integration : la pose est recalee sur les murs
  deja connus, ce qui corrige une partie de la derive ;
- libre en cone fiable jusqu'a 150 cm (poids decroissant),
  obstacle jusqu'a 200 cm, pics lointains isoles filtres, mais un
  point proche isole (pied de chaise) est conserve et bloque la
  navigation ;
- murs droits : segments alignes sur l'orientation dominante,
  seulement la ou des cases obstacle les soutiennent (rien d'invente) ;
- navigation frontier + A*, avance franche 20 a 40 cm pour minimiser
  les scans ;
- correction du test reel du 2026-12-23 : machine d'etats d'evasion
  d'angle bornee (recul capteur arriere, UN cote verrouille, avance de
  sortie, liste noire, watchdog), interdiction d'alterner +60/-60,
  stop terminal propre sans boucle reconnexion/stop, journal
  commande/mesure gyro/encodeurs/drift, fusion legere de tous les
  capteurs recus (avant, arriere, bas, ligne, gyro, encodeurs,
  accelerometre si le robot l'expose), deduplication des scans ;
- page HTML temps reel (carte nette, journal, reglages simples),
  sauvegarde JSON (aucun pickle) ;
- correction Nouvelle carte 2026-12-24 : epoch de carte + session
  robot, premier scan visible immediatement en cases provisoires,
  robot dessine meme sans case, erreurs page/API visibles, reset
  complet (pause comprise) sauvegarde vide immediatement.
"""
import argparse
import heapq
import json
import math
import os
import socket
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

PORT_ROBOT = 5001
PORT_HTTP = 8765
FICHIER_CARTE = os.path.join(os.path.dirname(os.path.abspath(__file__)),
                             "carte_chambre.json")
SERVO_MIN, SERVO_MAX = 20, 160
DIST_LIBRE_FIABLE_CM = 120.0  # au-dela, l'ultrason ne prouve pas le libre
DIST_OBSTACLE_MAX_CM = 180.0
DECALAGE_CAPTEUR_CM = 7.0     # centre robot -> capteur avant
RAYON_ROBOT_CM = 9.0          # gonflage des obstacles pour naviguer
# Evasion d'angle / watchdog (cycles = scans + consignes).
DEGAGEMENT_BLOQUE_CM = 30.0   # devant plus pres : avance impossible
DEGAGEMENT_SORTIE_CM = 38.0   # devant assez libre pour sortir
RECUL_MAX_CM = 25.0
MARGE_ARRIERE_CM = 18.0       # ne jamais reculer jusqu'au mur arriere
EVASION_CYCLES_MAX = 6        # borne dure : jamais 5 minutes en angle
SANS_PROGRESSION_MAX = 6      # cycles sans deplacement avant strategie
# Seuils d'affichage : confirme = navigation, provisoire = premier scan
# visible immediatement sans changer les decisions de navigation.
SEUIL_OBSTACLE = 0.6
SEUIL_LIBRE = -0.3
SEUIL_OBSTACLE_PROVISOIRE = 0.2
SEUIL_LIBRE_PROVISOIRE = -0.1


def normaliser_angle(angle):
    while angle > 180:
        angle -= 360
    while angle <= -180:
        angle += 360
    return angle


class ErreurCommunication(Exception):
    pass


# ======================================================================
class Carte(object):
    """Grille d'occupation probabiliste + pose continue du robot.

    Coordonnees en cm, cap theta en degres mathematiques
    (0 = +x, 90 = +y = droit devant au depart, sens trigo).
    Le servo a 90 degres vise droit devant ; le rayon d'un servo s
    part donc dans la direction theta + s - 90.
    """

    def __init__(self, taille_case=2.0):
        self.taille_case = float(taille_case)
        self.x = 0.0
        self.y = 0.0
        self.theta = 90.0
        self.logodds = {}          # (i, j) -> float, >0 obstacle
        self.historique = [(0.0, 0.0, 90.0)]
        self.nb_scans = 0
        self.derniere_correction = (0.0, 0.0, 0.0)
        # Obstacles proches (pied de chaise) proteges temporairement
        # contre l'effacement par les rayons libres des scans suivants.
        self.obstacles_proches = {}  # (i,j) -> scan d'expiration

    # -- grille ---------------------------------------------------------
    def cellule(self, x, y):
        return (int(math.floor(x / self.taille_case)),
                int(math.floor(y / self.taille_case)))

    def centre(self, i, j):
        t = self.taille_case
        return ((i + 0.5) * t, (j + 0.5) * t)

    def etat(self, i, j):
        v = self.logodds.get((i, j))
        if v is None:
            return "inconnu"
        if v > SEUIL_OBSTACLE:
            return "obstacle"
        if v < SEUIL_LIBRE:
            return "libre"
        return "inconnu"

    def _ajouter(self, i, j, delta):
        v = self.logodds.get((i, j), 0.0) + delta
        self.logodds[(i, j)] = max(-4.0, min(4.0, v))

    def pos_capteur(self, x=None, y=None, theta=None):
        x = self.x if x is None else x
        y = self.y if y is None else y
        theta = self.theta if theta is None else theta
        r = math.radians(theta)
        return (x + DECALAGE_CAPTEUR_CM * math.cos(r),
                y + DECALAGE_CAPTEUR_CM * math.sin(r))

    # -- filtrage des mesures -------------------------------------------
    @staticmethod
    def filtrer_mesures(mesures):
        """Filtre les pics lointains isoles, garde le proche isole.

        Un pied de chaise proche (< 80 cm) vu par 1-2 angles reste :
        il doit bloquer la navigation. Un pic lointain (> 80 cm) qui
        saute de plus de 30 cm par rapport a ses voisins des deux
        cotes est presque toujours un echo parasite : on l'invalide.
        """
        n = len(mesures)
        out = []
        for k in range(n):
            d = mesures[k]
            if d is None or d <= 2 or d > 400:
                out.append(-1.0)
                continue
            if d > 80:
                voisins = []
                for kk in (k - 2, k - 1, k + 1, k + 2):
                    if 0 <= kk < n and mesures[kk] and mesures[kk] > 2:
                        voisins.append(mesures[kk])
                proches = [v for v in voisins if abs(v - d) <= 25]
                if voisins and not proches:
                    out.append(-1.0)   # pic lointain isole
                    continue
                # Mediane locale seulement au loin : elle casse les arcs
                # dus au bruit sans effacer un pied de chaise proche,
                # volontairement conserve tel quel ci-dessous.
                fenetre = sorted(v for v in (mesures[k - 1] if k else d,
                                             d,
                                             mesures[k + 1]
                                             if k + 1 < n else d)
                                 if v and v > 2)
                if len(fenetre) == 3:
                    d = fenetre[1]
            out.append(float(d))
        return out

    def _extremites(self, mesures, x, y, theta):
        """Points obstacle (<=200 cm) d'un scan, pour une pose donnee."""
        cx, cy = self.pos_capteur(x, y, theta)
        pts = []
        for k, d in enumerate(mesures):
            if d <= 2 or d > DIST_OBSTACLE_MAX_CM:
                continue
            ang = math.radians(theta + (SERVO_MIN + k) - 90)
            pts.append((cx + d * math.cos(ang), cy + d * math.sin(ang)))
        return pts

    # -- scan-matching ----------------------------------------------------
    def scan_matching(self, mesures):
        """Recale la pose sur les obstacles connus avant integration.

        Recherche bornee (+/-5 cm, +/-4 degres) maximisant le nombre
        d'extremites de rayons tombant sur / pres d'une case obstacle
        connue, avec penalite sur l'ampleur de la correction. N'applique
        rien si la carte est trop pauvre ou si le gain est faible :
        mieux vaut garder l'odometrie qu'inventer un recalage.
        Renvoie (dx, dy, dtheta) applique.
        """
        obstacles = [c for c, v in self.logodds.items() if v > 0.6]
        if len(obstacles) < 30:
            self.derniere_correction = (0.0, 0.0, 0.0)
            return self.derniere_correction
        pts_ref = self._extremites(mesures, self.x, self.y, self.theta)
        if len(pts_ref) < 15:
            self.derniere_correction = (0.0, 0.0, 0.0)
            return self.derniere_correction
        ens = set(obstacles)

        def score(dx, dy, dt):
            s = 0.0
            for (px, py) in self._extremites(
                    mesures, self.x + dx, self.y + dy, self.theta + dt):
                i, j = self.cellule(px, py)
                if (i, j) in ens:
                    s += 3.0
                elif any((i + a, j + b) in ens
                         for a in (-1, 0, 1) for b in (-1, 0, 1)):
                    s += 1.0
            return s - 0.15 * (abs(dx) + abs(dy)) - 0.4 * abs(dt)

        base = score(0.0, 0.0, 0.0)
        meilleur = (base, 0.0, 0.0, 0.0)
        pas = max(1.0, self.taille_case)
        for dx in (-5, -3, -1, 0, 1, 3, 5):
            for dy in (-5, -3, -1, 0, 1, 3, 5):
                for dt in (-4, -2, 0, 2, 4):
                    s = score(float(dx), float(dy), float(dt))
                    if s > meilleur[0]:
                        meilleur = (s, float(dx), float(dy), float(dt))
        # Raffinement fin autour du meilleur candidat grossier.
        _, bx, by, bt = meilleur
        for dx in (bx - pas / 2, bx, bx + pas / 2):
            for dy in (by - pas / 2, by, by + pas / 2):
                for dt in (bt - 1, bt, bt + 1):
                    if abs(dx) > 5 or abs(dy) > 5 or abs(dt) > 4:
                        continue
                    s = score(dx, dy, float(dt))
                    if s > meilleur[0]:
                        meilleur = (s, dx, dy, float(dt))
        # Gain exige, et recouvrement reel avec la carte connue :
        # sans assez d'extremites deja sur des obstacles connus, le
        # "meilleur" decalage serait du hasard (nouvelle zone).
        if base < 0.6 * len(pts_ref) or meilleur[0] < base * 1.12 + 6:
            self.derniere_correction = (0.0, 0.0, 0.0)
            return self.derniere_correction
        _, dx, dy, dt = meilleur
        self.x += dx
        self.y += dy
        self.theta = normaliser_angle(self.theta + dt)
        self.derniere_correction = (round(dx, 1), round(dy, 1), round(dt, 1))
        return self.derniere_correction

    # -- integration ------------------------------------------------------
    def integrer_scan(self, mesures_brutes):
        """Integre un scan de 141 mesures (cm) a la pose courante."""
        mesures = self.filtrer_mesures(mesures_brutes)
        self.scan_matching(mesures)
        cx, cy = self.pos_capteur()
        libres = {}
        obstacles = {}
        t = self.taille_case
        for k, d in enumerate(mesures):
            ang = math.radians(self.theta + (SERVO_MIN + k) - 90)
            ux, uy = math.cos(ang), math.sin(ang)
            px, py = -uy, ux           # perpendiculaire (cone)
            if d <= 2:
                portee_libre = DIST_LIBRE_FIABLE_CM  # rien vu : libre fiable
            else:
                portee_libre = min(d - t, DIST_LIBRE_FIABLE_CM)
            pas = t / 2.0
            dist = pas
            while dist <= portee_libre:
                fiabilite = 1.0 - 0.6 * (dist / DIST_LIBRE_FIABLE_CM)
                poids = -0.38 * fiabilite
                gx, gy = cx + dist * ux, cy + dist * uy
                cell = self.cellule(gx, gy)
                if poids < libres.get(cell, 0.0):
                    libres[cell] = poids
                # Cone : voisins lateraux seulement quand le cone est
                # assez large, avec un poids plus faible.
                if dist > 60 and dist * 0.026 > t * 0.6:
                    for sgn in (-1, 1):
                        cell2 = self.cellule(gx + sgn * t * px,
                                             gy + sgn * t * py)
                        if poids * 0.25 < libres.get(cell2, 0.0):
                            libres[cell2] = poids * 0.25
                dist += pas
            if 2 < d <= DIST_OBSTACLE_MAX_CM:
                if d <= 120:
                    poids = 1.0
                elif d <= 160:
                    poids = 0.65
                else:
                    poids = 0.45
                # Point pousse d'une demi-case dans le mur : la case
                # obstacle est cote mur, pas dans la piece libre.
                cell = self.cellule(cx + (d + t * 0.5) * ux,
                                    cy + (d + t * 0.5) * uy)
                if poids > obstacles.get(cell, 0.0):
                    obstacles[cell] = poids
                if d <= 80:
                    self.obstacles_proches[cell] = self.nb_scans + 30
        for (i, j), poids in libres.items():
            if (i, j) in obstacles:
                continue
            if self.obstacles_proches.get((i, j), -1) > self.nb_scans:
                continue  # pied de chaise proche : pas d'effacement
            self._ajouter(i, j, poids)
        for (i, j), poids in obstacles.items():
            self._ajouter(i, j, poids)
        # Le robot lui-meme occupe du libre.
        ci, cj = self.cellule(self.x, self.y)
        for a in (-1, 0, 1):
            for b in (-1, 0, 1):
                self._ajouter(ci + a, cj + b, -1.0)
        self.nb_scans += 1
        self.historique.append((round(self.x, 1), round(self.y, 1),
                                round(self.theta, 1)))
        return mesures

    # -- murs droits --------------------------------------------------------
    def segments_murs(self, longueur_min_cm=30.0):
        """Segments droits soutenus par des cases obstacle reelles.

        Cherche les alignements horizontaux / verticaux de cases
        obstacle ; ne renvoie que ceux d'au moins longueur_min_cm.
        L'orientation dominante (celle qui totalise le plus de
        longueur) est marquee : c'est elle qu'on affiche en priorite.
        Rien n'est prolonge au-dela des cases observees.
        """
        obs = set(c for c, v in self.logodds.items() if v > 0.6)
        t = self.taille_case
        min_cases = max(3, int(round(longueur_min_cm / t)))
        segments = []
        # Horizontaux : meme j, i consecutifs
        par_j = {}
        for (i, j) in obs:
            par_j.setdefault(j, []).append(i)
        for j, liste in par_j.items():
            liste.sort()
            debut = prec = liste[0]
            for i in liste[1:] + [None]:
                if i is None or i != prec + 1:
                    if prec - debut + 1 >= min_cases:
                        x1, y1 = self.centre(debut, j)
                        x2, y2 = self.centre(prec, j)
                        segments.append({"x1": x1, "y1": y1, "x2": x2,
                                         "y2": y2, "orientation": "h",
                                         "longueur_cm": round((prec - debut + 1) * t, 1)})
                    debut = i
                prec = i if i is not None else prec
        par_i = {}
        for (i, j) in obs:
            par_i.setdefault(i, []).append(j)
        for i, liste in par_i.items():
            liste.sort()
            debut = prec = liste[0]
            for j in liste[1:] + [None]:
                if j is None or j != prec + 1:
                    if prec - debut + 1 >= min_cases:
                        x1, y1 = self.centre(i, debut)
                        x2, y2 = self.centre(i, prec)
                        segments.append({"x1": x1, "y1": y1, "x2": x2,
                                         "y2": y2, "orientation": "v",
                                         "longueur_cm": round((prec - debut + 1) * t, 1)})
                    debut = j
                prec = j if j is not None else prec
        total_h = sum(s["longueur_cm"] for s in segments
                      if s["orientation"] == "h")
        total_v = sum(s["longueur_cm"] for s in segments
                      if s["orientation"] == "v")
        dominante = "h" if total_h >= total_v else "v"
        for s in segments:
            s["dominante"] = (s["orientation"] == dominante)
        segments.sort(key=lambda s: -s["longueur_cm"])
        return segments[:40]

    def statistiques(self):
        obs = sum(1 for v in self.logodds.values()
                  if v > SEUIL_OBSTACLE)
        libre = sum(1 for v in self.logodds.values()
                    if v < SEUIL_LIBRE)
        provisoires = sum(
            1 for v in self.logodds.values()
            if (SEUIL_OBSTACLE_PROVISOIRE < v <= SEUIL_OBSTACLE)
            or (SEUIL_LIBRE <= v < SEUIL_LIBRE_PROVISOIRE))
        affichees = sum(
            1 for v in self.logodds.values()
            if v > SEUIL_OBSTACLE_PROVISOIRE
            or v < SEUIL_LIBRE_PROVISOIRE)
        surface = self.taille_case ** 2 / 10000.0   # m2 par case
        return {"cases_obstacle": obs, "cases_libres": libre,
                "cases_provisoires": provisoires,
                "cases_affichees": affichees,
                "cases_connues": len(self.logodds),
                "surface_libre_m2": round(libre * surface, 2),
                "nb_scans": self.nb_scans}

    # -- sauvegarde JSON ----------------------------------------------------
    def enregistrer(self, chemin=FICHIER_CARTE):
        donnees = {
            "version": 2,
            "taille_case_cm": self.taille_case,
            "pose": {"x": self.x, "y": self.y, "theta": self.theta},
            "nb_scans": self.nb_scans,
            "historique": self.historique[-500:],
            "cases": {"%d,%d" % (i, j): round(v, 3)
                      for (i, j), v in self.logodds.items()},
        }
        tmp = chemin + ".tmp"
        with open(tmp, "w", encoding="utf-8") as f:
            json.dump(donnees, f)
        os.replace(tmp, chemin)
        return chemin

    def lire(self, chemin=FICHIER_CARTE):
        with open(chemin, "r", encoding="utf-8") as f:
            donnees = json.load(f)
        self.taille_case = float(donnees.get("taille_case_cm", 2.0))
        pose = donnees.get("pose", {})
        self.x = float(pose.get("x", 0.0))
        self.y = float(pose.get("y", 0.0))
        self.theta = float(pose.get("theta", 90.0))
        self.nb_scans = int(donnees.get("nb_scans", 0))
        self.historique = [tuple(h) for h in donnees.get("historique", [])]
        self.logodds = {}
        for cle, v in donnees.get("cases", {}).items():
            i, j = cle.split(",")
            self.logodds[(int(i), int(j))] = float(v)
        return True


# ======================================================================
class Communication(object):
    """Serveur TCP port 5001, protocole cousin, buffer persistant."""

    def __init__(self, port=PORT_ROBOT):
        self.port = port
        self.id_utilises = 0
        self.serveur = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        self.serveur.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.serveur.bind(("0.0.0.0", port))
        self.serveur.listen(1)
        self.connexion = None
        self.adresse_robot = None
        self._buffer = ""
        self._en_attente = []

    def connecter(self, timeout=None):
        """Attend le robot (reconnexion incluse)."""
        self.deconnecter()
        self.serveur.settimeout(timeout)
        self.connexion, self.adresse_robot = self.serveur.accept()
        self._buffer = ""
        self._en_attente = []
        print("[CONNEXION] mBot connecte depuis %s" % (self.adresse_robot[0],))
        return self.adresse_robot

    def deconnecter(self):
        if self.connexion is not None:
            try:
                self.connexion.close()
            except Exception:
                pass
            self.connexion = None

    def fermer(self):
        self.deconnecter()
        try:
            self.serveur.close()
        except Exception:
            pass

    def nouvel_id(self):
        self.id_utilises += 1
        return self.id_utilises

    def creer_message(self, id_msg, type_msg, donnees, ack):
        texte = json.dumps({"id": id_msg, "type": type_msg,
                            "donnees": donnees, "ack": bool(ack)})
        return (id_msg, texte)

    def envoyer(self, message):
        if self.connexion is None:
            raise ErreurCommunication("robot non connecte")
        try:
            self.connexion.sendall((message + "\n").encode("utf-8"))
        except Exception as e:
            raise ErreurCommunication("envoi: %s" % e)

    def _lire_ligne(self, timeout):
        debut = time.time()
        while "\n" not in self._buffer:
            restant = timeout - (time.time() - debut)
            if restant <= 0:
                raise ErreurCommunication("timeout reception")
            self.connexion.settimeout(min(restant, 2.0))
            try:
                morceau = self.connexion.recv(8192)
            except socket.timeout:
                continue
            except Exception as e:
                raise ErreurCommunication("reception: %s" % e)
            if not morceau:
                raise ErreurCommunication("robot deconnecte")
            self._buffer += morceau.decode("utf-8", "ignore")
            if len(self._buffer) > 262144:
                self._buffer = ""
                raise ErreurCommunication("buffer trop grand, purge")
        ligne, self._buffer = self._buffer.split("\n", 1)
        return ligne.strip()

    def recevoir(self, timeout=180):
        if self._en_attente:
            return self._en_attente.pop(0)
        while True:
            ligne = self._lire_ligne(timeout)
            if not ligne:
                continue
            try:
                donnees = json.loads(ligne)
            except Exception:
                print("Message illisible ignore")
                continue
            if not isinstance(donnees, dict) or "type" not in donnees:
                continue
            if donnees.get("id", 0) > self.id_utilises:
                self.id_utilises = donnees["id"]
            if donnees.get("ack"):
                self.envoyer(self.creer_message(
                    donnees.get("id", 0), "ack", "OK", False)[1])
            if donnees["type"] == "ack":
                continue
            return donnees

    def envoyer_avec_ack(self, message, timeout=5, retransmissions=2):
        for _ in range(retransmissions + 1):
            self.envoyer(message[1])
            debut = time.time()
            while time.time() - debut < timeout:
                try:
                    ligne = self._lire_ligne(timeout - (time.time() - debut))
                except ErreurCommunication:
                    break
                if not ligne:
                    continue
                try:
                    donnees = json.loads(ligne)
                except Exception:
                    continue
                if donnees.get("type") == "ack" and \
                        donnees.get("id") == message[0]:
                    return True
                if donnees.get("ack"):
                    self.envoyer(self.creer_message(
                        donnees.get("id", 0), "ack", "OK", False)[1])
                if donnees.get("type") != "ack":
                    self._en_attente.append(donnees)
        raise ErreurCommunication("pas d'ack pour id %s" % (message[0],))


# ======================================================================
class Capteurs(object):
    """Derniere mesure recue du robot (role du cousin, cote PC)."""

    def __init__(self):
        self.distance_avant = []     # 141 mesures cm, servo 20..160
        self.distance_bas = None
        self.distance_arriere = None
        self.ligne = None
        self.ligne_precedente = None
        self.gyro_deg = None
        self.drift_deg = None
        self.scan_id = None
        self.session_id = None
        self.accel = None            # dict x/y/z/norme/choc ou None
        self.accel_disponible = False

    def maj(self, donnees):
        if not isinstance(donnees, dict):
            return
        avant = donnees.get("avant") or []
        self.distance_avant = [float(d) if d is not None else -1.0
                               for d in avant]
        self.distance_bas = donnees.get("bas")
        self.distance_arriere = donnees.get("arriere")
        self.ligne_precedente = self.ligne
        self.ligne = donnees.get("ligne")
        self.gyro_deg = donnees.get("gyro_deg")
        self.drift_deg = donnees.get("drift_deg")
        self.scan_id = donnees.get("scan_id")
        self.session_id = donnees.get("session_id")
        self.accel = donnees.get("accel")
        self.accel_disponible = bool(donnees.get("accel_disponible"))

    def vide_devant(self):
        """Capteur bas : sol normal ~quelques cm, vide si tres grand."""
        try:
            return self.distance_bas is not None and \
                float(self.distance_bas) > 12.0
        except Exception:
            return False

    def choc(self):
        return bool(isinstance(self.accel, dict) and
                    self.accel.get("choc"))

    def transition_ligne(self):
        return self.ligne_precedente is not None and \
            self.ligne != self.ligne_precedente

    def degagement(self, servo_debut, servo_fin):
        """Plus petite distance mesuree dans un secteur servo, cm."""
        vals = []
        for k, d in enumerate(self.distance_avant):
            if servo_debut <= SERVO_MIN + k <= servo_fin and d > 2:
                vals.append(d)
        return min(vals) if vals else 999.0


# ======================================================================
class Mbot(object):
    """Cerveau PC : carte, navigation frontier/A*, boucle protocole."""

    def __init__(self, taille_case=2.0, port=PORT_ROBOT,
                 avance_max_cm=40.0, ouvrir_port=True):
        self.carte = Carte(taille_case)
        self.capteurs = Capteurs()
        self.communication = Communication(port) if ouvrir_port else None
        self.avance_max_cm = float(avance_max_cm)
        self.avance_min_cm = 20.0
        self.pause = False
        self.etat = "en attente du robot"
        self.cycle = 0
        self.poses_recentes = []
        self.liste_noire = []        # (x, y, cycle_expiration)
        self.dernieres_consignes = []  # (cons, val) recents
        self.cible_frontiere = None   # cible persistante anti-voltige
        self.cible_cycle = -99
        # Machine d'etats navigation : exploration / evasion / stop.
        self.nav_etat = "exploration"
        self.evasion_cote = 0         # +1 gauche, -1 droite, verrouille
        self.evasion_etape = None     # recul / tourne / sortie
        self.evasion_cycles = 0
        self.evasion_rotations = 0
        self.evasion_raison = ""
        self.stop_terminal = False
        self.stop_raison = ""
        self.pose_progression = (0.0, 0.0)
        self.cycles_sans_progression = 0
        self.journal = []             # commande vs mesure, par cycle
        self.dernier_scan_cle = None
        self.scans_ignores = 0
        self.scans_recus = 0
        self.scans_integres = 0
        self.epoch_carte = 1          # change a chaque Nouvelle carte
        self.session_robot = None     # change a chaque demarrage robot
        self.dernier_scan_id = None
        self.en_attente_premier_scan = True
        self.gyro_offset_deg = 0.0
        self.resync_gyro_en_attente = True
        self.diagnostic = "en attente du premier scan"
        self.fichier_carte = FICHIER_CARTE
        self.reperes_ligne = []
        # RLock : le handler HTTP tient le verrou et appelle
        # reinitialiser_carte(), qui le reprend sans deadlock.
        self.verrou = threading.RLock()

    # -- journal commande / mesure ---------------------------------------
    def journaliser(self, evenement):
        evenement = dict(evenement)
        evenement.setdefault("cycle", self.cycle)
        evenement.setdefault("etat_nav", self.nav_etat)
        evenement.setdefault("pose", [round(self.carte.x, 1),
                                      round(self.carte.y, 1),
                                      round(self.carte.theta, 1)])
        self.journal.append(evenement)
        self.journal = self.journal[-80:]
        return evenement

    def _emettre(self, cons, val):
        self.dernieres_consignes.append((cons, float(val)))
        self.dernieres_consignes = self.dernieres_consignes[-12:]
        self.journaliser({"type": "consigne", "cons": cons,
                          "val": round(float(val), 1),
                          "capteurs": {
                              "avant_cm": round(
                                  self.capteurs.degagement(70, 110), 1),
                              "arriere_cm": self.capteurs.distance_arriere,
                              "bas_cm": self.capteurs.distance_bas,
                              "ligne": self.capteurs.ligne,
                              "gyro_deg": self.capteurs.gyro_deg,
                              "drift_deg": self.capteurs.drift_deg,
                              "accel": self.capteurs.accel}})
        return (cons, val)

    def reinitialiser_carte(self, source="web"):
        """Nouvelle carte complete et coherente.

        Epoch incremente : un scan_id deja vu, un ancien format ou un
        resultat de consigne d'avant le reset ne peuvent plus etre
        confondus avec la nouvelle carte. Pause levee, capteurs perimes
        effaces, carte vide sauvegardee tout de suite (l'ancienne ne
        revient pas au redemarrage avec --charger). Le robot physique
        doit etre replace au point de depart, cap dans la direction de
        depart : le serveur ne peut pas deviner sa pose reelle. Le
        premier scan resynchronise l'offset gyro sur ce cap.
        """
        with self.verrou:
            taille = self.carte.taille_case
            self.epoch_carte += 1
            self.carte = Carte(taille)
            self.capteurs = Capteurs()
            self.pause = False
            self.cycle = 0
            self.poses_recentes = []
            self.liste_noire = []
            self.dernieres_consignes = []
            self.cible_frontiere = None
            self.cible_cycle = -99
            self.nav_etat = "exploration"
            self.evasion_cote = 0
            self.evasion_etape = None
            self.evasion_cycles = 0
            self.evasion_rotations = 0
            self.evasion_raison = ""
            self.stop_terminal = False
            self.stop_raison = ""
            self.pose_progression = (0.0, 0.0)
            self.cycles_sans_progression = 0
            self.journal = []
            self.dernier_scan_cle = None
            self.dernier_scan_id = None
            self.scans_ignores = 0
            self.scans_recus = 0
            self.scans_integres = 0
            self.reperes_ligne = []
            self.en_attente_premier_scan = True
            self.resync_gyro_en_attente = True
            self.etat = "nouvelle carte : en attente du premier scan"
            self.diagnostic = (
                "Nouvelle carte (epoch %d) : replacer le robot au "
                "depart, cap de depart, puis bouton B ou scan suivant"
                % self.epoch_carte)
            self.journaliser({"type": "nouvelle_carte",
                              "source": source,
                              "epoch_carte": self.epoch_carte})
            try:
                self.carte.enregistrer(self.fichier_carte)
            except Exception as e:
                self.diagnostic += " ; sauvegarde vide impossible: %s" % e
            return self.epoch_carte

    def _stop(self, raison):
        self.nav_etat = "stop"
        self.stop_terminal = True
        self.stop_raison = raison
        self.etat = "stop terminal : " + raison
        return self._emettre("stop", 0)

    # -- evasion d'angle ---------------------------------------------------
    def _entrer_evasion(self, raison):
        if self.nav_etat == "evasion":
            return
        gauche = self.capteurs.degagement(115, 160)
        droite = self.capteurs.degagement(20, 65)
        # UN cote, choisi une fois sur le degagement lateral reel,
        # puis verrouille jusqu'a la sortie. Jamais d'alternance.
        self.evasion_cote = 1 if gauche >= droite else -1
        self.evasion_etape = "recul"
        self.evasion_cycles = 0
        self.evasion_rotations = 0
        self.evasion_raison = raison
        self.nav_etat = "evasion"
        self.cible_frontiere = None
        r = math.radians(self.carte.theta)
        self.liste_noire.append(
            (self.carte.x + 30 * math.cos(r),
             self.carte.y + 30 * math.sin(r), self.cycle + 30))
        self.journaliser({"type": "evasion_debut", "raison": raison,
                          "cote": "gauche" if self.evasion_cote > 0
                          else "droite",
                          "deg_gauche_cm": round(gauche, 1),
                          "deg_droite_cm": round(droite, 1)})

    def _consigne_evasion(self, deg_avant):
        while True:
            self.evasion_cycles += 1
            if self.evasion_cycles > EVASION_CYCLES_MAX:
                return self._stop(
                    "evasion d'angle echouee apres %d cycles (%s), "
                    "robot arrete proprement, deplacer le robot ou "
                    "appuyer sur B apres degagement"
                    % (EVASION_CYCLES_MAX, self.evasion_raison))
            if deg_avant >= DEGAGEMENT_SORTIE_CM and \
                    self.evasion_etape in ("tourne", "sortie"):
                avance = max(15.0, min(30.0, deg_avant - 18.0))
                self.journaliser({"type": "evasion_sortie",
                                  "cycles": self.evasion_cycles,
                                  "avance_cm": round(avance, 1)})
                self.nav_etat = "exploration"
                self.evasion_etape = None
                self.evasion_cycles = 0
                self.cycles_sans_progression = 0
                return self._emettre("avance", round(avance, 1))
            if self.evasion_etape == "recul":
                arriere = self.capteurs.distance_arriere
                try:
                    arriere = float(arriere)
                except Exception:
                    arriere = -1.0
                self.evasion_etape = "tourne"
                if arriere > MARGE_ARRIERE_CM + 8.0:
                    recul = min(RECUL_MAX_CM, arriere - MARGE_ARRIERE_CM)
                    return self._emettre("avance", -round(recul, 1))
                continue  # arriere bloque/inconnu : tourner, meme cote
            if self.evasion_etape == "tourne":
                self.evasion_etape = "sortie"
                self.evasion_rotations = \
                    getattr(self, "evasion_rotations", 0) + 1
                angle = 75.0 if self.evasion_rotations == 1 else 45.0
                return self._emettre(
                    "tourne", self.evasion_cote * angle)
            # Etape sortie mais devant toujours bloque : reculer encore
            # puis retenter du MEME cote. L'ancien code inversait
            # l'angle ici, d'ou l'oscillation +60/-60 du test reel.
            self.evasion_etape = "recul"

    def _oscillation_detectee(self):
        tournes = [v for (c, v) in self.dernieres_consignes
                   if c == "tourne" and abs(v) >= 30]
        if len(tournes) < 4:
            return False
        derniers = tournes[-4:]
        return all(derniers[i] * derniers[i + 1] < 0
                   for i in range(3))

    # -- pose depuis result_act ------------------------------------------
    def appliquer_resultat(self, cons, val, resultat):
        """Met a jour la pose avec les mesures reelles si disponibles.

        Accepte le nouveau dict {distance_encodeurs_cm, gyro_deg,
        angle_tourne_deg, drift_deg,...} et l'ancien format (juste
        l'id de la consigne) du programme d'origine.
        """
        with self.verrou:
            pose_avant = (self.carte.x, self.carte.y, self.carte.theta)
            mesure = {}
            if cons == "avance":
                dist = None
                if isinstance(resultat, dict):
                    dist = resultat.get("distance_encodeurs_cm")
                if dist is None:
                    dist = val
                dist = max(-60.0, min(60.0, float(dist)))
                r = math.radians(self.carte.theta)
                self.carte.x += dist * math.cos(r)
                self.carte.y += dist * math.sin(r)
                if isinstance(resultat, dict) and \
                        resultat.get("gyro_deg") is not None:
                    cible = 90.0 + float(resultat["gyro_deg"]) - self.gyro_offset_deg
                    diff = normaliser_angle(cible - self.carte.theta)
                    if abs(diff) < 25:
                        self.carte.theta = normaliser_angle(
                            self.carte.theta + 0.6 * diff)
                if isinstance(resultat, dict) and not resultat.get("ok", True):
                    # Avance ecourtee : ne pas reessayer le meme mur.
                    devant = (self.carte.x + 25 * math.cos(r),
                              self.carte.y + 25 * math.sin(r))
                    self.liste_noire.append(
                        (devant[0], devant[1], self.cycle + 25))
            elif cons == "tourne":
                angle = None
                if isinstance(resultat, dict):
                    angle = resultat.get("angle_tourne_deg")
                if angle is None:
                    angle = val
                self.carte.theta = normaliser_angle(
                    self.carte.theta + float(angle))
            if isinstance(resultat, dict):
                mesure = {
                    "ok": resultat.get("ok"),
                    "raison": resultat.get("raison"),
                    "distance_encodeurs_cm":
                        resultat.get("distance_encodeurs_cm"),
                    "distance_arriere_cm":
                        resultat.get("distance_arriere_cm"),
                    "angle_gyro_deg": resultat.get(
                        "angle_gyro_deg",
                        resultat.get("angle_tourne_deg")),
                    "rotation_encodeurs_deg":
                        resultat.get("rotation_encodeurs_deg"),
                    "gyro_deg": resultat.get("gyro_deg"),
                    "drift_deg": resultat.get("drift_deg"),
                    "ligne": resultat.get("ligne"),
                    "accel": resultat.get("accel"),
                }
            if cons == "tourne" and mesure.get("angle_gyro_deg") is not None:
                mesure["ecart_commande_gyro_deg"] = round(
                    float(mesure["angle_gyro_deg"]) - float(val), 1)
                if mesure.get("rotation_encodeurs_deg") is not None:
                    mesure["ecart_gyro_encodeurs_deg"] = round(
                        float(mesure["angle_gyro_deg"]) -
                        float(mesure["rotation_encodeurs_deg"]), 1)
            deplacement = math.hypot(self.carte.x - pose_avant[0],
                                     self.carte.y - pose_avant[1])
            if deplacement >= 5.0:
                self.cycles_sans_progression = 0
                self.pose_progression = (self.carte.x, self.carte.y)
            elif cons in ("avance", "tourne"):
                self.cycles_sans_progression += 1
            self.journaliser({
                "type": "resultat", "cons": cons,
                "val_commandee": round(float(val), 1),
                "mesure": mesure,
                "deplacement_pose_cm": round(deplacement, 1),
                "cycles_sans_progression":
                    self.cycles_sans_progression})
            self.poses_recentes.append((self.carte.x, self.carte.y))
            self.poses_recentes = self.poses_recentes[-30:]

    # -- navigation ---------------------------------------------------------
    def _cases_bloquees(self):
        """Obstacles gonfles du rayon du robot (navigation sure)."""
        t = self.carte.taille_case
        r = int(math.ceil(RAYON_ROBOT_CM / t))
        bloquees = set()
        for (i, j), v in self.carte.logodds.items():
            if v > 0.6:
                for a in range(-r, r + 1):
                    for b in range(-r, r + 1):
                        if (a * t) ** 2 + (b * t) ** 2 <= \
                                (RAYON_ROBOT_CM + t / 2) ** 2:
                            bloquees.add((i + a, j + b))
        return bloquees

    def _dijkstra(self, bloquees):
        """Couts depuis le robot, uniquement sur cases libres connues.

        On ne traverse jamais l'inconnu : sinon le chemin passerait
        derriere les murs, dans l'inconnu exterieur a la piece, et le
        robot tournerait vers une frontiere inatteignable. La frontiere
        visee est la case inconnue au bord du libre atteignable.
        Renvoie (couts, parents) en unites de cases.
        """
        carte = self.carte
        depart = carte.cellule(carte.x, carte.y)
        if not carte.logodds:
            return {depart: 0.0}, {}
        is_ = [i for i, _ in carte.logodds]
        js = [j for _, j in carte.logodds]
        marge = int(60 / carte.taille_case)
        i_min, i_max = min(is_) - marge, max(is_) + marge
        j_min, j_max = min(js) - marge, max(js) + marge
        couts = {depart: 0.0}
        parents = {}
        tas = [(0.0, depart)]
        while tas:
            cout, (i, j) = heapq.heappop(tas)
            if cout > couts.get((i, j), 1e18):
                continue
            for di, dj in ((1, 0), (-1, 0), (0, 1), (0, -1),
                           (1, 1), (1, -1), (-1, 1), (-1, -1)):
                ni, nj = i + di, j + dj
                if not (i_min <= ni <= i_max and j_min <= nj <= j_max):
                    continue
                if (ni, nj) in bloquees:
                    continue
                if di and dj and ((i + di, j) in bloquees or
                                  (i, j + dj) in bloquees):
                    continue  # pas de coupe de coin
                if carte.etat(ni, nj) != "libre":
                    continue
                pas = math.hypot(di, dj)
                nouveau = cout + pas
                if nouveau < couts.get((ni, nj), 1e18):
                    couts[(ni, nj)] = nouveau
                    parents[(ni, nj)] = (i, j)
                    heapq.heappush(tas, (nouveau, (ni, nj)))
        return couts, parents

    def calculer_consigne(self):
        """Frontier + A*/Dijkstra, anti-boucle, avance franche.

        Choisit la frontiere (inconnu bordant du libre) au meilleur
        compromis gain d'information / trajet, penalise les endroits
        recemment visites et la liste noire, puis vise un point du
        chemin a 20-40 cm : un seul scan par grand pas, et jamais
        deux rotations sur place de suite sans avancer.
        """
        with self.verrou:
            carte = self.carte
            deg_avant = self.capteurs.degagement(70, 110)
            if self.stop_terminal:
                return self._stop(self.stop_raison)
            # Fusion capteurs legere, avant toute exploration.
            if self.capteurs.transition_ligne():
                self.reperes_ligne.append(
                    (round(carte.x, 1), round(carte.y, 1),
                     self.capteurs.ligne, self.cycle))
                self.journaliser({"type": "repere_ligne",
                                  "ligne": self.capteurs.ligne})
            if self.capteurs.vide_devant():
                self._entrer_evasion(
                    "capteur bas %.1f cm : vide/bord probable"
                    % float(self.capteurs.distance_bas))
            elif self.capteurs.choc():
                self._entrer_evasion("accelerometre : choc detecte")
            elif self._oscillation_detectee():
                self._entrer_evasion(
                    "oscillation de rotations detectee par watchdog")
            elif deg_avant < DEGAGEMENT_BLOQUE_CM:
                self._entrer_evasion(
                    "devant bloque a %.1f cm" % deg_avant)
            elif self.cycles_sans_progression >= SANS_PROGRESSION_MAX:
                self._entrer_evasion(
                    "%d cycles sans progression de pose"
                    % self.cycles_sans_progression)
            if self.nav_etat == "evasion":
                self.etat = "evasion d'angle (%s, cote %s)" % (
                    self.evasion_raison,
                    "gauche" if self.evasion_cote > 0 else "droite")
                return self._consigne_evasion(deg_avant)
            bloquees = self._cases_bloquees()
            # Le robot est la ou il est : sa case n'est jamais bloquee.
            bloquees.discard(carte.cellule(carte.x, carte.y))
            couts, parents = self._dijkstra(bloquees)
            t = carte.taille_case
            # Frontieres : inconnu non bloque bordant du libre
            # atteignable (cout = celui du voisin libre + 1 pas).
            frontieres = []
            parents_frontiere = {}
            for (i, j), cout in couts.items():
                for a, b in ((1, 0), (-1, 0), (0, 1), (0, -1)):
                    ni, nj = i + a, j + b
                    if (ni, nj) in bloquees:
                        continue
                    if carte.etat(ni, nj) == "inconnu":
                        frontieres.append((ni, nj, cout + 1.0))
                        if (ni, nj) not in parents_frontiere or \
                                cout < couts.get(parents_frontiere[(ni, nj)], 1e18):
                            parents_frontiere[(ni, nj)] = (i, j)
            cible = None
            # Cible persistante : on la garde jusqu'a l'approcher, la
            # voir devenir libre/obstacle, ou 10 cycles sans l'atteindre.
            # Sans ca, le meilleur score change a chaque scan et le
            # robot tourne sur place entre deux cibles opposees.
            if self.cible_frontiere is not None:
                ci, cj = self.cible_frontiere
                cx, cy = carte.centre(ci, cj)
                if math.hypot(cx - carte.x, cy - carte.y) < 30 or \
                        carte.etat(ci, cj) != "inconnu" or \
                        (ci, cj) in bloquees or \
                        self.cycle - self.cible_cycle > 10:
                    self.cible_frontiere = None
                elif (ci, cj) in parents_frontiere:
                    cible = (ci, cj)
                else:
                    self.cible_frontiere = None
            if cible is None and frontieres:
                # Gain : inconnu dans un rayon de 75 cm (echantillonne).
                rayon = max(3, int(60 / t))
                inconnus = None  # teste via etat() ci-dessous
                # Un representant par grappe de frontieres proches.
                grappes = {}
                for (i, j, cout) in frontieres:
                    cle = (i // 6, j // 6)
                    if cle not in grappes or cout < grappes[cle][2]:
                        grappes[cle] = (i, j, cout)
                meilleur = None
                for (i, j, cout) in grappes.values():
                    x, y = carte.centre(i, j)
                    gain = 0
                    for a in range(-rayon, rayon + 1, 3):
                        for b in range(-rayon, rayon + 1, 3):
                            if carte.etat(i + a, j + b) == "inconnu":
                                gain += 1
                    score = gain * 6.0 - cout * t * 0.55
                    for (px, py) in self.poses_recentes[-12:]:
                        if math.hypot(x - px, y - py) < 35:
                            score -= 60
                    for (bx, by, exp) in self.liste_noire:
                        if self.cycle < exp and \
                                math.hypot(x - bx, y - by) < 40:
                            score -= 200
                    if meilleur is None or score > meilleur[0]:
                        meilleur = (score, i, j)
                if meilleur is not None:
                    cible = (meilleur[1], meilleur[2])
                    self.cible_frontiere = cible
                    self.cible_cycle = self.cycle
            if cible is None:
                return self._stop(
                    "carte terminee, plus de frontiere atteignable")
            # Chemin vers la frontiere, point de visee a 20-40 cm.
            chemin = [parents_frontiere.get(cible, cible)]
            while chemin[-1] in parents:
                chemin.append(parents[chemin[-1]])
            chemin.reverse()
            points = [carte.centre(i, j) for (i, j) in chemin]
            visee = points[-1]
            cumule = 0.0
            prec = (carte.x, carte.y)
            for (px, py) in points:
                cumule += math.hypot(px - prec[0], py - prec[1])
                prec = (px, py)
                if cumule >= self.avance_max_cm:
                    visee = (px, py)
                    break
            dx, dy = visee[0] - carte.x, visee[1] - carte.y
            dist_visee = math.hypot(dx, dy)
            cap_vise = math.degrees(math.atan2(dy, dx))
            ecart = normaliser_angle(cap_vise - carte.theta)
            tourne_recent = bool(self.dernieres_consignes) and \
                self.dernieres_consignes[-1][0] == "tourne"
            self.etat = "exploration, cycle %d" % self.cycle
            if abs(ecart) > 20 and not tourne_recent:
                return self._emettre(
                    "tourne",
                    round(max(-120.0, min(120.0, ecart)), 1))
            avance = max(self.avance_min_cm,
                         min(self.avance_max_cm, dist_visee))
            if self.capteurs.transition_ligne():
                avance = min(avance, 20.0)  # repere sol : pas prudent
            # Ne pas foncer dans ce que le scan voit devant.
            if deg_avant < avance + 18:
                avance = deg_avant - 18
            if avance < 12:
                # Angle bloque : machine d'evasion, jamais l'ancien
                # tourne +-60 inverse a chaque cycle.
                self._entrer_evasion(
                    "avance impossible, devant %.1f cm" % deg_avant)
                return self._consigne_evasion(deg_avant)
            return self._emettre("avance", round(float(avance), 1))

    def integrer_scan_unique(self):
        """Integre le scan courant une seule fois, par epoch/session.

        Cle = epoch carte + session robot + scan_id. Nouvelle carte
        incremente l'epoch, un redemarrage robot change la session
        (ou fait repartir scan_id a 1, detecte comme nouvelle session
        implicite pour l'ancien programme sans session_id) : dans les
        deux cas le premier scan est accepte. Seule une retransmission
        exacte (meme session, meme scan_id) est ignoree.
        Renvoie True si integre, False si doublon ignore.
        """
        mesures = self.capteurs.distance_avant
        if not mesures:
            self.diagnostic = "message capteurs sans scan avant"
            return False
        self.scans_recus += 1
        session = self.capteurs.session_id
        if session is not None and session != self.session_robot:
            self.journaliser({"type": "nouvelle_session_robot",
                              "session_id": session,
                              "ancienne_session": self.session_robot})
            self.session_robot = session
            self.dernier_scan_cle = None
            self.dernier_scan_id = None
            self.resync_gyro_en_attente = True
        scan_id = self.capteurs.scan_id
        if scan_id is not None and self.dernier_scan_id is not None:
            if scan_id == self.dernier_scan_id:
                self.scans_ignores += 1
                self.diagnostic = (
                    "scan doublon ignore (session %s, scan_id %s)"
                    % (self.session_robot, scan_id))
                self.journaliser({"type": "scan_doublon_ignore",
                                  "session_id": self.session_robot,
                                  "scan_id": scan_id})
                return False
            if scan_id < self.dernier_scan_id:
                # Ancien robot sans session_id qui redemarre :
                # scan_id repart plus bas, ce n'est pas un doublon.
                self.journaliser({
                    "type": "session_implicite_scan_id_reparti",
                    "ancien_scan_id": self.dernier_scan_id,
                    "nouveau_scan_id": scan_id})
                self.session_robot = None
                self.dernier_scan_cle = None
                self.dernier_scan_id = None
                self.resync_gyro_en_attente = True
        if self.resync_gyro_en_attente and \
                self.capteurs.gyro_deg is not None:
            # Cap physique actuel = cap carte courant (90 apres reset,
            # cap conserve si simple reconnexion) : offset gyro cale.
            self.gyro_offset_deg = float(self.capteurs.gyro_deg) - \
                (self.carte.theta - 90.0)
            self.resync_gyro_en_attente = False
            self.journaliser({"type": "resync_gyro",
                              "gyro_offset_deg":
                                  round(self.gyro_offset_deg, 1)})
        if scan_id is not None:
            cle = (self.epoch_carte, self.session_robot, scan_id)
        else:
            cle = (self.epoch_carte, "ancien_format",
                   tuple(round(float(d), 1) for d in mesures),
                   round(self.carte.x), round(self.carte.y),
                   round(self.carte.theta),
                   self.capteurs.gyro_deg, self.capteurs.distance_bas,
                   self.capteurs.distance_arriere, self.capteurs.ligne)
        if cle == self.dernier_scan_cle:
            self.scans_ignores += 1
            self.diagnostic = "scan ancien format identique ignore"
            self.journaliser({"type": "scan_doublon_ignore",
                              "scan_id": scan_id})
            return False
        self.dernier_scan_cle = cle
        self.dernier_scan_id = scan_id
        self.carte.integrer_scan(mesures)
        self.scans_integres += 1
        self.en_attente_premier_scan = False
        stats = self.carte.statistiques()
        self.diagnostic = (
            "scan %s integre : %d cases affichees (%d confirmees, "
            "%d provisoires)" % (
                scan_id, stats["cases_affichees"],
                stats["cases_libres"] + stats["cases_obstacle"],
                stats["cases_provisoires"]))
        if self.etat.startswith("nouvelle carte"):
            self.etat = "exploration, cycle %d" % self.cycle
        return True

    # -- boucle protocole ---------------------------------------------------
    def boucle_client(self, max_cycles=None):
        """Un robot connecte : affiche, capteurs, consigne, result_act...

        Renvoie le nombre de cycles faits. Leve ErreurCommunication si
        le robot se deconnecte (l'appelant re-accepte, carte conservee).
        """
        comm = self.communication
        comm.envoyer_avec_ack(comm.creer_message(0, "affiche", "bonjour", True))
        faits = 0
        while max_cycles is None or faits < max_cycles:
            donnees = comm.recevoir(timeout=240)
            if donnees["type"] == "affiche":
                print("Robot affiche :", donnees["donnees"])
                continue
            if donnees["type"] != "capteurs":
                continue
            with self.verrou:
                self.capteurs.maj(donnees["donnees"])
                self.cycle += 1
                self.integrer_scan_unique()
                try:
                    self.carte.enregistrer(self.fichier_carte)
                except Exception as e:
                    print("Sauvegarde impossible :", e)
            while self.pause:
                self.etat = "pause (page web)"
                time.sleep(0.3)
            epoch_consigne = self.epoch_carte
            cons, val = self.calculer_consigne()
            print("Cycle %d [%s] consigne %s %s | avant %.1f cm, "
                  "arriere %s cm, bas %s cm, ligne %s, gyro %s, "
                  "drift %s" % (
                      self.cycle, self.nav_etat, cons, val,
                      self.capteurs.degagement(70, 110),
                      self.capteurs.distance_arriere,
                      self.capteurs.distance_bas,
                      self.capteurs.ligne,
                      self.capteurs.gyro_deg,
                      self.capteurs.drift_deg))
            message = comm.creer_message(
                comm.nouvel_id(), "consigne",
                {"cons": cons, "val": val,
                 "epoch_carte": epoch_consigne}, True)
            comm.envoyer_avec_ack(message)
            donnees = comm.recevoir(timeout=240)
            if epoch_consigne != self.epoch_carte:
                # Nouvelle carte pendant l'execution : le resultat
                # appartient a l'ancienne carte, il ne doit pas
                # deplacer la pose de la nouvelle.
                with self.verrou:
                    self.journaliser({
                        "type": "resultat_ancienne_carte_ignore",
                        "epoch_consigne": epoch_consigne,
                        "epoch_carte": self.epoch_carte})
                    self.diagnostic = (
                        "resultat d'avant Nouvelle carte ignore, "
                        "en attente du premier scan")
                faits += 1
                continue
            if donnees["type"] == "result_act":
                resultat = donnees["donnees"]
                if isinstance(resultat, dict):
                    if resultat.get("id_consigne") not in (None, message[0]):
                        print("result_act pour une autre consigne, ignore pose")
                    else:
                        self.appliquer_resultat(cons, val, resultat)
                else:
                    # Ancien format cousin : donnees = id de la consigne.
                    if resultat == message[0]:
                        self.appliquer_resultat(cons, val, resultat)
                    else:
                        print("result_act id inattendu :", resultat)
            else:
                # Message inattendu : le remettre en file pour le cycle
                # suivant plutot que le perdre.
                comm._en_attente.insert(0, donnees)
            if self.journal and self.journal[-1].get("type") == "resultat":
                print("  mesure :", self.journal[-1].get("mesure"))
            faits += 1
            if cons == "stop":
                # Stop terminal : resultat consomme, session fermee
                # proprement. Le robot attend le bouton B, il ne se
                # reconnecte pas tout seul en boucle stop/reconnexion.
                print("Stop terminal :", self.stop_raison)
                break
        return faits

    def servir(self):
        """Accepte le robot en boucle, reconnexions comprises."""
        while True:
            try:
                self.etat = "en attente du robot (port %d)" % PORT_ROBOT
                print("Serveur PC actif. En attente du mBot sur le port %d..."
                      % PORT_ROBOT)
                self.communication.connecter()
                self.etat = "robot connecte"
                self.boucle_client()
                self.etat = "termine / robot parti, carte conservee"
            except ErreurCommunication as e:
                self.etat = "robot deconnecte (%s), attente reconnexion" % e
                print(self.etat)
                time.sleep(1)
            except KeyboardInterrupt:
                raise
            except Exception as e:
                self.etat = "erreur: %s" % e
                print(self.etat)
                time.sleep(1)

    # -- etat pour la page web ------------------------------------------------
    def etat_web(self):
        with self.verrou:
            carte = self.carte
            cases = []
            for (i, j), v in carte.logodds.items():
                if v > SEUIL_OBSTACLE:
                    cases.append([i, j, 2])       # obstacle confirme
                elif v < SEUIL_LIBRE:
                    cases.append([i, j, 1])       # libre confirme
                elif v > SEUIL_OBSTACLE_PROVISOIRE:
                    cases.append([i, j, 4])       # obstacle provisoire
                elif v < SEUIL_LIBRE_PROVISOIRE:
                    cases.append([i, j, 3])       # libre provisoire
            return {
                "etat": self.etat,
                "cycle": self.cycle,
                "pause": self.pause,
                "taille_case_cm": carte.taille_case,
                "pose": {"x": round(carte.x, 1), "y": round(carte.y, 1),
                         "theta": round(carte.theta, 1)},
                "correction_scan": carte.derniere_correction,
                "nav_etat": self.nav_etat,
                "stop_raison": self.stop_raison,
                "journal": self.journal[-14:],
                "scans_ignores": self.scans_ignores,
                "scans_recus": self.scans_recus,
                "scans_integres": self.scans_integres,
                "epoch_carte": self.epoch_carte,
                "session_robot": self.session_robot,
                "dernier_scan_id": self.dernier_scan_id,
                "en_attente_premier_scan":
                    self.en_attente_premier_scan,
                "diagnostic": self.diagnostic,
                "reperes_ligne": self.reperes_ligne[-20:],
                "capteurs": {"avant_cm": round(
                                 self.capteurs.degagement(70, 110), 1),
                             "bas": self.capteurs.distance_bas,
                             "arriere": self.capteurs.distance_arriere,
                             "ligne": self.capteurs.ligne,
                             "gyro_deg": self.capteurs.gyro_deg,
                             "drift_deg": self.capteurs.drift_deg,
                             "accel": self.capteurs.accel,
                             "accel_disponible":
                                 self.capteurs.accel_disponible},
                "statistiques": carte.statistiques(),
                "segments": carte.segments_murs(),
                "historique": carte.historique[-200:],
                "cases": cases,
                "reglages": {"avance_max_cm": self.avance_max_cm},
            }


# ======================================================================
PAGE_HTML = """<!DOCTYPE html>
<html lang="fr"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>Cartographie mBot2</title>
<style>
 body{font-family:system-ui,sans-serif;margin:0;background:#111827;color:#e5e7eb}
 header{padding:12px 16px;display:flex;gap:16px;flex-wrap:wrap;align-items:center}
 h1{font-size:18px;margin:0}
 .badge{background:#1f2937;border:1px solid #374151;border-radius:8px;padding:6px 10px}
 main{display:flex;gap:12px;padding:0 16px 16px;flex-wrap:wrap}
 #carte{background:#0b1220;border:1px solid #374151;border-radius:10px;max-width:100%}
 .panneau{background:#1f2937;border:1px solid #374151;border-radius:10px;padding:12px;min-width:230px}
 button{background:#2563eb;color:#fff;border:0;border-radius:8px;padding:8px 12px;cursor:pointer;margin:3px 0}
 button.secondaire{background:#374151}
 label{display:block;margin:10px 0 4px;font-size:13px;color:#9ca3af}
 .legende span{display:inline-block;width:14px;height:14px;border-radius:3px;vertical-align:-2px;margin-right:6px}
</style></head><body>
<header><h1>Cartographie mBot2</h1>
 <span class="badge" id="etat">...</span>
 <span class="badge" id="stats">...</span>
 <span class="badge" id="pose">...</span></header>
<main>
 <canvas id="carte" width="760" height="620"></canvas>
 <div class="panneau">
  <div class="legende">
   <p><span style="background:#f8fafc"></span>Libre confirmé</p>
   <p><span style="background:#93c5fd"></span>Libre provisoire (1er scan)</p>
   <p><span style="background:#ef4444"></span>Obstacle / mur confirmé</p>
   <p><span style="background:#fca5a5"></span>Obstacle provisoire (1er scan)</p>
   <p><span style="background:#0b1220;border:1px solid #374151"></span>Inconnu</p>
   <p><span style="background:#f59e0b"></span>Robot</p>
  </div>
  <label>Avance maximale par pas (cm)</label>
  <select id="avance"><option>25</option><option>30</option>
   <option selected>40</option><option>50</option></select>
  <div><button id="pause">Pause</button>
  <button class="secondaire" id="sauver">Enregistrer la carte</button></div>
  <div><button class="secondaire" id="reset">Nouvelle carte</button></div>
  <p id="diagnostic" style="font-size:13px;color:#fbbf24"></p>
  <p id="erreur" style="font-size:13px;color:#f87171"></p>
  <p id="capteurs" style="font-size:13px;color:#9ca3af"></p>
  <label>Journal commande / mesure (rotation ou derive ?)</label>
  <pre id="journal" style="font-size:11px;white-space:pre-wrap;color:#d1d5db"></pre>
  <p style="font-size:13px;color:#9ca3af">Carte nette : seules les cases
  libre / obstacle sont dessinees, aucun rayon de capteur.</p>
 </div>
</main>
<script>
const cv=document.getElementById('carte'),ctx=cv.getContext('2d');
const erreurEl=document.getElementById('erreur');
function montrerErreur(e){erreurEl.textContent='Erreur page/API : '+(e&&e.message?e.message:e);}
async function reglages(obj){
 const r=await fetch('/api/reglages',{method:'POST',
  headers:{'Content-Type':'application/json'},body:JSON.stringify(obj)});
 if(!r.ok)throw new Error('POST /api/reglages HTTP '+r.status);
 erreurEl.textContent=''; return r.json();}
document.getElementById('avance').onchange=e=>reglages({avance_max_cm:+e.target.value});
document.getElementById('pause').onclick=async e=>{
 try{const r=await (await fetch('/api/etat')).json();
  await reglages({pause:!r.pause});await maj();}catch(err){montrerErreur(err);}};
document.getElementById('sauver').onclick=async()=>{
 try{await reglages({enregistrer:true});await maj();}catch(err){montrerErreur(err);}};
document.getElementById('reset').onclick=async()=>{
 if(!confirm('Effacer la carte et recommencer ? Replace le robot au point de depart, cap de depart.'))return;
 try{await reglages({reinitialiser:true});await maj();}catch(err){montrerErreur(err);}};
async function maj(){
 try{
  const rep=await fetch('/api/etat');
  if(!rep.ok)throw new Error('GET /api/etat HTTP '+rep.status);
  const d=await rep.json(); erreurEl.textContent='';
  document.getElementById('etat').textContent=d.etat+' · cycle '+d.cycle;
  document.getElementById('stats').textContent=
   d.statistiques.surface_libre_m2+' m² libres · scans reçus '+d.scans_recus+
   ' · intégrés '+d.scans_integres+' · ignorés '+d.scans_ignores+
   ' · cases affichées '+d.statistiques.cases_affichees+
   ' (provisoires '+d.statistiques.cases_provisoires+') · epoch '+d.epoch_carte;
  document.getElementById('diagnostic').textContent=d.diagnostic||'';
  document.getElementById('pose').textContent='x '+d.pose.x+' cm · y '+d.pose.y+
   ' cm · cap '+d.pose.theta+'°';
  document.getElementById('pause').textContent=d.pause?'Reprendre':'Pause';
  document.getElementById('capteurs').textContent=
   'état '+d.nav_etat+' · avant '+d.capteurs.avant_cm+' cm · bas '+
   d.capteurs.bas+' cm · arrière '+d.capteurs.arriere+
   ' cm · ligne '+d.capteurs.ligne+' · gyro '+d.capteurs.gyro_deg+
   '° · drift '+d.capteurs.drift_deg+'° · accel '+
   (d.capteurs.accel_disponible?JSON.stringify(d.capteurs.accel):'non exposé');
  document.getElementById('journal').textContent=
   (d.journal||[]).map(j=>JSON.stringify(j)).join('\n');
  ctx.fillStyle='#0b1220';ctx.fillRect(0,0,cv.width,cv.height);
  const t=d.taille_case_cm;
  let iMin=Math.floor(d.pose.x/t)-30,iMax=Math.floor(d.pose.x/t)+30;
  let jMin=Math.floor(d.pose.y/t)-30,jMax=Math.floor(d.pose.y/t)+30;
  for(const [i,j] of d.cases){iMin=Math.min(iMin,i);iMax=Math.max(iMax,i);
   jMin=Math.min(jMin,j);jMax=Math.max(jMax,j);}
  const marge=4;iMin-=marge;iMax+=marge;jMin-=marge;jMax+=marge;
  const e=Math.min(cv.width/((iMax-iMin+1)*t),cv.height/((jMax-jMin+1)*t));
  const X=x=>(x-iMin*t)*e, Y=y=>cv.height-(y-jMin*t)*e;
  for(const [i,j,v] of d.cases){
   ctx.fillStyle=v===2?'#ef4444':v===4?'#fca5a5':v===3?'#93c5fd':'#f8fafc';
   ctx.fillRect(X(i*t),Y((j+1)*t),Math.ceil(t*e),Math.ceil(t*e));}
  // Murs droits soutenus par les cases : rectangles pleins, pas de traits.
  ctx.fillStyle='#b91c1c';
  for(const s of d.segments){ if(!s.dominante)continue;
   const x1=X(Math.min(s.x1,s.x2)-t/2),x2=X(Math.max(s.x1,s.x2)+t/2);
   const y1=Y(Math.max(s.y1,s.y2)+t/2),y2=Y(Math.min(s.y1,s.y2)-t/2);
   ctx.fillRect(x1,y1,Math.max(2,x2-x1),Math.max(2,y2-y1));}
  // Robot : triangle plein dans la direction du cap.
  const rx=X(d.pose.x),ry=Y(d.pose.y),a=d.pose.theta*Math.PI/180;
  ctx.fillStyle='#f59e0b';ctx.beginPath();
  ctx.moveTo(rx+14*Math.cos(a),ry-14*Math.sin(a));
  ctx.lineTo(rx+9*Math.cos(a+2.5),ry-9*Math.sin(a+2.5));
  ctx.lineTo(rx+9*Math.cos(a-2.5),ry-9*Math.sin(a-2.5));
  ctx.closePath();ctx.fill();
  if(d.en_attente_premier_scan||!d.cases.length){
   ctx.fillStyle='#fbbf24';ctx.font='bold 20px system-ui';
   ctx.textAlign='center';
   ctx.fillText('Nouvelle carte : en attente du premier scan',cv.width/2,40);
   ctx.font='14px system-ui';ctx.fillStyle='#e5e7eb';
   ctx.fillText('Robot au point de départ, cap de départ, puis bouton B',cv.width/2,64);}
 }catch(e){montrerErreur(e);}
}
maj();setInterval(maj,700);
</script></body></html>
"""


def creer_serveur_http(robot, port=PORT_HTTP):
    class Gestionnaire(BaseHTTPRequestHandler):
        def log_message(self, *args):
            pass

        def _json(self, obj, code=200):
            corps = json.dumps(obj).encode("utf-8")
            self.send_response(code)
            self.send_header("Content-Type", "application/json; charset=utf-8")
            self.send_header("Content-Length", str(len(corps)))
            self.end_headers()
            self.wfile.write(corps)

        def do_GET(self):
            if self.path in ("/", "/index.html"):
                corps = PAGE_HTML.encode("utf-8")
                self.send_response(200)
                self.send_header("Content-Type", "text/html; charset=utf-8")
                self.send_header("Content-Length", str(len(corps)))
                self.end_headers()
                self.wfile.write(corps)
            elif self.path == "/api/etat":
                self._json(robot.etat_web())
            else:
                self._json({"erreur": "introuvable"}, 404)

        def do_POST(self):
            if self.path != "/api/reglages":
                self._json({"erreur": "introuvable"}, 404)
                return
            try:
                longueur = int(self.headers.get("Content-Length", 0))
                reg = json.loads(self.rfile.read(longueur) or b"{}")
            except Exception:
                self._json({"erreur": "JSON invalide"}, 400)
                return
            with robot.verrou:
                if "pause" in reg:
                    robot.pause = bool(reg["pause"])
                if "avance_max_cm" in reg:
                    robot.avance_max_cm = max(
                        20.0, min(60.0, float(reg["avance_max_cm"])))
                if reg.get("enregistrer"):
                    robot.carte.enregistrer(robot.fichier_carte)
                if reg.get("reinitialiser"):
                    robot.reinitialiser_carte(source="page_web")
            self._json({"ok": True})

    return ThreadingHTTPServer(("0.0.0.0", port), Gestionnaire)


def main():
    parser = argparse.ArgumentParser(
        description="Serveur PC cartographie mBot2 (port robot 5001)")
    parser.add_argument("--case", type=float, default=2.0,
                        help="taille de case en cm (defaut 2, 1 possible)")
    parser.add_argument("--port", type=int, default=PORT_ROBOT)
    parser.add_argument("--http-port", type=int, default=PORT_HTTP)
    parser.add_argument("--avance-max", type=float, default=40.0,
                        help="avance franche maximale en cm (defaut 40)")
    parser.add_argument("--charger", action="store_true",
                        help="charger carte_chambre.json existante")
    args = parser.parse_args()
    robot = Mbot(taille_case=args.case, port=args.port,
                 avance_max_cm=args.avance_max)
    if args.charger and os.path.exists(FICHIER_CARTE):
        robot.carte.lire()
        print("Carte chargee :", FICHIER_CARTE,
              robot.carte.statistiques())
    http = creer_serveur_http(robot, args.http_port)
    fil = threading.Thread(target=http.serve_forever, daemon=True)
    fil.start()
    print("Page carte : http://localhost:%d" % args.http_port)
    try:
        robot.servir()
    except KeyboardInterrupt:
        print("\nArret du serveur PC, carte enregistree.")
        try:
            robot.carte.enregistrer(robot.fichier_carte)
        except Exception:
            pass
        robot.communication.fermer()
        http.shutdown()


if __name__ == "__main__":
    main()
