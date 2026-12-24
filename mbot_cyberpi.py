# -*- coding: utf-8 -*-
"""
mBot2 / CyberPi - cartographie de chambre (base : programmes du cousin).

A UTILISER AVEC serveur_pc.py (PC), port 5001.
Protocole conserve du cousin : un message JSON par ligne
    {"id": int, "type": str, "donnees": ..., "ack": bool}
Types : "affiche", "capteurs", "result_act", "consigne" {"cons":..., "val":...},
        "ack" (donnees = "OK").

AVANT DE TELEVERSER : remplir les 3 lignes ci-dessous (Wi-Fi de la maison
et adresse IP du PC sur le meme reseau). Ne jamais partager ce fichier
une fois le mot de passe rempli.

Corrections par rapport a la version d'origine :
- buffer de reception PERSISTANT : deux messages colles dans un seul
  recv() ne sont plus perdus, un message coupe en deux est reassemble.
- aucun blocage infini : Wi-Fi, PC, servo, rotation, avance ont tous un
  timeout ; les erreurs s'affichent sur l'ecran et le robot reessaie
  au lieu de planter ou de s'eteindre.
- scan 20..160 degres = 141 mesures (comme l'original), mais le servo
  alterne le sens a chaque scan (20->160 puis 160->20) : plus de retour
  a vide, et stabilisation 0,025 s au lieu de 0,1 s par pas.
- rotation : tolerance 2 degres (l'original exigeait 0 degre pile,
  ce qui pouvait boucler tres longtemps), vitesse bornee avec minimum.
- avance : vitesse bornee avec minimum, timeout, arret si obstacle
  devant, unites en cm partout et coherentes.
- "result_act" renvoie maintenant un dictionnaire de mesures reelles
  (encodeurs, gyro, drift...) en plus de l'id de la consigne ; le PC
  accepte aussi l'ancien format (juste l'id).
- correction du test reel du 2026-12-23 : recul securise par le
  capteur arriere, arret sur vide capteur bas, rotation encodeurs
  differentielle renvoyee au PC pour distinguer rotation commandee,
  rotation gyro et derive, scan_id anti-doublon, accelerometre lu si
  l'API CyberPi l'expose (sinon accel_disponible=False, honnete),
  stop terminal : le robot attend le bouton B au lieu de se
  reconnecter en boucle.
- aucun pickle, aucun mot de passe / IP en dur dans ce fichier livre.
"""
import math
import socket
import time

try:
    import ujson as json
except ImportError:  # PC, pour les tests
    import json

# ----------------------------------------------------------------------
# A REMPLIR PAR PIERRE (ne pas partager le fichier ensuite)
# ----------------------------------------------------------------------
NOM_WIFI = "A_REMPLIR"
MOT_DE_PASSE_WIFI = "A_REMPLIR"
IP_PC = "A_REMPLIR"          # ex. l'adresse du PC sur le reseau local
PORT_PC = 5001               # port du cousin, ne pas changer

# ----------------------------------------------------------------------
# Reglages (unites : cm, degres, secondes)
# ----------------------------------------------------------------------
SERVO_MIN = 20               # scan : 20..160 inclus = 141 mesures
SERVO_MAX = 160
SERVO_CENTRE = 90            # 90 = droit devant
SERVO_LATERAL = 30           # mesure laterale droite pendant l'avance
STAB_SCAN_S = 0.025          # stabilisation par pas de 1 degre
TIMEOUT_SERVO_S = 0.7        # attente max d'arrivee du servo
DIAMETRE_ROUE_CM = 6.45      # circonference ~20,26 cm (valeur du cousin)
CIRCONFERENCE_CM = math.pi * DIAMETRE_ROUE_CM
ECART_ROUES_CM = 12.0
DISTANCE_OBSTACLE_CM = 14.0  # arret avance si obstacle devant plus pres
VITESSE_AVANCE_MAX = 55
VITESSE_AVANCE_MIN = 24      # en dessous le robot cale / derape
VITESSE_TOURNE_MAX = 45
VITESSE_TOURNE_MIN = 18
TOLERANCE_TOURNE_DEG = 2.0


class ErreurCommunication(Exception):
    pass


class ArretDemande(Exception):
    pass


# ----------------------------------------------------------------------
# Materiel : imports CyberPi, avec repli inerte pour pouvoir compiler /
# tester le protocole sur PC. Sur le robot, les vrais modules existent.
# ----------------------------------------------------------------------
try:
    from cyberpi import *  # noqa: F401,F403  (console, controller, wifi,
    #                                        get_yaw, reset_yaw, event, restart)
    import mbot2
    import mbuild
    SUR_ROBOT = True
except Exception:
    SUR_ROBOT = False

    class _Inerte(object):
        def __getattr__(self, nom):
            def _rien(*a, **k):
                return 0
            return _rien

    console = _Inerte()
    controller = _Inerte()
    wifi = _Inerte()
    mbot2 = _Inerte()
    mbuild = _Inerte()

    def get_yaw():
        return 0.0

    def reset_yaw():
        pass

    def restart():
        pass

    class _Event(object):
        def is_press(self, bouton):
            def deco(fn):
                return fn
            return deco

        def start(self, fn):
            return fn

    event = _Event()


def afficher(texte):
    """Affiche sans jamais planter (ecran plein, module absent...)."""
    try:
        console.println(str(texte)[:60])
    except Exception:
        pass
    print(texte)


def _normaliser_angle(angle):
    while angle > 180:
        angle -= 360
    while angle <= -180:
        angle += 360
    return angle


class Capteurs(object):
    """Capteurs du mBot2 (meme role que dans le programme du cousin)."""

    def __init__(self):
        self.sens_scan = 1       # +1 : 20->160, -1 : 160->20
        try:
            mbuild.quad_rgb_sensor.off_led(1)
        except Exception:
            pass

    def bouton_a(self):
        try:
            return bool(controller.is_press('a'))
        except Exception:
            return False

    def bouton_b(self):
        try:
            return bool(controller.is_press('b'))
        except Exception:
            return False

    def distance_arriere(self):
        """Ultrason arriere, en cm. -1 si mesure invalide."""
        try:
            d = float(mbuild.ultrasonic2.get(1))
        except Exception:
            return -1.0
        return d if 0 < d < 400 else -1.0

    def distance_bas(self):
        """Capteur de distance vers le bas (vide / bord), en cm."""
        try:
            d = float(mbuild.ranging_sensor.get(1))
        except Exception:
            return -1.0
        return d if 0 <= d < 400 else -1.0

    def _lire_distance_avant(self):
        try:
            d = float(mbuild.ranging_sensor.get(2))
        except Exception:
            return -1.0
        if d <= 0 or d > 400:
            return -1.0
        return round(d, 1)

    def aller_servo(self, angle, timeout=TIMEOUT_SERVO_S):
        """Deplace le servo sans jamais attendre indefiniment."""
        angle = max(0, min(180, int(angle)))
        try:
            mbot2.servo_set(angle, 3)
        except Exception:
            return False
        debut = time.time()
        while time.time() - debut < timeout:
            try:
                if abs(mbot2.servo_get(3) - angle) <= 1:
                    return True
            except Exception:
                return False
            time.sleep(0.01)
        return False  # timeout : on continue, la mesure sera peut-etre fausse

    def distance(self, angle):
        """Distance (cm) dans la direction du servo, avec timeout."""
        self.aller_servo(angle)
        time.sleep(0.03)
        return self._lire_distance_avant()

    def scan_distance(self):
        """141 mesures, servo 20..160 degres.

        La liste renvoyee est TOUJOURS dans l'ordre 20, 21, ..., 160
        (le PC n'a pas a connaitre le sens physique du balayage), mais
        physiquement on alterne : 20->160 puis 160->20, donc le servo
        ne refait jamais le trajet a vide entre deux scans.
        Duree typique : 141 x 0,025 s = ~3,5 s (contre ~14 s avant).
        """
        mesures = [-1.0] * (SERVO_MAX - SERVO_MIN + 1)
        if self.sens_scan > 0:
            angles = range(SERVO_MIN, SERVO_MAX + 1)
        else:
            angles = range(SERVO_MAX, SERVO_MIN - 1, -1)
        premier = True
        for angle in angles:
            if premier:
                self.aller_servo(angle, timeout=1.2)
                premier = False
            else:
                try:
                    mbot2.servo_add(self.sens_scan, 3)
                except Exception:
                    self.aller_servo(angle)
            time.sleep(STAB_SCAN_S)
            mesures[angle - SERVO_MIN] = self._lire_distance_avant()
        self.sens_scan = -self.sens_scan
        return mesures

    def rotation(self):
        """Cap gyro en degres, positif = tourne a gauche (sens trigo),
        comme le "tourne" du cousin (angle = -get_yaw())."""
        try:
            return _normaliser_angle(-float(get_yaw()))
        except Exception:
            return 0.0

    def etat_ligne(self):
        try:
            mbuild.quad_rgb_sensor.set_led('white', 1)
            etat = mbuild.quad_rgb_sensor.get_line_sta(1)
            mbuild.quad_rgb_sensor.off_led(1)
            return etat
        except Exception:
            return -1

    def acceleration(self):
        """Accelerometre si l'API CyberPi l'expose, sinon None.

        Le nom exact n'est pas dans le code du cousin et n'a pas pu
        etre verifie dans la doc publique : on sonde defensivement
        les noms plausibles dans l'espace cyberpi importe, sans
        jamais planter. Si rien ne repond, le PC recoit
        accel_disponible=False et n'invente aucune mesure.
        Renvoie {x, y, z, norme, choc} ou None.
        """
        for nom in ("get_acceleration", "get_accel", "acceleration"):
            fn = globals().get(nom)
            if fn is None:
                continue
            try:
                brut = fn()
            except Exception:
                continue
            try:
                if isinstance(brut, dict):
                    x = float(brut.get("x", 0))
                    y = float(brut.get("y", 0))
                    z = float(brut.get("z", 0))
                else:
                    x, y, z = (float(brut[0]), float(brut[1]),
                               float(brut[2]))
            except Exception:
                continue
            norme = math.sqrt(x * x + y * y + z * z)
            # Echelle inconnue (g ou m/s2) : choc = ecart franc a la
            # gravite attendue dans l'une ou l'autre echelle.
            choc = abs(norme - 1.0) > 0.45 and abs(norme - 9.81) > 4.0
            return {"x": round(x, 3), "y": round(y, 3),
                    "z": round(z, 3), "norme": round(norme, 3),
                    "choc": bool(choc)}
        return None


class Communication(object):
    """TCP vers le PC, protocole du cousin, buffer persistant."""

    def __init__(self):
        self.id_utilises = 0
        self.sock = None
        self._buffer = ""        # PERSISTANT entre deux recevoir()
        self._en_attente = []    # messages recus pendant une attente d'ack

    def connecter_wifi(self, essais=6):
        for essai in range(essais):
            try:
                if wifi.is_connected():
                    afficher("Wi-Fi OK")
                    return True
            except Exception:
                pass
            afficher("Wi-Fi... essai %d" % (essai + 1))
            try:
                wifi.connect(NOM_WIFI, MOT_DE_PASSE_WIFI)
            except Exception as e:
                afficher("Wi-Fi erreur: %s" % e)
            debut = time.time()
            while time.time() - debut < 15:
                try:
                    if wifi.is_connected():
                        afficher("Wi-Fi OK")
                        return True
                except Exception:
                    break
                time.sleep(0.2)
        afficher("Wi-Fi KO: verifier nom/mot de passe")
        return False

    def connecter(self, essais=8):
        """Se (re)connecte au PC. Renvoie True/False, ne plante pas."""
        self.deconnecter()
        for essai in range(essais):
            if not self.connecter_wifi(essais=2):
                time.sleep(2)
                continue
            try:
                afficher("PC %s:%d essai %d" % (IP_PC, PORT_PC, essai + 1))
                self.sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
                self.sock.settimeout(5)
                self.sock.connect((IP_PC, PORT_PC))
                self.sock.settimeout(None)
                self._buffer = ""
                self._en_attente = []
                afficher("PC connecte")
                return True
            except Exception as e:
                afficher("PC injoignable: %s" % e)
                self.deconnecter()
                time.sleep(2)
        return False

    def deconnecter(self):
        if self.sock is not None:
            try:
                self.sock.close()
            except Exception:
                pass
            self.sock = None

    def nouvel_id(self):
        self.id_utilises += 1
        return self.id_utilises

    def creer_message(self, id_msg, type_msg, donnees, ack):
        texte = json.dumps({"id": id_msg, "type": type_msg,
                            "donnees": donnees, "ack": bool(ack)})
        return (id_msg, texte)

    def envoyer(self, message):
        if self.sock is None:
            raise ErreurCommunication("pas connecte")
        try:
            self.sock.sendall((message + "\n").encode('utf-8'))
        except Exception as e:
            raise ErreurCommunication("envoi: %s" % e)

    def _lire_ligne(self, timeout):
        """Une ligne complete depuis le buffer persistant.

        Les octets en trop (message suivant colle) RESTENT dans le
        buffer pour l'appel suivant : c'etait le bug d'origine.
        """
        debut = time.time()
        while "\n" not in self._buffer:
            restant = timeout - (time.time() - debut)
            if restant <= 0:
                raise ErreurCommunication("timeout reception")
            self.sock.settimeout(min(restant, 2.0))
            try:
                morceau = self.sock.recv(4096)
            except Exception as e:
                if time.time() - debut >= timeout:
                    raise ErreurCommunication("timeout reception")
                raise ErreurCommunication("reception: %s" % e)
            if not morceau:
                raise ErreurCommunication("connexion fermee par le PC")
            self._buffer += morceau.decode('utf-8', 'ignore')
            if len(self._buffer) > 65536:
                self._buffer = ""
                raise ErreurCommunication("buffer trop grand, purge")
        ligne, self._buffer = self._buffer.split("\n", 1)
        return ligne.strip()

    def recevoir(self, timeout=90):
        """Prochain message utile ; repond aux ack demandes au passage."""
        if self._en_attente:
            return self._en_attente.pop(0)
        while True:
            ligne = self._lire_ligne(timeout)
            if not ligne:
                continue
            try:
                donnees = json.loads(ligne)
            except Exception:
                afficher("Message illisible ignore")
                continue
            if not isinstance(donnees, dict) or "type" not in donnees:
                continue
            if donnees.get("id", 0) > self.id_utilises:
                self.id_utilises = donnees["id"]
            if donnees.get("ack"):
                self.envoyer(self.creer_message(
                    donnees.get("id", 0), "ack", "OK", False)[1])
            if donnees["type"] == "ack":
                continue  # ack orphelin : on attend le vrai message
            return donnees

    def envoyer_avec_ack(self, message, timeout=4, retransmissions=3):
        """Envoie et attend l'ack du meme id, borne dans le temps.

        Un message utile recu pendant l'attente n'est pas perdu :
        il part dans la file _en_attente pour recevoir().
        """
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


class Mbot(object):
    """Robot : avance encodeurs+gyro+mur, tourne gyro, boutons, ligne."""

    def __init__(self):
        self.capteurs = Capteurs()
        self.com = Communication()
        self.correction = 1.0     # correction distance (arriere), cousin
        self.angle_filtre = 0.0
        self.drift = 0.0          # derive gyro estimee, degres
        self.d_laterale_moy = 0.0
        self.dernier_resultat = {}
        self.scan_id = 0
        self.session_compteur = 0
        self.session_id = "session-0"
        try:
            console.set_font(12)
        except Exception:
            pass
        afficher('Bonjour')

    def nouvelle_session(self):
        # Nouvelle session a chaque depart : le PC distingue un
        # redemarrage robot (scan_id repart a 1) d'un doublon.
        self.session_compteur += 1
        self.scan_id = 0
        try:
            self.session_id = "%d-%d" % (
                int(time.time()), self.session_compteur)
        except Exception:
            self.session_id = "session-%d" % self.session_compteur
        try:
            reset_yaw()
        except Exception:
            pass
        self.drift = 0.0

    def demarrer(self):
        self.nouvelle_session()
        afficher("Bouton B pour partir")
        while not self.capteurs.bouton_b():
            time.sleep(0.02)
        try:
            reset_yaw()
        except Exception:
            pass
        self.drift = 0.0
        afficher("Depart !")

    def _verifier_bouton_a(self):
        if self.capteurs.bouton_a():
            self.stopper()
            raise ArretDemande()

    def stopper(self):
        try:
            mbot2.EM_stop("all")
        except Exception:
            pass

    def exe_consigne(self, consigne, valeur):
        debut = time.time()
        resultat = {"cons": consigne, "val": valeur, "ok": False,
                    "raison": "inconnue"}
        try:
            if consigne == "avance":
                resultat.update(self.avancer(float(valeur)))
            elif consigne == "tourne":
                resultat.update(self.tourner(float(valeur)))
            elif consigne in ("stop", "rien"):
                self.stopper()
                resultat.update({"ok": True, "raison": "stop"})
            else:
                resultat["raison"] = "consigne inconnue"
        except ArretDemande:
            raise
        except Exception as e:
            self.stopper()
            resultat["raison"] = "erreur: %s" % e
            afficher(resultat["raison"])
        resultat["duree_s"] = round(time.time() - debut, 2)
        resultat["gyro_deg"] = round(self.capteurs.rotation(), 1)
        resultat["drift_deg"] = round(self.drift, 2)
        resultat["ligne"] = self.capteurs.etat_ligne()
        resultat["bas"] = self.capteurs.distance_bas()
        resultat["arriere"] = self.capteurs.distance_arriere()
        accel = self.capteurs.acceleration()
        resultat["accel"] = accel
        resultat["accel_disponible"] = accel is not None
        self.dernier_resultat = resultat
        return resultat

    def avancer(self, distance_cm):
        """Avance de distance_cm (cm, peut etre negatif = reculer).

        Encodeurs EM1/EM2 pour la distance, gyro + drift pour garder
        le cap, distance laterale droite pour ne pas frotter un mur,
        distance arriere pour recalibrer la correction (comme le
        cousin), arret si obstacle devant, timeout global.
        """
        signe = 1 if distance_cm >= 0 else -1
        cible = abs(distance_cm) * self.correction
        mbot2.EM_reset_angle("EM1")
        mbot2.EM_reset_angle("EM2")
        d_arriere_depart = self.capteurs.distance_arriere()
        yaw_depart = self.capteurs.rotation()
        self.angle_filtre = 0.0
        laterales = []
        timeout = min(25.0, 4.0 + cible / 3.0)
        debut = time.time()
        raison = "ok"
        d_moy = 0.0
        dernier_controle_avant = 0.0
        self.capteurs.aller_servo(SERVO_LATERAL)
        while True:
            self._verifier_bouton_a()
            if time.time() - debut > timeout:
                raison = "timeout"
                break
            em1 = mbot2.EM_get_angle("EM1")
            em2 = mbot2.EM_get_angle("EM2")
            angle_g = em1
            angle_d = -em2
            d_gauche = (angle_g / 360.0) * CIRCONFERENCE_CM
            d_droite = (angle_d / 360.0) * CIRCONFERENCE_CM
            d_moy = (d_gauche + d_droite) / 2.0 * signe
            if d_moy >= cible:
                break
            if time.time() - dernier_controle_avant > 0.45:
                dernier_controle_avant = time.time()
                # Capteur bas : vide/bord, dans les deux sens.
                d_bas = self.capteurs.distance_bas()
                if d_bas > 12.0:
                    raison = "vide capteur bas %.0f cm" % d_bas
                    break
                if signe > 0:
                    d_avant = self.capteurs.distance(SERVO_CENTRE)
                    self.capteurs.aller_servo(SERVO_LATERAL)
                    if 0 < d_avant < DISTANCE_OBSTACLE_CM:
                        raison = "obstacle devant %.0f cm" % d_avant
                        break
                else:
                    # Recul d'evasion : le capteur arriere garde la
                    # marge, jamais de recul aveugle dans un mur.
                    d_arriere = self.capteurs.distance_arriere()
                    if 0 < d_arriere < DISTANCE_OBSTACLE_CM:
                        raison = "obstacle derriere %.0f cm" % d_arriere
                        break
            rotation_encodeurs = math.degrees(
                (d_droite - d_gauche) / ECART_ROUES_CM) * signe
            rotation_gyro = _normaliser_angle(
                self.capteurs.rotation() - yaw_depart)
            erreur_gyro = rotation_gyro - rotation_encodeurs
            if abs(angle_g - angle_d) < 100:
                self.drift += 0.03 * (erreur_gyro - self.drift)
                self.drift = max(-15.0, min(15.0, self.drift))
            angle_corrige = rotation_gyro - self.drift
            self.angle_filtre = self.angle_filtre * 0.8 + angle_corrige * 0.2
            restant = cible - d_moy
            vitesse = min(VITESSE_AVANCE_MAX,
                          max(VITESSE_AVANCE_MIN, 22 + restant * 1.6))
            correction_cap = max(-14.0, min(14.0, 0.8 * self.angle_filtre))
            d_lat = self.capteurs._lire_distance_avant()
            correction_mur = 0.0
            if 4 < d_lat < 120:
                laterales.append(d_lat)
                if self.d_laterale_moy > 0 and \
                        abs(d_lat - self.d_laterale_moy) < 6:
                    correction_mur = max(-12.0, min(12.0,
                        2.0 * (self.d_laterale_moy - d_lat)))
            vitesse_g = signe * vitesse + correction_cap - correction_mur
            vitesse_d = -(signe * vitesse - correction_cap) - correction_mur
            mbot2.drive_speed(
                max(-70, min(70, vitesse_g)),
                max(-70, min(70, vitesse_d)))
            time.sleep(0.02)
        self.stopper()
        d_arriere_fin = self.capteurs.distance_arriere()
        d_arriere_reelle = -1.0
        if d_arriere_depart > 0 and d_arriere_fin > 0:
            d_arriere_reelle = (d_arriere_fin - d_arriere_depart) * signe
            if signe > 0 and 0.7 * distance_cm < d_arriere_reelle \
                    < 1.3 * distance_cm and d_arriere_reelle > 1:
                erreur = distance_cm / d_arriere_reelle
                self.correction = max(0.7, min(1.3,
                    self.correction * 0.95 + erreur * 0.05))
        if laterales:
            triees = sorted(laterales)
            self.d_laterale_moy = triees[len(triees) // 2]
        try:
            d_gauche = (mbot2.EM_get_angle("EM1") / 360.0) * \
                CIRCONFERENCE_CM
            d_droite = (-mbot2.EM_get_angle("EM2") / 360.0) * \
                CIRCONFERENCE_CM
            rotation_enc = math.degrees(
                (d_droite - d_gauche) / ECART_ROUES_CM) * signe
        except Exception:
            d_gauche = d_droite = rotation_enc = 0.0
        return {
            "ok": raison == "ok",
            "raison": raison,
            "distance_encodeurs_cm": round(d_moy, 1),
            "distance_gauche_cm": round(d_gauche * signe, 1),
            "distance_droite_cm": round(d_droite * signe, 1),
            "rotation_encodeurs_deg": round(rotation_enc, 1),
            "angle_gyro_deg": round(_normaliser_angle(
                self.capteurs.rotation() - yaw_depart), 1),
            "distance_arriere_cm": round(d_arriere_reelle, 1),
            "correction": round(self.correction, 3),
        }

    def tourner(self, cible_deg):
        """Tourne de cible_deg (positif = gauche), gyro, tolerance 2 deg.

        Renvoie aussi la rotation differentielle des encodeurs :
        gyro - encodeurs = patinage/derive, visible dans le journal PC.
        """
        depart = self.capteurs.rotation()
        try:
            mbot2.EM_reset_angle("EM1")
            mbot2.EM_reset_angle("EM2")
        except Exception:
            pass
        timeout = min(12.0, 3.0 + abs(cible_deg) / 25.0)
        debut = time.time()
        raison = "ok"
        tourne = 0.0
        while True:
            self._verifier_bouton_a()
            tourne = _normaliser_angle(self.capteurs.rotation() - depart)
            erreur = _normaliser_angle(cible_deg - tourne)
            if abs(erreur) <= TOLERANCE_TOURNE_DEG:
                break
            if time.time() - debut > timeout:
                raison = "timeout rotation"
                break
            vitesse = min(VITESSE_TOURNE_MAX,
                          max(VITESSE_TOURNE_MIN, abs(erreur) * 1.2))
            if erreur > 0:
                mbot2.drive_speed(vitesse, vitesse)
            else:
                mbot2.drive_speed(-vitesse, -vitesse)
            time.sleep(0.02)
        self.stopper()
        tourne = _normaliser_angle(self.capteurs.rotation() - depart)
        try:
            d_gauche = (mbot2.EM_get_angle("EM1") / 360.0) * \
                CIRCONFERENCE_CM
            d_droite = (-mbot2.EM_get_angle("EM2") / 360.0) * \
                CIRCONFERENCE_CM
            rotation_enc = math.degrees(
                (d_droite - d_gauche) / ECART_ROUES_CM)
        except Exception:
            rotation_enc = 0.0
        return {
            "ok": raison == "ok",
            "raison": raison,
            "angle_tourne_deg": round(tourne, 1),
            "angle_gyro_deg": round(tourne, 1),
            "rotation_encodeurs_deg": round(rotation_enc, 1),
            "ecart_gyro_encodeurs_deg": round(
                tourne - rotation_enc, 1),
        }

    def envoyer_capteurs(self):
        self.scan_id += 1
        accel = self.capteurs.acceleration()
        donnees = {
            "session_id": self.session_id,
            "scan_id": self.scan_id,
            "avant": self.capteurs.scan_distance(),   # 141 mesures, cm
            "bas": self.capteurs.distance_bas(),
            "arriere": self.capteurs.distance_arriere(),
            "ligne": self.capteurs.etat_ligne(),
            "gyro_deg": round(self.capteurs.rotation(), 1),
            "drift_deg": round(self.drift, 2),
            "accel": accel,
            "accel_disponible": accel is not None,
        }
        message = self.com.creer_message(
            self.com.nouvel_id(), "capteurs", donnees, True)
        self.com.envoyer_avec_ack(message)

    def boucle(self):
        """Ne s'arrete que sur bouton A (restart) ; sinon reessaie."""
        self.demarrer()
        while True:
            try:
                if not self.com.connecter():
                    afficher("PC toujours absent, nouvel essai dans 5 s")
                    time.sleep(5)
                    continue
                try:
                    donnees = self.com.recevoir(timeout=20)
                    if donnees["type"] == "affiche":
                        afficher(donnees["donnees"])
                    else:
                        self.com._en_attente.insert(0, donnees)
                except ErreurCommunication as e:
                    afficher("Pas de bonjour PC: %s" % e)
                self.envoyer_capteurs()
                while True:
                    donnees = self.com.recevoir(timeout=180)
                    if donnees["type"] == "affiche":
                        afficher(donnees["donnees"])
                        continue
                    if donnees["type"] != "consigne":
                        continue
                    cons = donnees["donnees"].get("cons")
                    val = donnees["donnees"].get("val", 0)
                    resultat = self.exe_consigne(cons, val)
                    payload = dict(resultat)
                    payload["id_consigne"] = donnees["id"]
                    payload["session_id"] = self.session_id
                    payload["epoch_carte"] = donnees["donnees"].get(
                        "epoch_carte")
                    message = self.com.creer_message(
                        self.com.nouvel_id(), "result_act", payload, True)
                    self.com.envoyer_avec_ack(message)
                    if cons == "stop":
                        # Stop terminal propre : on n'envoie pas un
                        # nouveau scan et on ne se reconnecte pas en
                        # boucle. Bouton B = nouvelle session.
                        afficher("Termine. Bouton B pour repartir")
                        while not self.capteurs.bouton_b():
                            self._verifier_bouton_a()
                            time.sleep(0.05)
                        afficher("Nouvelle session")
                        self.nouvelle_session()
                        break
                    self.envoyer_capteurs()
            except ArretDemande:
                self.stopper()
                afficher("Arret bouton A")
                raise
            except ErreurCommunication as e:
                self.stopper()
                afficher("Lien PC perdu: %s" % e)
                afficher("Reconnexion...")
                time.sleep(2)
            except Exception as e:
                self.stopper()
                afficher("Erreur: %s" % e)
                time.sleep(2)


robot = Mbot() if SUR_ROBOT else None


@event.is_press('a')
def redemarrer():
    # Bouton A : stop immediat + redemarrage (comme le cousin).
    try:
        mbot2.EM_stop('all')
    except Exception:
        pass
    restart()


@event.start
def on_start():
    if robot is not None:
        robot.boucle()
