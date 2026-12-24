#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Tests deterministes Nouvelle carte / sessions / evasion / chaise.

Lancer : python3 test_nouvelle_carte.py
Sortie 0 si tout passe. Aucun robot reel, aucun reseau externe
(HTTP seulement sur 127.0.0.1, port ephemere).
"""
import importlib.util
import json
import math
import os
import tempfile
import threading
import urllib.request

ICI = os.path.dirname(os.path.abspath(__file__))
spec = importlib.util.spec_from_file_location(
    "serveur_pc", os.path.join(ICI, "serveur_pc.py"))
srv = importlib.util.module_from_spec(spec)
spec.loader.exec_module(srv)


def scan_mur(dist=170.0):
    """Mur plan devant a dist cm (capteur a 7 cm du centre)."""
    out = []
    for k in range(141):
        a = math.radians((20 + k) - 90)
        d = (dist - 7.0) / math.cos(a) if abs(math.cos(a)) > 0.2 else 300.0
        out.append(round(min(d, 300.0), 1))
    return out


def scan_piece(x, y, theta, chaise=(30.0, 30.0)):
    """Piece 300x240 centree origine, pied de chaise = disque r=3 cm."""
    out = []
    cx = x + 7.0 * math.cos(math.radians(theta))
    cy = y + 7.0 * math.sin(math.radians(theta))
    for k in range(141):
        ang = math.radians(theta + (20 + k) - 90)
        ux, uy = math.cos(ang), math.sin(ang)
        d = 400.0
        for bord, u, c in ((150.0, ux, cx), (-150.0, ux, cx),
                           (120.0, uy, cy), (-120.0, uy, cy)):
            if abs(u) > 1e-6:
                t = (bord - c) / u
                if t > 0:
                    d = min(d, t)
        # Pied de chaise : intersection rayon/disque.
        ox, oy = chaise[0] - cx, chaise[1] - cy
        proj = ox * ux + oy * uy
        if proj > 0:
            perp2 = ox * ox + oy * oy - proj * proj
            if perp2 < 9.0:
                d = min(d, proj - math.sqrt(9.0 - perp2))
        out.append(round(min(d, 300.0), 1))
    return out


def nourrir(robot, scan_id=None, session=None, mesures=None, gyro=0.0):
    donnees = {"avant": mesures or scan_mur(), "bas": 3.8,
               "arriere": 114.8, "ligne": 0, "gyro_deg": gyro,
               "drift_deg": 0.0}
    if scan_id is not None:
        donnees["scan_id"] = scan_id
    if session is not None:
        donnees["session_id"] = session
    with robot.verrou:
        robot.capteurs.maj(donnees)
        robot.cycle += 1
        return robot.integrer_scan_unique()


def main():
    tmp = tempfile.mkdtemp(prefix="mbot-test-")
    robot = srv.Mbot(ouvrir_port=False)
    robot.fichier_carte = os.path.join(tmp, "carte_chambre.json")
    http = srv.creer_serveur_http(robot, 0)
    port = http.server_address[1]
    threading.Thread(target=http.serve_forever, daemon=True).start()

    def etat():
        with urllib.request.urlopen(
                "http://127.0.0.1:%d/api/etat" % port) as r:
            return json.load(r)

    def post(obj):
        req = urllib.request.Request(
            "http://127.0.0.1:%d/api/reglages" % port,
            data=json.dumps(obj).encode(),
            headers={"Content-Type": "application/json"})
        with urllib.request.urlopen(req) as r:
            return json.load(r)

    try:
        # 1. Premier scan, mur a 170 cm : obstacle provisoire visible.
        assert nourrir(robot, 1, "session-A") is True
        e = etat()
        codes = [c[2] for c in e["cases"]]
        print("scan1 cases affichees", len(e["cases"]),
              "provisoires", e["statistiques"]["cases_provisoires"],
              "obstacle provisoire", codes.count(4))
        assert len(e["cases"]) > 4000 and codes.count(4) > 0
        assert e["en_attente_premier_scan"] is False

        # 2. Nouvelle carte pendant pause : reset complet, attente claire.
        post({"pause": True})
        assert etat()["pause"] is True
        post({"reinitialiser": True})
        e = etat()
        print("apres reset epoch", e["epoch_carte"], "cases",
              len(e["cases"]), "pause", e["pause"],
              "attente", e["en_attente_premier_scan"])
        assert e["cases"] == [] and e["pause"] is False
        assert e["en_attente_premier_scan"] is True
        assert e["scans_recus"] == 0 and e["cycle"] == 0
        # Carte vide sauvegardee tout de suite : l'ancienne ne revient pas.
        with open(robot.fichier_carte, encoding="utf-8") as f:
            sauve = json.load(f)
        assert sauve["cases"] == {} and sauve["nb_scans"] == 0

        # 3. Premier scan apres reset, meme session, scan_id suivant :
        #    visible immediatement, provisoires comprises.
        assert nourrir(robot, 2, "session-A") is True
        e = etat()
        print("premier scan apres reset cases", len(e["cases"]),
              e["diagnostic"])
        assert len(e["cases"]) > 4000
        assert e["scans_integres"] == 1

        # 4. Retransmission exacte ignoree, puis redemarrage robot :
        #    nouvelle session, scan_id repart a 1, accepte.
        assert nourrir(robot, 2, "session-A") is False
        assert nourrir(robot, 1, "session-B") is True
        assert nourrir(robot, 2, "session-B") is True
        print("redemarrage session-B accepte, scans integres",
              etat()["scans_integres"], "ignores", etat()["scans_ignores"])
        assert etat()["scans_integres"] == 3

        # 5. Ancien robot sans session_id : scan_id repart plus bas.
        post({"reinitialiser": True})
        assert nourrir(robot, 50) is True
        assert nourrir(robot, 1) is True   # redemarrage implicite
        assert nourrir(robot, 1) is False  # doublon exact
        print("ancien robot scan_id 50 -> 1 accepte, doublon ignore")

        # 6. Ancien format sans scan_id du tout, apres reset.
        post({"reinitialiser": True})
        assert nourrir(robot, None) is True
        e = etat()
        assert len(e["cases"]) > 4000
        assert nourrir(robot, None) is False  # identique consecutif
        print("ancien format sans scan_id visible apres reset")

        # 7. Page : robot/attente dessines sans cases, erreurs visibles.
        with urllib.request.urlopen(
                "http://127.0.0.1:%d/" % port) as r:
            page = r.read().decode("utf-8")
        assert "catch(e){}" not in page
        assert "en attente du premier scan" in page
        assert "montrerErreur" in page
        assert "#93c5fd" in page and "#fca5a5" in page
        print("page HTML diagnostic/provisoire OK")
    finally:
        http.shutdown()

    # 8. Evasion d'angle precedente toujours OK, jamais +60/-60.
    r2 = srv.Mbot(ouvrir_port=False)
    r2.fichier_carte = os.path.join(tmp, "carte2.json")
    with r2.verrou:
        r2.capteurs.maj({"avant": [20.0] * 141, "bas": 3.8,
                         "arriere": 114.8, "ligne": 0,
                         "gyro_deg": 0, "drift_deg": 0,
                         "session_id": "s", "scan_id": 1})
        r2.integrer_scan_unique()
    consignes = []
    for cycle in range(6):
        cons, val = r2.calculer_consigne()
        consignes.append((cons, val))
        if cons == "avance" and val > 0:
            break
        with r2.verrou:
            # Devant toujours bloque jusqu'a la rotation, puis libre.
            libre = any(c == "tourne" for c, _ in consignes)
            r2.capteurs.maj({
                "avant": [120.0] * 141 if libre else [20.0] * 141,
                "bas": 3.8, "arriere": 114.8, "ligne": 0,
                "gyro_deg": 0, "drift_deg": 0,
                "session_id": "s", "scan_id": cycle + 2})
            r2.cycle += 1
            r2.integrer_scan_unique()
    print("evasion angle consignes", consignes)
    assert consignes[0] == ("avance", -25.0)
    assert consignes[1][0] == "tourne" and abs(consignes[1][1]) == 75.0
    assert consignes[-1][0] == "avance" and consignes[-1][1] > 0
    assert not any(abs(v) == 60.0 for _, v in consignes)

    # 9. Chambre synthetique + pied de chaise conserve.
    carte = srv.Carte(2.0)
    for (x, y, th) in ((-80, -50, 90), (0, -50, 90), (80, -50, 90),
                       (-80, 50, 270), (0, 50, 270), (80, 50, 270),
                       (-80, 0, 0), (80, 0, 180), (0, 0, 90)):
        carte.x, carte.y, carte.theta = float(x), float(y), float(th)
        carte.integrer_scan(scan_piece(x, y, th))
    stats = carte.statistiques()
    ci, cj = carte.cellule(30, 30)
    proche = [carte.logodds.get((ci + a, cj + b), 0.0)
              for a in (-2, -1, 0, 1, 2) for b in (-2, -1, 0, 1, 2)]
    print("chambre synthetique", stats, "max logodds pres chaise",
          round(max(proche), 2))
    assert stats["cases_libres"] > 1000
    assert max(proche) > srv.SEUIL_OBSTACLE_PROVISOIRE

    print("TOUS LES TESTS NOUVELLE CARTE OK")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
