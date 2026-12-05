# ddboat26

Projet DD-Boat (géofencing, calibration magnétomètre, pilotage).

Voir [CONTRIBUTING.md](CONTRIBUTING.md) pour le workflow Git et les règles de
collaboration.

## Démarrage rapide

Sur le bateau :

```bash
python3 ihm_lac.py --bateau
```

Ouvrir `http://<IP_BATEAU>:8000/`, puis dans le panneau **Missions** choisir un
essai ou une mission, régler les paramètres et cliquer sur **LANCER**. Le
bouton **ARRÊT** (ou Ctrl+C) coupe les moteurs immédiatement ; le chemin prévu
s'affiche sur la carte avant le lancement.

## Missions

| Mission | Rôle |
|---|---|
| Essai 1 : caps fixes | Tient N, E, S, O ; vérifie le cap, le biais du compas et la dérive |
| Essai 2 : suivi de segment | Aller-retour sur un segment, avec et sans compensation de dérive |
| Essai 3 : ralliement d'un point | Gradient ponctuel seul, comme le homing |
| Mission : polygone | Parcourt le polygone de `polygone.json` |
| Mission 3 | Trajet A-C-D-G'-E-F-G-A de `mission3.json`, arrêt avant le ponton |
| Station keeping | Reste autour de G ; moteurs coupés dans la zone de 5 m, retour lent dans celle de 2 m |
| Mission : rejoindre un point | Rappelle le bateau vers un point connu ou cliqué, puis s'arrête |
| Mission ABBA | Rejoint le départ de l'autre bateau en l'évitant (UDP) |
| Mission capture | Aller-retour du milieu d'une corde entre deux bateaux |
| Mission D1 | Va vers D1, tour complet, retour par le couloir |

Les paramètres, sécurités et journaux des missions **rejoindre un point**,
**ABBA** et **capture** sont détaillés dans [docs/MISSIONS.md](docs/MISSIONS.md).

## Journaux et simulation

Chaque mission écrit `logs/<mission>_<date>.jsonl` et un KML. Sans bateau :

```bash
python3 ihm_lac.py                                         # analyser les journaux
python3 ihm_lac.py --bateau --simulation --acceleration 5  # bateau simulé
```

Les options `--replay`, `--logs DOSSIER` et `--demo` sont décrites dans
[docs/MISSIONS.md](docs/MISSIONS.md).
