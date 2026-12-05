<h1 align="center">DD-Boat 2026</h1>

<p align="center">
  <strong>Deux bateaux autonomes : navigation GPS, missions et capture d'un point.</strong><br>
  Projet DD-Boat, ENSTA — lac de Guerlédan.
</p>

<p align="center">
  <img src="https://img.shields.io/badge/Language-Python-blue" alt="Python">
  <img src="https://img.shields.io/badge/License-MIT-green" alt="MIT">
</p>

<p align="center">
  <img src="docs/assets/equipe.jpg" alt="L'équipe du projet DD-Boat 2026 avec le bateau" width="900">
</p>
<p align="center"><em>L'équipe du projet DD-Boat 2026 avec le bateau.</em></p>

## Contexte

Projet DD-Boat 2026, mené à deux à l'ENSTA. Deux bateaux autonomes échangent
leurs positions par UDP, suivent des missions GPS (polygone, ralliement,
station keeping) et capturent un point à l'aide d'une corde tendue entre eux.
Le logiciel embarqué expose une IHM web, journalise chaque mission en JSONL/KML
et peut être testé sans matériel grâce au simulateur.

Rapport complet : [Duret & Debise — Guerlédan DD-Boat 2026](docs/rapport/Duret_Debise_Guerledan_DDBoat_2026_Rapport.pdf) (PDF, 16 pages).

## Architecture

<p align="center">
  <img src="docs/assets/architecture.svg" alt="Architecture logicielle du DD-Boat" width="900">
</p>

Le GPS et l'IMU alimentent `session.py`, qui exécute les missions et publie
l'état à l'IHM ; `drivers/ddboatclass.py` transforme la consigne de cap en
commandes moteur, et `communication.py` échange les positions entre bateaux.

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

## Licence

MIT — voir [LICENSE](LICENSE).
