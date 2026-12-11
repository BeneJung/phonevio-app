# App Store listing (draft, 10 Dec 2026)

Paste into App Store Connect › PhoneVIO. Limits in brackets. Primary language: English (U.S.),
German added as a localization.

## App information

| Field | Value |
|---|---|
| Name [30] | PhoneVIO (fallback if taken: "PhoneVIO – Camera Path & Map") |
| Subtitle [30] EN | Camera path and 3D map |
| Subtitle [30] DE | Kamerapfad und 3D-Karte |
| Bundle ID | benejung.phonevio (Store configuration only; Debug/Release keep io.github.benejung.phonevio) |
| SKU | phonevio |
| Primary category | Utilities |
| Secondary category | Education |
| Content rights | Contains no third-party content |
| Age rating | answer "None"/"No" to every question → 4+ |
| Price | Free, all countries |
| Copyright | 2026 Benedikt Jung |

## Description [4000]

### English

PhoneVIO turns any iPhone into a tool for visual-inertial odometry. Record a video while you walk
through a room, and the app computes where the camera went and builds a 3D point map of the scene,
right on the phone. No LiDAR, no calibration and no account needed.

• Record video together with the camera's intrinsics and the motion sensors
• See the camera's path and the map while recording, and at full quality afterwards
• Our own method, Our VIO: the phone's gyroscope helps the camera, so tracking holds in fast turns
• An honest verdict for every recording: where the path is reliable and why it may not be (too dark, refocusing, fast motion), with tips for the next try
• Compare with ARKit's path on the same recording
• Change values of the pipeline and see the new result beside the old one
• Export recordings and results (video, sensor data, trajectory, point cloud) by AirDrop, mail or the Files app
• On iPhones with LiDAR: record depth as well
• Optional live streaming to ROS 2 or Foxglove on a computer in your local network

PhoneVIO was made for the mini-project "Zero-friction VIO/SLAM from any smartphone" in the course
Vision Algorithms for Mobile Robotics at the University of Zurich. It builds on Stray Scanner by
Stray Robots.

Everything is computed and stored on your iPhone. The app collects no data and has no tracking.

### Deutsch

PhoneVIO macht jedes iPhone zum Werkzeug für visuell-inertiale Odometrie. Nimm ein Video auf,
während du durch einen Raum gehst: Die App berechnet direkt auf dem Telefon, welchen Weg die
Kamera genommen hat, und baut eine 3D-Punktkarte der Umgebung. Ohne LiDAR, ohne Kalibrierung und
ohne Konto.

• Video zusammen mit den Kameradaten und den Bewegungssensoren aufnehmen
• Kamerapfad und Karte schon während der Aufnahme sehen, danach in voller Qualität
• Eigene Methode, Our VIO: Das Gyroskop hilft der Kamera, so hält das Tracking auch bei schnellen Drehungen
• Eine ehrliche Bewertung jeder Aufnahme: wo der Pfad verlässlich ist und warum nicht (zu dunkel, Nachfokussieren, schnelle Bewegung), mit Tipps für den nächsten Versuch
• Vergleich mit dem Pfad von ARKit auf derselben Aufnahme
• Werte der Pipeline ändern und das neue Ergebnis neben dem alten sehen
• Aufnahmen und Ergebnisse exportieren (Video, Sensordaten, Trajektorie, Punktwolke) per AirDrop, Mail oder in die Dateien-App
• Auf iPhones mit LiDAR zusätzlich Tiefe aufnehmen
• Optional live an ROS 2 oder Foxglove auf einem Computer im lokalen Netz streamen

PhoneVIO entstand im Mini-Projekt „Zero-friction VIO/SLAM from any smartphone“ der Vorlesung
Vision Algorithms for Mobile Robotics an der Universität Zürich. Es baut auf Stray Scanner von
Stray Robots auf.

Alles wird auf deinem iPhone berechnet und gespeichert. Die App sammelt keine Daten und trackt nicht.

## Keywords [100, comma-separated, no spaces needed]

EN: `VIO,SLAM,odometry,visual inertial,3D map,point cloud,trajectory,ARKit,robotics,computer vision,IMU`
DE: `VIO,SLAM,Odometrie,3D-Karte,Punktwolke,Trajektorie,ARKit,Robotik,Computer Vision,IMU,Kamera`

## Promotional text [170]

EN: Walk, record, and see the camera's path and a 3D map of the room, computed on your iPhone.
DE: Gehen, aufnehmen und den Kamerapfad samt 3D-Karte des Raums sehen, berechnet auf deinem iPhone.

## URLs

| Field | Value |
|---|---|
| Privacy policy URL | https://gist.github.com/BeneJung/696803ad57888cb484a1981c25f9551b |
| Support URL | https://gist.github.com/BeneJung/696803ad57888cb484a1981c25f9551b |
| Marketing URL | optional, leave empty |

## App Privacy ("nutrition label")

Data collection: **"No, we do not collect data from this app."** Reason: no analytics, no accounts,
no server of ours; recordings stay on the phone; export and streaming happen only when the user starts
them, to a destination the user chooses.

## Export compliance

`ITSAppUsesNonExemptEncryption = NO` is in Info.plist, so App Store Connect does not ask.

## Notes for App Review

> PhoneVIO is a research tool from a university course (University of Zurich, Vision Algorithms for
> Mobile Robotics). It needs the camera: tap "New recording", walk slowly through a lit room for about
> 20 seconds while pointing the phone at it, then tap stop. The app then computes the camera's path
> and a 3D map on the device and shows them on the recording's page. No account or login. The
> optional local-network streaming (Settings) only connects to a computer address the user enters.

## Screenshots

iPhone 6.9" (1320 × 2868), 3 to 10 pictures; the smaller sizes are scaled from these. iPhone only,
no iPad pictures needed (TARGETED_DEVICE_FAMILY = 1).

Drafts from the simulator (Store build) are in `../../../store-screenshots/`. Better ones come
from the phone, since the simulator has no camera:
1. Recording screen with the live map points in the camera picture
2. A recording's page with a good verdict ("Reliable"), path and map
3. The map turned in 3D
4. Recordings list with a few recordings
5. Export sheet
