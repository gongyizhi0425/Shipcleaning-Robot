#!/bin/bash

echo "=== ROS2 Unit Test Start ==="

# 1. Starte das Launch-File im Hintergrund
echo "Starte Launch-File..."
ros2 launch mentorpi_description visualize_odom_covariance.launch.py &
LAUNCH_PID=$!
echo "PID: $LAUNCH_PID"

# 2. Warte 80 Sekunden
echo "Warte 80 Sekunden..."
sleep 80

# 3. STRG+C (SIGINT) senden - SANFTES BEENDEN
echo "Sende STRG+C (SIGINT) für sauberes Beenden..."
kill -INT $LAUNCH_PID

# 4. WARTE LÄNGER bis alles beendet ist und der Rosbag geschrieben wurde
echo "Warte 10 Sekunden für sauberes Beenden und Rosbag-Schreiben..."
sleep 10

# 5. Sicherstellen dass alle ROS2 Prozesse beendet sind
echo "Stelle sicher alle ROS2 Prozesse sind beendet..."
pkill -f "ros2" 2>/dev/null || true
sleep 2

# 6. Finde den neuesten Rosbag (ignoriere das Beispiel)
echo "Suche neuesten Rosbag..."
# Warte nochmal kurz falls Dateien noch geschrieben werden
sleep 2

# Suche den neuesten ROSBAG-ORDNER (nicht Datei!)
LATEST_ROSBAG=$(ls -td /root/ros2_ws/rosbags/rosbag_* 2>/dev/null | grep -v "rosbag_20251201_092854" | head -1)

# Prüfe ob es ein Ordner ist
if [ -d "$LATEST_ROSBAG" ]; then
    echo "Rosbag-Ordner gefunden: $LATEST_ROSBAG"
    
    # Prüfe ob die .db3 Datei darin existiert
    DB3_FILE=$(find "$LATEST_ROSBAG" -name "*.db3" 2>/dev/null | head -1)
    if [ -n "$DB3_FILE" ]; then
        echo "Rosbag-Datenbank: $DB3_FILE"
        # Verwende den ORDNER nicht die Datei!
        ROSBAG_TO_USE="$LATEST_ROSBAG"
    else
        echo "WARNUNG: Keine .db3 Datei im Rosbag-Ordner gefunden"
        ROSBAG_TO_USE="$LATEST_ROSBAG"
    fi
else
    # Falls es eine einzelne .db3 Datei ist
    LATEST_DB3=$(ls -t /root/ros2_ws/rosbags/*.db3 2>/dev/null | head -1)
    if [ -n "$LATEST_DB3" ]; then
        echo "Rosbag-Datei gefunden: $LATEST_DB3"
        ROSBAG_TO_USE="$LATEST_DB3"
    else
        echo "FEHLER: Kein Rosbag gefunden!"
        exit 1
    fi
fi

echo "Verwende Rosbag: $ROSBAG_TO_USE"

# 7. Warte zusätzlich falls nötig
echo "Warte weitere 2s für Dateisystem..."
sleep 2

# 8. Python Skripte ausführen - mit Fehlerbehandlung
echo "Starte Plot-Skripte..."
cd /root/ros2_ws/src/rosbag_plotter

# Prüfe ob Rosbag zugänglich ist
if [ ! -e "$ROSBAG_TO_USE" ]; then
    echo "FEHLER: Rosbag nicht zugänglich: $ROSBAG_TO_USE"
    exit 1
fi

echo "Versuche pos_covariance_plotter.py..."
if python3 pos_covariance_plotter.py "$ROSBAG_TO_USE"; then
    echo "pos_covariance_plotter.py erfolgreich"
else
    echo "pos_covariance_plotter.py fehlgeschlagen, warte und versuche erneut..."
    # Nochmal warten und erneut versuchen
    sleep 5
    python3 pos_covariance_plotter.py "$ROSBAG_TO_USE" || echo "Erneuter Versuch fehlgeschlagen"
fi

echo "Versuche ang_covariance_plotter.py..."
if python3 ang_covariance_plotter.py "$ROSBAG_TO_USE"; then
    echo "ang_covariance_plotter.py erfolgreich"
else
    echo "ang_covariance_plotter.py fehlgeschlagen, warte und versuche erneut..."
    sleep 5
    python3 ang_covariance_plotter.py "$ROSBAG_TO_USE" || echo "Erneuter Versuch fehlgeschlagen"
fi

echo "=== ROS2 Unit Test Beendet ==="