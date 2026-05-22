# Motor msgs in Simulation

## Overview
Dieses Dokument erklärt, wie Motor-Nachrichten aus einer Simulation mit dem `ros_robot_controller_node.py` Edge-Node integriert werden. Die von der Simulation gesendeten/empfangenen Daten müssen dem vom Node erwarteten Format entsprechen, um einen reibungslosen Betrieb sicherzustellen.

## Expected Motor Message Format
Der `ros_robot_controller_node.py` erwartet Motor-Nachrichten im Typ `ros_robot_controller_msgs/MotorsState`. Unten sind Struktur und erforderliche Felder beschrieben:

### Message Fields
- **MotorsState**
  - `data` (Array von Einträgen):
    - `id` (`uint8`): Eindeutige Motor-ID (z. B. `1`, `2`, `3`, `4`).
    - `rps` (`float32`): Drehzahl in Umdrehungen pro Sekunde (RPS). Positive Werte = Vorwärtslauf, negative Werte = Rückwärtslauf.

### Example Message
Nachfolgend ein Beispiel, wie eine `MotorsState`-Nachricht erstellt und veröffentlicht wird:

```python
from ros_robot_controller_msgs.msg import MotorsState, MotorState

# Beispiel für Soll-Drehzahlen (ros_robot_controller_node -> Simulation)
msg = MotorsState()
msg.data = [
    MotorState(id=1, rps=5.0),
    MotorState(id=2, rps=-3.0),
    MotorState(id=3, rps=0.0),
    MotorState(id=4, rps=2.5),
]
motor_cmd_pub.publish(msg)

# Beispiel für Ist-Drehzahlen (Simulation -> ros_robot_controller_node)
fb = MotorsState()
fb.data = [
    MotorState(id=1, rps=4.8),
    MotorState(id=2, rps=-3.1),
    MotorState(id=3, rps=0.0),
    MotorState(id=4, rps=2.4),
]
motor_fb_pub.publish(fb)
```

Integration Steps
1. Define Topics
  - Commands (Sollwerte):
    - Topic: ~/set_motor
    - Type: ros_robot_controller_msgs/MotorsState
    - Direction: ros_robot_controller_node.py → Simulation
  - Feedback (Istwerte):
    - Topic: ~/motor_feedback
    - Type: ros_robot_controller_msgs/MotorsState
    - Direction: Simulation → ros_robot_controller_node.py
2. Create Publishers and Subscribers

  - Im ros_robot_controller_node.py die entsprechenden Publisher und Subscriber erstellen:

```python
from ros_robot_controller_msgs.msg import MotorsState

# Publisher: Soll-Drehzahlen an die Simulation
self.motor_cmd_pub = self.create_publisher(MotorsState, '~/set_motor', 10)

# Subscriber: Ist-Drehzahlen aus der Simulation
self.motor_fb_sub = self.create_subscription(
    MotorsState, '~/motor_feedback', self._motor_feedback_cb, 10
)

def _motor_feedback_cb(self, msg: MotorsState):
    # Beispiel: Logging/Regelung/Weiterverarbeitung
    for s in msg.data:
        self.get_logger().debug(f"Motor {s.id}: {s.rps:.3f} rps")
```
3. Publish Commands

  - Der Node erzeugt regelmäßig eine MotorsState-Nachricht und publiziert sie auf ~/set_motor:

```python
def publish_motor_commands(self, targets):
    # targets: Dict[int, float] -> {motor_id: rps}
    out = MotorsState()
    out.data = [MotorState(id=m_id, rps=rps) for m_id, rps in targets.items()]
    self.motor_cmd_pub.publish(out)
```

4. Ensure Data Consistency

  - Verifizieren, dass die Simulation exakt id und rps je Motor liefert.
  - Testen, ob Vorzeichenkonvention (Drehrichtung) und Einheiten (RPS) korrekt sind.
  - Bei Bedarf ROS-Namespaces/Remapping nutzen, um ~ (privater Namespace des Nodes) passend zu setzen.

Summary
Wenn die Simulation Motorbefehle auf ~/set_motor empfängt und Motorfeedback auf ~/motor_feedback im Format ros_robot_controller_msgs/MotorsState publiziert, kann ros_robot_controller_node.py die Motoren nahtlos ansteuern und überwachen. 
