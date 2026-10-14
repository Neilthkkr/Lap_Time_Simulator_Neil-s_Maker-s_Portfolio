/*
  wing_servo.ino

  Companion sketch for servo_control.py (Lap Time Simulator "Presentation" tab). Drives one hobby servo
  so a physical rear-wing model can mirror the simulator's animated AoA schedule in real time.

  Protocol: the host sends one ASCII line per command, "<angle>\n", where angle is the *servo* angle in
  degrees (0-180) -- already mapped from the simulator's AoA on the Python side (see
  servo_control.ServoController.set_calibration()). This sketch does no mapping of its own: it just parses
  the number, clamps it to a safe range, and calls Servo.write(). Lines are accumulated character-by-character
  so a command split across two serial reads (which happens routinely over USB) is never misread as two
  partial numbers.

  Wiring: servo signal wire -> pin 9, servo power/ground -> a supply rated for your servo's stall current
  (the Arduino's own 5V pin is usually NOT enough for anything beyond a small micro servo -- use an
  external 5-6V supply with a shared ground back to the Arduino for anything larger).
*/

#include <Servo.h>

const int SERVO_PIN = 9;
const unsigned long BAUD_RATE = 9600;

// safety clamp -- keep this at or inside whatever your physical linkage can move through without binding,
// even though the host already maps AoA into a (hopefully) safe range of its own
const float SERVO_ANGLE_MIN = 0.0;
const float SERVO_ANGLE_MAX = 180.0;

// power-on default -- this is a raw servo angle (not an AoA), used only until the host sends its first
// real command, so the wing doesn't sit wherever it last happened to be (or twitch unpredictably) if the
// Arduino is powered up before the GUI connects. The host's own AoA-based homing (see
// LapTimeSimGUI._on_servo_home in gui_laptimesim.py) takes over and overrides this immediately on connect.
const float SERVO_ANGLE_POWERON_DEFAULT = 90.0;

Servo wingServo;
String inputLine = "";

void setup() {
  Serial.begin(BAUD_RATE);
  wingServo.attach(SERVO_PIN);
  wingServo.write((int)(SERVO_ANGLE_POWERON_DEFAULT + 0.5));
}

void loop() {
  while (Serial.available() > 0) {
    char c = (char)Serial.read();

    if (c == '\n') {
      if (inputLine.length() > 0) {
        float angle = inputLine.toFloat();
        angle = constrain(angle, SERVO_ANGLE_MIN, SERVO_ANGLE_MAX);
        wingServo.write((int)(angle + 0.5));
      }
      inputLine = "";
    } else if (c != '\r') {
      inputLine += c;
    }
  }
}
