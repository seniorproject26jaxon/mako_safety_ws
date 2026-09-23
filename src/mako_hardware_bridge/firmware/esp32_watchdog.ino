const int STATUS_LED = 2;    // Onboard Blue LED (GPIO 2)
const int RELAY_PIN  = 18;   // Interlock Relay Output (GPIO 18)

unsigned long last_heartbeat = 0;
const unsigned long TIMEOUT_MS = 500;

void setup() {
  Serial.begin(115200);
  pinMode(STATUS_LED, OUTPUT);
  pinMode(RELAY_PIN, OUTPUT);
  digitalWrite(STATUS_LED, LOW);
  digitalWrite(RELAY_PIN, LOW);
  Serial.println("ESP32 Safety Watchdog Initialized");
}

void loop() {
  if (Serial.available() > 0) {
    String cmd = Serial.readStringUntil('\n');
    cmd.trim();

    if (cmd == "NORMAL") {
      last_heartbeat = millis();
      digitalWrite(STATUS_LED, HIGH); // Turn ON Blue LED
      digitalWrite(RELAY_PIN, HIGH);  // Energize Safety Relay
    } else if (cmd == "HALT") {
      digitalWrite(STATUS_LED, LOW);  // Turn OFF Blue LED
      digitalWrite(RELAY_PIN, LOW);   // De-energize Safety Relay
    }
  }

  // Safe timeout fallback: turn OFF if heartbeat stops for > 500ms
  if (millis() - last_heartbeat > TIMEOUT_MS) {
    digitalWrite(STATUS_LED, LOW);
    digitalWrite(RELAY_PIN, LOW);
  }
}
