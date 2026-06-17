/*
 * WiFi Rover + Robotic Arm Controller
 * =====================================
 * Hardware:
 *   - ESP32 Dev Module
 *   - L298N Motor Driver  (4WD chassis)
 *   - PCA9685 Servo Driver (6 servos on arm)
 *
 * Servo channel map (PCA9685):
 *   CH 0 → Base Rotate   (under chassis)
 *   CH 1 → Shoulder      (upper servo on base)
 *   CH 5 → Elbow
 *   CH 4 → Wrist Pitch
 *   CH 6 → Wrist Roll
 *   CH 7 → Gripper
 *
 * L298N pin map:
 *   IN1, IN2 → Left  motors
 *   IN3, IN4 → Right motors
 *   ENA (PWM) → Left  speed  (remove jumper)
 *   ENB (PWM) → Right speed  (remove jumper)
 *
 * Access Point:  SSID = "RoverControl"  Password = "12345678"
 * Control page:  http://192.168.4.1
 */

#include <WiFi.h>
#include <WebServer.h>
#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>

// ─── Wi-Fi AP credentials ─────────────────────────────────────────────────────
const char* AP_SSID = "RoverControl";
const char* AP_PASS = "12345678";

// ─── L298N motor driver pins ──────────────────────────────────────────────────
#define IN1  33
#define IN2  25
#define IN3  26
#define IN4  27
#define ENA  32
#define ENB  14

#define PWM_FREQ  1000
#define PWM_RES   8       // 8-bit → 0–255

// ─── PCA9685 ──────────────────────────────────────────────────────────────────
Adafruit_PWMServoDriver pca = Adafruit_PWMServoDriver(0x40);

/*
 *  PCA9685 runs at 50 Hz → one period = 20 ms = 4096 counts
 *  Standard servo: 1 ms (0°) to 2 ms (180°)
 *
 *  count = (pulse_ms / 20ms) * 4096
 *  0°  → 1.0 ms → 204 counts
 *  90° → 1.5 ms → 307 counts
 * 180° → 2.0 ms → 409 counts
 *
 *  If your servos don't reach full travel, widen to 102–512.
 *  If they buzz/stall at limits, narrow to 150–450.
 */
#define SERVO_MIN  102    // 0.5 ms  — safe wide minimum
#define SERVO_MAX  512    // 2.5 ms  — safe wide maximum

// Servo channel definitions
#define SRV_BASE     0
#define SRV_SHOULDER 1
#define SRV_WRIST_P  4
#define SRV_ELBOW    5
#define SRV_WRIST_R  6
#define SRV_GRIPPER  7

// ─── Per-servo home (rest) angles ──────────────────────────────────────────────
// Edit the values below (0–180) to set each servo's home/center position.
// "Center All" button on the web page snaps every servo back to these angles.
//
//              CH0   CH1   CH2   CH3   CH4       CH5     CH6       CH7
//              Base  Shldr  ---   ---  WristPitch Elbow  WristRoll Gripper
int servoHome[8] = { 90,   150,   90,   90,   58,       180,     80,       45  };
//                                                                         ^^
//                               example: gripper homes at 45° (half-open)
//  Unused channels (2,3) can be any value — they are never commanded.

// ─── Web server ───────────────────────────────────────────────────────────────
WebServer server(80);

// ─── Motor state ──────────────────────────────────────────────────────────────
int currentSpeed = 180;

// ─── Motor functions ──────────────────────────────────────────────────────────
void setMotorSpeed(int spd) {
  ledcWrite(ENA, spd);
  ledcWrite(ENB, spd);
}

void motorsStop() {
  setMotorSpeed(0);
  digitalWrite(IN1, LOW); digitalWrite(IN2, LOW);
  digitalWrite(IN3, LOW); digitalWrite(IN4, LOW);
}

void moveForward() {
  setMotorSpeed(currentSpeed);
  digitalWrite(IN1, HIGH); digitalWrite(IN2, LOW);
  digitalWrite(IN3, HIGH); digitalWrite(IN4, LOW);
}

void moveBackward() {
  setMotorSpeed(currentSpeed);
  digitalWrite(IN1, LOW);  digitalWrite(IN2, HIGH);
  digitalWrite(IN3, LOW);  digitalWrite(IN4, HIGH);
}

void turnLeft() {
  setMotorSpeed(currentSpeed);
  digitalWrite(IN1, LOW);  digitalWrite(IN2, HIGH);  // Left  backward
  digitalWrite(IN3, HIGH); digitalWrite(IN4, LOW);   // Right forward
}

void turnRight() {
  setMotorSpeed(currentSpeed);
  digitalWrite(IN1, HIGH); digitalWrite(IN2, LOW);   // Left  forward
  digitalWrite(IN3, LOW);  digitalWrite(IN4, HIGH);  // Right backward
}

// ─── Servo function ───────────────────────────────────────────────────────────
void setServo(uint8_t ch, int angle) {
  angle = constrain(angle, 0, 180);
  int pulse = map(angle, 0, 180, SERVO_MIN, SERVO_MAX);
  Serial.printf("Servo CH%d → %d° → pulse %d\n", ch, angle, pulse);
  pca.setPWM(ch, 0, pulse);
}

// ─── HTML control page ────────────────────────────────────────────────────────
const char INDEX_HTML[] PROGMEM = R"rawliteral(
<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="UTF-8">
<meta name="viewport" content="width=device-width,initial-scale=1,maximum-scale=1,user-scalable=no">
<title>Rover Control</title>
<style>
  :root {
    --bg:#0d0f14; --surface:#161b25; --card:#1e2636;
    --accent:#f97316; --accent2:#38bdf8;
    --text:#e2e8f0; --muted:#64748b; --border:#2d3748; --radius:12px;
  }
  *{box-sizing:border-box;margin:0;padding:0;-webkit-tap-highlight-color:transparent}
  body{background:var(--bg);color:var(--text);font-family:'Segoe UI',system-ui,sans-serif;
       min-height:100vh;padding:12px}
  h1{text-align:center;font-size:1.2rem;letter-spacing:.1em;text-transform:uppercase;
     color:var(--accent);margin-bottom:14px}
  h2{font-size:.75rem;text-transform:uppercase;letter-spacing:.08em;color:var(--muted);margin-bottom:10px}
  .card{background:var(--card);border:1px solid var(--border);border-radius:var(--radius);
        padding:14px;margin-bottom:12px}

  /* D-PAD */
  .dpad{display:grid;grid-template-columns:repeat(3,72px);
        grid-template-rows:repeat(3,72px);gap:6px;justify-content:center}
  .dpad-btn{background:var(--surface);border:1.5px solid var(--border);border-radius:10px;
            font-size:1.6rem;cursor:pointer;display:flex;align-items:center;
            justify-content:center;user-select:none;transition:background .1s,transform .1s}
  .dpad-btn:active,.dpad-btn.pressed{background:var(--accent);transform:scale(.94)}
  .dpad-center{background:var(--surface);border-radius:50%;border:1.5px solid var(--border);
               font-size:.65rem;color:var(--muted);cursor:pointer;display:flex;
               align-items:center;justify-content:center;user-select:none}
  .dpad-center:active{background:#c0392b;color:#fff}

  /* SLIDERS */
  .speed-row{display:flex;align-items:center;gap:10px}
  .speed-val{min-width:36px;text-align:right;font-size:.85rem;color:var(--accent);font-weight:700}
  input[type=range]{-webkit-appearance:none;flex:1;height:6px;border-radius:3px;
                    background:var(--border);outline:none}
  input[type=range]::-webkit-slider-thumb{-webkit-appearance:none;width:22px;height:22px;
    border-radius:50%;background:var(--accent);cursor:pointer;
    box-shadow:0 0 6px rgba(249,115,22,.5)}
  .servo-slider::-webkit-slider-thumb{background:var(--accent2)!important;
    box-shadow:0 0 6px rgba(56,189,248,.4)!important}

  /* ARM */
  .servo-row{display:flex;align-items:center;gap:8px;margin-bottom:10px}
  .servo-label{width:95px;font-size:.78rem;color:var(--text)}
  .servo-val{min-width:38px;text-align:right;font-size:.8rem;color:var(--accent2);font-weight:700}

  /* STATUS */
  #status{text-align:center;font-size:.75rem;color:var(--muted);margin-top:4px;min-height:18px}
  .dot{display:inline-block;width:8px;height:8px;border-radius:50%;
       background:#22c55e;margin-right:5px;animation:pulse 1.5s infinite}
  @keyframes pulse{0%,100%{opacity:1}50%{opacity:.3}}
</style>
</head>
<body>

<h1>⚙️ Rover Control</h1>

<!-- DRIVE -->
<div class="card">
  <h2>Drive</h2>
  <div class="dpad">
    <div></div>
    <div class="dpad-btn" id="btn-fwd"
         onpointerdown="drive('forward')" onpointerup="drive('stop')" onpointerleave="drive('stop')">▲</div>
    <div></div>
    <div class="dpad-btn" id="btn-left"
         onpointerdown="drive('left')" onpointerup="drive('stop')" onpointerleave="drive('stop')">◀</div>
    <div class="dpad-center" onpointerdown="drive('stop')">STOP</div>
    <div class="dpad-btn" id="btn-right"
         onpointerdown="drive('right')" onpointerup="drive('stop')" onpointerleave="drive('stop')">▶</div>
    <div></div>
    <div class="dpad-btn" id="btn-bwd"
         onpointerdown="drive('backward')" onpointerup="drive('stop')" onpointerleave="drive('stop')">▼</div>
    <div></div>
  </div>
  <div style="margin-top:14px">
    <h2>Speed</h2>
    <div class="speed-row">
      <span>🐢</span>
      <input type="range" min="60" max="255" value="180" id="speedSlider" oninput="setSpeed(this.value)">
      <span>🐇</span>
      <span class="speed-val" id="speedVal">71%</span>
    </div>
  </div>
</div>

<!-- ARM -->
<div class="card">
  <h2>Robotic Arm</h2>
  <div class="servo-row">
    <span class="servo-label">Base Rotate</span>
    <input type="range" class="servo-slider" min="0" max="180" value="%%H0%%"
           oninput="srv(0,this.value)">
    <span class="servo-val" id="sv0">%%H0%%°</span>
  </div>
  <div class="servo-row">
    <span class="servo-label">Shoulder</span>
    <input type="range" class="servo-slider" min="0" max="180" value="%%H1%%"
           oninput="srv(1,this.value)">
    <span class="servo-val" id="sv1">%%H1%%°</span>
  </div>
  <div class="servo-row">
    <span class="servo-label">Elbow</span>
    <input type="range" class="servo-slider" min="0" max="180" value="%%H5%%"
           oninput="srv(5,this.value)">
    <span class="servo-val" id="sv5">%%H5%%°</span>
  </div>
  <div class="servo-row">
    <span class="servo-label">Wrist Pitch</span>
    <input type="range" class="servo-slider" min="0" max="180" value="%%H4%%"
           oninput="srv(4,this.value)">
    <span class="servo-val" id="sv4">%%H4%%°</span>
  </div>
  <div class="servo-row">
    <span class="servo-label">Wrist Roll</span>
    <input type="range" class="servo-slider" min="0" max="180" value="%%H6%%"
           oninput="srv(6,this.value)">
    <span class="servo-val" id="sv6">%%H6%%°</span>
  </div>
  <div class="servo-row">
    <span class="servo-label">Gripper</span>
    <input type="range" class="servo-slider" min="0" max="180" value="%%H7%%"
           oninput="srv(7,this.value)">
    <span class="servo-val" id="sv7">%%H7%%°</span>
  </div>
  <div style="margin-top:10px;text-align:center">
    <button onclick="centerAll()"
      style="background:var(--surface);border:1.5px solid var(--border);color:var(--text);
             padding:8px 20px;border-radius:8px;font-size:.8rem;cursor:pointer">
      ↩ Center All
    </button>
  </div>
</div>

<div id="status"><span class="dot"></span>Connected to Rover</div>

<script>
// Throttle servo requests — only fire max every 50 ms per channel
const _lastSent = {};
function srv(ch, val) {
  document.getElementById('sv'+ch).textContent = val + '°';
  const now = Date.now();
  if (_lastSent[ch] && now - _lastSent[ch] < 50) return;
  _lastSent[ch] = now;
  send('/servo?ch=' + ch + '&angle=' + val);
}

function drive(dir) {
  send('/drive?cmd=' + dir);
  document.querySelectorAll('.dpad-btn').forEach(b => b.classList.remove('pressed'));
  const ids = {forward:'btn-fwd',backward:'btn-bwd',left:'btn-left',right:'btn-right'};
  if (ids[dir]) document.getElementById(ids[dir]).classList.add('pressed');
}

function setSpeed(val) {
  document.getElementById('speedVal').textContent = Math.round(val/255*100) + '%';
  send('/speed?val=' + val);
}

function centerAll() {
  // HOME is injected by the ESP32 — keys are channel numbers
  [[0,HOME[0]],[1,HOME[1]],[5,HOME[5]],[4,HOME[4]],[6,HOME[6]],[7,HOME[7]]].forEach(([ch,ang]) => {
    const sliders = document.querySelectorAll('.servo-slider');
    // find slider whose oninput contains 'srv('+ch+','
    sliders.forEach(s => {
      if (s.getAttribute('oninput') && s.getAttribute('oninput').startsWith('srv('+ch+',')) {
        s.value = ang;
        s.dispatchEvent(new Event('input'));
      }
    });
  });
}

function send(url) {
  fetch(url)
    .then(r => {
      if (r.ok) document.getElementById('status').innerHTML =
        '<span class="dot"></span>Connected to Rover';
    })
    .catch(() => {
      document.getElementById('status').textContent = '⚠️ Connection lost — retrying…';
    });
}
</script>
</body>
</html>
)rawliteral";

// ─── Route handlers ───────────────────────────────────────────────────────────
void handleRoot() {
  // Inject per-servo home values as a JS constant so "Center All" uses them
  String page = FPSTR(INDEX_HTML);
  String homeJS = "const HOME={0:";
  homeJS += servoHome[0]; homeJS += ",1:";
  homeJS += servoHome[1]; homeJS += ",4:";
  homeJS += servoHome[4]; homeJS += ",5:";
  homeJS += servoHome[5]; homeJS += ",6:";
  homeJS += servoHome[6]; homeJS += ",7:";
  homeJS += servoHome[7]; homeJS += "};";
  page.replace("// Throttle servo", homeJS + "\n// Throttle servo");
  for(int _i=0;_i<2;_i++){
    page.replace("%%H0%%", String(servoHome[0]));
    page.replace("%%H1%%", String(servoHome[1]));
    page.replace("%%H4%%", String(servoHome[4]));
    page.replace("%%H5%%", String(servoHome[5]));
    page.replace("%%H6%%", String(servoHome[6]));
    page.replace("%%H7%%", String(servoHome[7]));
  }
  server.send(200, "text/html", page);
}

void handleDrive() {
  if (!server.hasArg("cmd")) { server.send(400, "text/plain", "missing cmd"); return; }
  String cmd = server.arg("cmd");
  Serial.println("Drive: " + cmd);
  if      (cmd == "forward")  moveForward();
  else if (cmd == "backward") moveBackward();
  else if (cmd == "left")     turnLeft();
  else if (cmd == "right")    turnRight();
  else                         motorsStop();
  server.send(200, "text/plain", "OK");
}

void handleSpeed() {
  if (!server.hasArg("val")) { server.send(400, "text/plain", "missing val"); return; }
  currentSpeed = constrain(server.arg("val").toInt(), 0, 255);
  Serial.printf("Speed set to %d\n", currentSpeed);
  setMotorSpeed(currentSpeed);
  server.send(200, "text/plain", "OK");
}

void handleServo() {
  if (!server.hasArg("ch") || !server.hasArg("angle")) {
    server.send(400, "text/plain", "missing ch or angle"); return;
  }
  int ch    = server.arg("ch").toInt();
  int angle = server.arg("angle").toInt();
  const int validCh[] = {0, 1, 4, 5, 6, 7};
  bool ok = false;
  for (int v : validCh) if (v == ch) { ok = true; break; }
  if (ok) {
    setServo(ch, angle);
    server.send(200, "text/plain", "OK");
  } else {
    Serial.printf("Invalid servo channel: %d\n", ch);
    server.send(400, "text/plain", "invalid channel");
  }
}

// ─── Setup ────────────────────────────────────────────────────────────────────
void setup() {
  Serial.begin(115200);
  delay(500);
  Serial.println("\n=== Rover booting ===");

  // Motor direction pins
  pinMode(IN1, OUTPUT); pinMode(IN2, OUTPUT);
  pinMode(IN3, OUTPUT); pinMode(IN4, OUTPUT);
  digitalWrite(IN1, LOW); digitalWrite(IN2, LOW);
  digitalWrite(IN3, LOW); digitalWrite(IN4, LOW);

  // Motor PWM (must attach BEFORE first write)
  ledcAttach(ENA, PWM_FREQ, PWM_RES);
  ledcAttach(ENB, PWM_FREQ, PWM_RES);
  ledcWrite(ENA, 0);
  ledcWrite(ENB, 0);
  Serial.println("Motors OK");

  // PCA9685 init
  Wire.begin(21, 22);   // SDA=21, SCL=22 (ESP32 default)
  pca.begin();
  delay(10);
  pca.setPWMFreq(50);   // 50 Hz — MUST match SERVO_MIN/MAX calculations above
  delay(10);
  Serial.println("PCA9685 OK");

  // Home all servos
  const int armCh[] = {SRV_BASE, SRV_SHOULDER, SRV_ELBOW,
                        SRV_WRIST_P, SRV_WRIST_R, SRV_GRIPPER};
  for (int ch : armCh) {
    setServo(ch, servoHome[ch]);
    delay(20);
  }
  Serial.println("Servos homed to 90°");

  // Wi-Fi AP
  WiFi.softAP(AP_SSID, AP_PASS);
  Serial.print("AP IP: ");
  Serial.println(WiFi.softAPIP());

  // Routes
  server.on("/",       handleRoot);
  server.on("/drive",  handleDrive);
  server.on("/speed",  handleSpeed);
  server.on("/servo",  handleServo);
  server.begin();
  Serial.println("HTTP server started — ready!");
}

// ─── Loop ─────────────────────────────────────────────────────────────────────
void loop() {
  server.handleClient();
}
