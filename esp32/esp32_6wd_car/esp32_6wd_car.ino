#include <WiFi.h>
#include <WebServer.h>

// ===== WIFI ACCESS POINT =====
// The ESP32 creates its OWN WiFi network - no router, hotspot or venue WiFi
// needed. The Raspberry Pi and your phone both join this network.
// The ESP32 is always reachable at http://192.168.4.1/
const char* AP_SSID = "RobotNet";
const char* AP_PASS = "robot1234";   // must be at least 8 characters

WebServer server(80);

// ===== MOTOR PINS =====
#define L_RPWM 25
#define L_LPWM 26
#define L_REN  18
#define L_LEN  21
#define R_RPWM 27
#define R_LPWM 14
#define R_REN  13
#define R_LEN  12

// ===== PWM CONFIG =====
#define PWM_FREQ 1000
#define PWM_RES  8

#define CH_L_FWD 0
#define CH_L_REV 1
#define CH_R_FWD 2
#define CH_R_REV 3

// ===== SPEED & RAMP CONFIG =====
int  targetSpeed   = 100;   // forward/backward speed
int  turnSpeed      = 85;   // left/right turning speed (independent)
int  currentSpeedL = 0;    // actual running PWM left
int  currentSpeedR = 0;    // actual running PWM right
#define RAMP_STEP    6     // PWM units added per ramp tick
#define RAMP_TICK_MS 20    // ms between ramp ticks  → 300ms 0→60

// ===== BRAKING CONFIG =====
#define BRAKE_PWM    80  // reverse PWM during active brake (~47%)
#define BRAKE_MS     100   // how long to brake in ms

// ===== RAMP TASK =====
// runs in a FreeRTOS task so it doesn't block the web server
int  rampTargetL = 0, rampTargetR = 0;
bool rampRunning = false;
SemaphoreHandle_t rampMutex;

// ── raw PWM write ─────────────────────────────────────────────────────────────
void writePWM(int l, int r) {
  // LEFT
  ledcWrite(CH_L_FWD, l > 0 ?  l : 0);
  ledcWrite(CH_L_REV, l < 0 ? -l : 0);
  // RIGHT (physically inverted side)
  int ri = -r;
  ledcWrite(CH_R_FWD, ri > 0 ?  ri : 0);
  ledcWrite(CH_R_REV, ri < 0 ? -ri : 0);
  currentSpeedL = l;
  currentSpeedR = r;
}

// ── ramp task ─────────────────────────────────────────────────────────────────
void rampTask(void* pv) {
  for (;;) {
    if (rampRunning) {
      xSemaphoreTake(rampMutex, portMAX_DELAY);
      int tl = rampTargetL, tr = rampTargetR;
      xSemaphoreGive(rampMutex);

      int l = currentSpeedL, r = currentSpeedR;
      bool done = true;

      // step L toward target
      if      (l < tl) { l = min(l + RAMP_STEP, tl); done = false; }
      else if (l > tl) { l = max(l - RAMP_STEP, tl); done = false; }
      // step R toward target
      if      (r < tr) { r = min(r + RAMP_STEP, tr); done = false; }
      else if (r > tr) { r = max(r - RAMP_STEP, tr); done = false; }

      writePWM(l, r);
      if (done) rampRunning = false;
    }
    vTaskDelay(pdMS_TO_TICKS(RAMP_TICK_MS));
  }
}

// ── set target (triggers ramp) ────────────────────────────────────────────────
void setTarget(int l, int r) {
  xSemaphoreTake(rampMutex, portMAX_DELAY);
  rampTargetL = l;
  rampTargetR = r;
  rampRunning = true;
  xSemaphoreGive(rampMutex);
}

// ── active brake ──────────────────────────────────────────────────────────────
void activeBrake() {
  // 1. instantly kill ramp
  xSemaphoreTake(rampMutex, portMAX_DELAY);
  rampRunning = false;
  xSemaphoreGive(rampMutex);

  // 2. brief reverse pulse to absorb momentum
  int brakePow = (currentSpeedL > 0 || currentSpeedR > 0) ? BRAKE_PWM : 0;
  writePWM(-brakePow, -brakePow);
  delay(BRAKE_MS);

  // 3. coast to full stop
  writePWM(0, 0);
  xSemaphoreTake(rampMutex, portMAX_DELAY);
  rampTargetL = rampTargetR = 0;
  xSemaphoreGive(rampMutex);
}

// ===== TRAY SERVOS (two servos, mirrored) =====
// Servo A goes 0 -> 45, servo B goes 45 -> 0 at the same time.
// Tray DOWN: A = 0,  B = 45      Tray UP: A = 45, B = 0
// Power the servos from their OWN 5-6 V supply (not the ESP32 pin) and join the grounds.
#define SERVO_A_PIN   22
#define SERVO_B_PIN   23
#define CH_SERVO_A    4          // channels 4/5 are free (motors use 0-3)
#define CH_SERVO_B    5
#define SERVO_MIN_US  500        // pulse for 0 degrees
#define SERVO_MAX_US  2400       // pulse for 180 degrees
#define TRAY_STEP_MS  15         // delay per degree: bigger = slower, gentler on certificates
#define TRAY_UP_DEG   45
#define TRAY_DOWN_DEG 0
// Fine-tune if the tray is not level (degrees added to each servo's position)
#define SERVO_A_TRIM  0
#define SERVO_B_TRIM  0

volatile int trayTarget = TRAY_DOWN_DEG;   // where the tray should be
int          trayAngle  = TRAY_DOWN_DEG;   // where it is now

void servoWriteDeg(int ch, int deg) {
  deg = constrain(deg, 0, 180);
  int us = map(deg, 0, 180, SERVO_MIN_US, SERVO_MAX_US);
  ledcWrite(ch, (uint32_t)us * 65536UL / 20000UL);     // 50 Hz, 16-bit
}

void setTray(int a) {
  a = constrain(a, TRAY_DOWN_DEG, TRAY_UP_DEG);
  servoWriteDeg(CH_SERVO_A, a + SERVO_A_TRIM);                    // 0 -> 45
  servoWriteDeg(CH_SERVO_B, (TRAY_UP_DEG - a) + SERVO_B_TRIM);    // 45 -> 0 (mirrored)
  trayAngle = a;
}

// moves the tray one degree at a time in the background (never blocks the web server)
void trayTask(void* pv) {
  for (;;) {
    int t = trayTarget;
    if      (trayAngle < t) setTray(trayAngle + 1);
    else if (trayAngle > t) setTray(trayAngle - 1);
    vTaskDelay(pdMS_TO_TICKS(TRAY_STEP_MS));
  }
}

// ===== ENABLE / DISABLE =====
void enableDrivers() {
  digitalWrite(L_REN, HIGH); digitalWrite(L_LEN, HIGH);
  digitalWrite(R_REN, HIGH); digitalWrite(R_LEN, HIGH);
}
void disableDrivers() {
  digitalWrite(L_REN, LOW);  digitalWrite(L_LEN, LOW);
  digitalWrite(R_REN, LOW);  digitalWrite(R_LEN, LOW);
}

// ===== MOVEMENT =====
void forward()  { enableDrivers(); setTarget( targetSpeed,  targetSpeed); }
void backward() { enableDrivers(); setTarget(-targetSpeed, -targetSpeed); }
void turnLeft() { enableDrivers(); setTarget( turnSpeed, -turnSpeed); }
void turnRight(){ enableDrivers(); setTarget(-turnSpeed,  turnSpeed); }
void stopCar()  { activeBrake();   disableDrivers(); }

// =====================================================================
//  CORS
// =====================================================================
void cors() {
  server.sendHeader("Access-Control-Allow-Origin",  "*");
  server.sendHeader("Access-Control-Allow-Methods", "GET, OPTIONS");
  server.sendHeader("Access-Control-Allow-Headers", "Content-Type");
}

// =====================================================================
//  WEB PAGE
// =====================================================================
void handleRoot() {
  const char* html = R"HTML(
<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="UTF-8">
<meta name="viewport" content="width=device-width,initial-scale=1,maximum-scale=1,user-scalable=no">
<title>6WD Robot</title>
<style>
  :root{
    --bg:#0a0a0f;--panel:#12121a;--border:#1e1e2e;
    --accent:#00c8ff;--accent2:#7c3aed;--red:#ff4060;
    --text:#e2e8f0;--muted:#64748b;
  }
  *{box-sizing:border-box;margin:0;padding:0;-webkit-tap-highlight-color:transparent}
  body{background:var(--bg);color:var(--text);font-family:'Segoe UI',system-ui,sans-serif;
       min-height:100dvh;display:flex;flex-direction:column;align-items:center;padding:24px 16px 32px;gap:24px}
  h1{font-size:1.5rem;font-weight:700;letter-spacing:6px;text-transform:uppercase;
     background:linear-gradient(90deg,var(--accent),var(--accent2));
     -webkit-background-clip:text;-webkit-text-fill-color:transparent}
  .subtitle{font-size:.7rem;color:#555;letter-spacing:2px}
  .statusbar{display:flex;align-items:center;gap:10px;background:var(--panel);
             border:1px solid var(--border);border-radius:999px;padding:6px 18px;
             font-size:.72rem;letter-spacing:1px;color:var(--muted)}
  .dot{width:8px;height:8px;border-radius:50%;background:var(--muted);transition:background .3s}
  .dot.on{background:#22c55e;box-shadow:0 0 6px #22c55e}
  #cmdlabel{color:var(--text);min-width:80px;text-align:center}
  .speed-section{width:100%;max-width:340px;background:var(--panel);
                 border:1px solid var(--border);border-radius:16px;padding:18px 20px}
  .speed-header{display:flex;justify-content:space-between;align-items:baseline;margin-bottom:14px}
  .speed-header span:first-child{font-size:.65rem;letter-spacing:3px;text-transform:uppercase;color:var(--muted)}
  #speedDisplay{font-size:1.4rem;font-weight:700;color:var(--accent);font-variant-numeric:tabular-nums}
  input[type=range]{width:100%;margin-top:10px;-webkit-appearance:none;appearance:none;
                    background:transparent;cursor:pointer}
  input[type=range]::-webkit-slider-runnable-track{height:8px;border-radius:99px;
    background:linear-gradient(90deg,var(--accent2) calc(var(--pct)*1%),#1e1e2e calc(var(--pct)*1%))}
  input[type=range]::-webkit-slider-thumb{-webkit-appearance:none;width:22px;height:22px;
    border-radius:50%;background:var(--accent);box-shadow:0 0 8px var(--accent);margin-top:-7px;transition:transform .15s}
  input[type=range]:active::-webkit-slider-thumb{transform:scale(1.25)}
  .dpad{display:grid;grid-template-columns:repeat(3,76px);grid-template-rows:repeat(3,70px);gap:10px}
  .btn{background:var(--panel);border:1px solid var(--border);border-radius:14px;color:var(--text);
       font-size:.6rem;letter-spacing:1.5px;text-transform:uppercase;display:flex;flex-direction:column;
       align-items:center;justify-content:center;gap:5px;cursor:pointer;
       transition:background .1s,border-color .1s,transform .08s;user-select:none}
  .btn .ico{font-size:1.5rem;line-height:1}
  .btn:active,.btn.active{background:rgba(0,200,255,.12);border-color:var(--accent);color:var(--accent);transform:scale(.94)}
  .btn.stop-btn{border-color:rgba(255,64,96,.35);color:var(--red)}
  .btn.stop-btn:active{background:rgba(255,64,96,.12);border-color:var(--red)}
  .empty{pointer-events:none}
  footer{font-size:.6rem;color:#2a2a3a;letter-spacing:2px}
</style>
</head>
<body>
<h1>6WD Robot</h1>
<p class="subtitle">ESP32 · BTS7960 · WiFi</p>
<div class="statusbar">
  <div class="dot on" id="dot"></div>
  <span>STATUS</span>
  <span id="cmdlabel">READY</span>
</div>
<div class="speed-section">
  <div class="speed-header"><span>Speed</span><span id="speedDisplay">60</span></div>
  <input type="range" id="slider" min="60" max="255" value="60" style="--pct:0" oninput="onSpeed(this)">
</div>
<div class="dpad">
  <div class="empty"></div>
  <button class="btn" id="bF" onpointerdown="press('F',this)" onpointerup="release()" onpointerleave="release()">
    <span class="ico">▲</span>FORWARD</button>
  <div class="empty"></div>
  <button class="btn" id="bL" onpointerdown="press('L',this)" onpointerup="release()" onpointerleave="release()">
    <span class="ico">◀</span>LEFT</button>
  <button class="btn stop-btn" id="bS" onpointerdown="cmd('S')" ontouchstart="cmd('S')">
    <span class="ico">■</span>STOP</button>
  <button class="btn" id="bR" onpointerdown="press('R',this)" onpointerup="release()" onpointerleave="release()">
    <span class="ico">▶</span>RIGHT</button>
  <div class="empty"></div>
  <button class="btn" id="bB" onpointerdown="press('B',this)" onpointerup="release()" onpointerleave="release()">
    <span class="ico">▼</span>BACK</button>
  <div class="empty"></div>
</div>
<footer>6WD · LEFT 3 MOTORS — RIGHT 3 MOTORS</footer>
<script>
let activeBtn=null,busy=false;
function cmd(c){
  fetch('/'+c).catch(()=>{});
  document.getElementById('cmdlabel').textContent={F:'FORWARD',B:'BACKWARD',L:'LEFT',R:'RIGHT',S:'STOP'}[c]||c;
}
function press(c,btn){
  if(activeBtn)activeBtn.classList.remove('active');
  activeBtn=btn;btn.classList.add('active');cmd(c);
}
function release(){
  if(activeBtn){activeBtn.classList.remove('active');activeBtn=null;}cmd('S');
}
function onSpeed(el){
  const v=parseInt(el.value);
  const pct=Math.round((v-60)/(255-60)*100);
  el.style.setProperty('--pct',pct);
  document.getElementById('speedDisplay').textContent=v;
  if(!busy){busy=true;fetch('/SPD?v='+v).finally(()=>busy=false);}
}
</script>
</body>
</html>
)HTML";
  server.send(200, "text/html", html);
}

// =====================================================================
//  SETUP
// =====================================================================
void setup() {
  Serial.begin(115200);

  pinMode(L_REN,OUTPUT); pinMode(L_LEN,OUTPUT);
  pinMode(R_REN,OUTPUT); pinMode(R_LEN,OUTPUT);
  disableDrivers();

  ledcSetup(CH_L_FWD,PWM_FREQ,PWM_RES); ledcAttachPin(L_RPWM,CH_L_FWD);
  ledcSetup(CH_L_REV,PWM_FREQ,PWM_RES); ledcAttachPin(L_LPWM,CH_L_REV);
  ledcSetup(CH_R_FWD,PWM_FREQ,PWM_RES); ledcAttachPin(R_RPWM,CH_R_FWD);
  ledcSetup(CH_R_REV,PWM_FREQ,PWM_RES); ledcAttachPin(R_LPWM,CH_R_REV);
  writePWM(0,0);

  // tray servos: boot with the tray DOWN
  ledcSetup(CH_SERVO_A,50,16); ledcAttachPin(SERVO_A_PIN,CH_SERVO_A);
  ledcSetup(CH_SERVO_B,50,16); ledcAttachPin(SERVO_B_PIN,CH_SERVO_B);
  setTray(TRAY_DOWN_DEG);

  // start ramp task on core 0 (web server runs on core 1)
  rampMutex = xSemaphoreCreateMutex();
  xTaskCreatePinnedToCore(rampTask,"ramp",2048,NULL,1,NULL,0);
  xTaskCreatePinnedToCore(trayTask,"tray",2048,NULL,1,NULL,0);

  // start our own WiFi network (access point)
  WiFi.mode(WIFI_AP);
  if (WiFi.softAP(AP_SSID, AP_PASS)) {
    Serial.println("Access point started: " + String(AP_SSID));
    Serial.println("IP: " + WiFi.softAPIP().toString());   // 192.168.4.1
  } else {
    Serial.println("Access point FAILED to start");
  }

  server.on("/",   handleRoot);
  server.on("/F",  [](){ forward();   cors(); server.send(200,"text/plain","F"); });
  server.on("/B",  [](){ backward();  cors(); server.send(200,"text/plain","B"); });
  server.on("/L",  [](){ turnLeft();  cors(); server.send(200,"text/plain","L"); });
  server.on("/R",  [](){ turnRight(); cors(); server.send(200,"text/plain","R"); });
  server.on("/S",  [](){ stopCar();   cors(); server.send(200,"text/plain","S"); });
  server.on("/SPD",[](){
    if(server.hasArg("v")) targetSpeed=constrain(server.arg("v").toInt(),0,255);
    cors(); server.send(200,"text/plain",String(targetSpeed));
  });
  server.on("/TURNSPD",[](){
    if(server.hasArg("v")) turnSpeed=constrain(server.arg("v").toInt(),0,255);
    cors(); server.send(200,"text/plain",String(turnSpeed));
  });
  server.on("/TRAYUP",  [](){ trayTarget = TRAY_UP_DEG;   cors(); server.send(200,"text/plain","UP");   });
  server.on("/TRAYDOWN",[](){ trayTarget = TRAY_DOWN_DEG; cors(); server.send(200,"text/plain","DOWN"); });
  server.on("/TRAY",    [](){ cors(); server.send(200,"text/plain",String(trayAngle)); });   // read-only
  server.begin();
}

// =====================================================================
//  LOOP
// =====================================================================
void loop() {
  server.handleClient();
}
