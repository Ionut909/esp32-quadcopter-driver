/*
 * ============================================================
 *  DRONA ESP32 + MPU6050 — Control prin server Web WiFi
 *  Motoare: 4x Brushless 8520
 *  Drivere: MOSFET SI2302 + Diode 1N4148
 *  Alimentare: LiPo 3.7V -> MT3608 boost -> ESP32
 * ============================================================
 *
 *  CONEXIUNI:
 *  -------------------------------------------------------
 *  MPU6050:  VCC->3.3V  GND->GND  SCL->GPIO22  SDA->GPIO21
 *  Motor 1 (fata-stanga)   -> GPIO27
 *  Motor 2 (fata-dreapta)  -> GPIO14
 *  Motor 3 (spate-dreapta) -> GPIO12
 *  Motor 4 (spate-stanga)  -> GPIO13
 *
 *  CUM SE FOLOSESTE:
 *  -------------------------------------------------------
 *  1. Incarca codul pe ESP32
 *  2. Pe telefon: WiFi -> conecteaza la "Drona-ESP32"
 *     Parola: 12345678
 *  3. Deschide browser: http://192.168.4.1
 *  4. Apasa ARM si zboara!
 *
 *  BIBLIOTECI NECESARE (Library Manager):
 *    - MPU6050 by Electronic Cats
 *    - WiFi    (built-in)
 *    - WebServer (built-in)
 * ============================================================
 */

#include <WiFi.h>
#include <WebServer.h>
#include <Wire.h>
#include <MPU6050.h>

// ============================================================
//  CONFIGURARE WIFI ACCESS POINT
// ============================================================
const char* AP_SSID = "Drona-ESP32";
const char* AP_PASS = "12345678";

WebServer server(80);

// ============================================================
//  PINI MOTOARE
// ============================================================
#define PIN_M1  27   // Fata-Stanga  (CW)
#define PIN_M2  14   // Fata-Dreapta (CCW)
#define PIN_M3  12   // Spate-Dreapta(CW)
#define PIN_M4  13   // Spate-Stanga (CCW)

#define PWM_FREQ   20000   // 20kHz — potrivit pentru SI2302
#define PWM_RES    8       // 8 biti: 0-255
#define MOTOR_MIN  0
#define MOTOR_MAX  255
#define MOTOR_IDLE 30      // Minim de pornire in zbor

// ============================================================
//  PARAMETRI PID
// ============================================================
float Kp_pitch = 1.8,  Ki_pitch = 0.05, Kd_pitch = 0.9;
float Kp_roll  = 1.8,  Ki_roll  = 0.05, Kd_roll  = 0.9;
float Kp_yaw   = 2.5,  Ki_yaw   = 0.02, Kd_yaw   = 0.5;

// ============================================================
//  VARIABILE PID
// ============================================================
float pitch_error, roll_error, yaw_error;
float pitch_prev_error = 0, roll_prev_error = 0, yaw_prev_error = 0;
float pitch_integral   = 0, roll_integral   = 0, yaw_integral   = 0;
float pid_pitch, pid_roll, pid_yaw;

// ============================================================
//  MPU6050
// ============================================================
MPU6050 mpu;
float angle_pitch = 0, angle_roll = 0, angle_yaw = 0;
float gyro_pitch_offset = 0, gyro_roll_offset = 0, gyro_yaw_offset = 0;

// ============================================================
//  VARIABILE CONTROL WEB
//  Primite prin HTTP, aplicate in loop()
// ============================================================
int   cmd_throttle     = 0;    // 0..100  (de la joystick web)
float cmd_yaw          = 0;    // -100..+100
float cmd_pitch        = 0;    // -100..+100
float cmd_roll         = 0;    // -100..+100
bool  armed            = false;
unsigned long last_cmd_ms = 0;

#define WATCHDOG_MS  600   // Daca nu vine comanda in 600ms -> opreste

// Setpointuri PID calculate din comenzi
int   throttle = 0;
float sp_pitch = 0, sp_roll = 0, sp_yaw = 0;

// Timing
unsigned long last_loop_us = 0;
float dt = 0.004;

// ============================================================
//  PAGINA WEB — HTML + CSS + JS (stocata in Flash)
// ============================================================
const char INDEX_HTML[] PROGMEM = R"rawliteral(
<!DOCTYPE html>
<html lang="ro">
<head>
<meta charset="UTF-8">
<meta name="viewport" content="width=device-width,initial-scale=1,user-scalable=no">
<title>Drona</title>
<style>
*{margin:0;padding:0;box-sizing:border-box;-webkit-tap-highlight-color:rgba(0,0,0,0);}
html,body{height:100%;background:#111827;color:#fff;font-family:Arial,sans-serif;overflow:hidden;user-select:none;touch-action:none;}
#app{display:flex;flex-direction:column;height:100vh;padding:8px;}
#hdr{text-align:center;padding:4px 0 2px;}
#hdr h1{font-size:18px;letter-spacing:3px;color:#60a5fa;}
#st{font-size:12px;margin-top:2px;color:#6b7280;transition:color .3s;}
#pad{display:flex;flex:1;align-items:center;justify-content:space-around;}
.jw{display:flex;flex-direction:column;align-items:center;gap:6px;}
.jlbl{font-size:10px;color:#6b7280;text-align:center;line-height:1.4;}
.jb{width:148px;height:148px;border-radius:50%;background:rgba(255,255,255,0.05);border:2px solid rgba(255,255,255,0.15);position:relative;touch-action:none;cursor:pointer;}
.jk{position:absolute;width:54px;height:54px;border-radius:50%;background:radial-gradient(circle at 35% 35%,#93c5fd,#1d4ed8);box-shadow:0 0 14px rgba(147,197,253,.45);top:47px;left:47px;pointer-events:none;}
#btns{display:flex;flex-direction:column;align-items:center;gap:12px;}
.btn{padding:14px 20px;border-radius:12px;font-size:14px;font-weight:bold;min-width:88px;cursor:pointer;border:none;letter-spacing:.5px;transition:background .2s;}
#bArm{background:#166534;color:#d1fae5;}
#bArm.on{background:#991b1b;color:#fee2e2;}
#bStop{background:transparent;border:2px solid #dc2626;color:#dc2626;}
#vals{text-align:center;font-size:10px;color:#374151;padding:3px 0;}
</style>
</head>
<body>
<div id="app">
  <div id="hdr">
    <h1>&#9650; DRONA</h1>
    <div id="st">Se conecteaza...</div>
  </div>
  <div id="pad">
    <div class="jw">
      <div class="jb" id="jL"><div class="jk" id="kL"></div></div>
      <div class="jlbl">&#8593;&#8595; GAZ<br>&#8592;&#8594; YAW</div>
    </div>
    <div id="btns">
      <button class="btn" id="bArm" onclick="toggleArm()">ARM</button>
      <button class="btn" id="bStop" onclick="eStop()">STOP!</button>
    </div>
    <div class="jw">
      <div class="jb" id="jR"><div class="jk" id="kR"></div></div>
      <div class="jlbl">&#8593;&#8595; PITCH<br>&#8592;&#8594; ROLL</div>
    </div>
  </div>
  <div id="vals">T:0 Y:0 P:0 R:0</div>
</div>
<script>
var T=0,Y=0,P=0,R=0,arm=false;
var st=document.getElementById('st');
var vl=document.getElementById('vals');
var ba=document.getElementById('bArm');

function joy(bId,kId,isLeft){
  var b=document.getElementById(bId),k=document.getElementById(kId);
  var rad=74,kr=27,maxD=rad-kr;
  var tid=null,act=false;
  k.style.cssText='position:absolute;width:54px;height:54px;border-radius:50%;background:radial-gradient(circle at 35% 35%,#93c5fd,#1d4ed8);box-shadow:0 0 14px rgba(147,197,253,.45);top:'+(rad-kr)+'px;left:'+(rad-kr)+'px;pointer-events:none;';

  function mv(ex,ey){
    var rc=b.getBoundingClientRect();
    var dx=ex-(rc.left+rad),dy=ey-(rc.top+rad);
    var d=Math.sqrt(dx*dx+dy*dy);
    if(d>maxD){dx*=maxD/d;dy*=maxD/d;}
    k.style.left=(rad-kr+dx)+'px';
    k.style.top=(rad-kr+dy)+'px';
    var nx=Math.round(dx/maxD*100),ny=Math.round(dy/maxD*100);
    if(isLeft){T=Math.max(0,-ny);Y=nx;}
    else{P=-ny;R=nx;}
  }
  function rst(){
    k.style.left=(rad-kr)+'px';k.style.top=(rad-kr)+'px';
    if(isLeft){T=0;Y=0;}else{P=0;R=0;}
  }

  b.addEventListener('touchstart',function(e){e.preventDefault();if(tid===null){tid=e.changedTouches[0].identifier;mv(e.changedTouches[0].clientX,e.changedTouches[0].clientY);}},{passive:false});
  b.addEventListener('touchmove',function(e){e.preventDefault();for(var i=0;i<e.changedTouches.length;i++){if(e.changedTouches[i].identifier===tid){mv(e.changedTouches[i].clientX,e.changedTouches[i].clientY);break;}}},{passive:false});
  b.addEventListener('touchend',function(e){for(var i=0;i<e.changedTouches.length;i++){if(e.changedTouches[i].identifier===tid){tid=null;rst();break;}}},{passive:false});
  b.addEventListener('mousedown',function(e){act=true;mv(e.clientX,e.clientY);});
  document.addEventListener('mousemove',function(e){if(act)mv(e.clientX,e.clientY);});
  document.addEventListener('mouseup',function(){if(act){act=false;rst();}});
}

joy('jL','kL',true);
joy('jR','kR',false);

var cool=false;
function toggleArm(){
  if(cool)return;cool=true;setTimeout(function(){cool=false;},400);
  arm=!arm;
  ba.textContent=arm?'DISARM':'ARM';
  ba.className=arm?'btn on':'btn';
  fetch('/arm?v='+(arm?1:0)).catch(function(){});
}
function eStop(){
  arm=false;T=0;Y=0;P=0;R=0;
  ba.textContent='ARM';ba.className='btn';
  fetch('/stop').catch(function(){});
}

var fail=0;
setInterval(function(){
  fetch('/ctrl?t='+Math.round(T)+'&y='+Math.round(Y)+'&p='+Math.round(P)+'&r='+Math.round(R))
    .then(function(r){
      if(r.ok){
        fail=0;
        st.textContent=arm?'🟢 ARMATA — zbor activ':'🔵 Conectat';
        st.style.color=arm?'#4ade80':'#60a5fa';
      }
    }).catch(function(){
      fail++;
      if(fail>4){st.textContent='🔴 Conexiune pierduta!';st.style.color='#f87171';}
    });
  vl.textContent='T:'+Math.round(T)+' Y:'+Math.round(Y)+' P:'+Math.round(P)+' R:'+Math.round(R);
},50);
</script>
</body>
</html>
)rawliteral";

// ============================================================
//  MOTOARE — LEDC (compatibil ESP32 Core v3.x)
// ============================================================
void setMotor(int pin, int val) {
  ledcWrite(pin, constrain(val, MOTOR_MIN, MOTOR_MAX));
}
void stopAllMotors() {
  ledcWrite(PIN_M1,0); ledcWrite(PIN_M2,0);
  ledcWrite(PIN_M3,0); ledcWrite(PIN_M4,0);
}
void initMotors() {
  ledcAttach(PIN_M1, PWM_FREQ, PWM_RES);
  ledcAttach(PIN_M2, PWM_FREQ, PWM_RES);
  ledcAttach(PIN_M3, PWM_FREQ, PWM_RES);
  ledcAttach(PIN_M4, PWM_FREQ, PWM_RES);
  stopAllMotors();
}

// ============================================================
//  MPU6050 — Calibrare
// ============================================================
void calibrateMPU() {
  Serial.println("Calibrare giroscop... Tine drona orizontal!");
  delay(2000);
  long gx=0, gy=0, gz=0;
  for (int i=0; i<500; i++) {
    int16_t ax,ay,az,gX,gY,gZ;
    mpu.getMotion6(&ax,&ay,&az,&gX,&gY,&gZ);
    gx+=gX; gy+=gY; gz+=gZ;
    delay(2);
  }
  gyro_pitch_offset = gx/500.0;
  gyro_roll_offset  = gy/500.0;
  gyro_yaw_offset   = gz/500.0;
  Serial.println("Calibrare finalizata.");
}

// ============================================================
//  MPU6050 — Citire + Filtru Complementar (98% gyro + 2% acc)
// ============================================================
void readMPU() {
  int16_t ax,ay,az,gx,gy,gz;
  mpu.getMotion6(&ax,&ay,&az,&gx,&gy,&gz);

  float acc_pitch = atan2((float)ay,(float)az) * 180.0/PI;
  float acc_roll  = atan2((float)ax,(float)az) * 180.0/PI;

  float gp  = ((float)gx - gyro_pitch_offset) / 131.0;
  float gr  = ((float)gy - gyro_roll_offset)  / 131.0;
  float gyaw= ((float)gz - gyro_yaw_offset)   / 131.0;

  angle_pitch = 0.98*(angle_pitch + gp*dt)   + 0.02*acc_pitch;
  angle_roll  = 0.98*(angle_roll  + gr*dt)   + 0.02*acc_roll;
  angle_yaw  += gyaw * dt;
}

// ============================================================
//  PID
// ============================================================
void computePID() {
  pitch_error = sp_pitch - angle_pitch;
  roll_error  = sp_roll  - angle_roll;
  yaw_error   = sp_yaw   - angle_yaw;

  pitch_integral = constrain(pitch_integral + pitch_error*dt, -50, 50);
  roll_integral  = constrain(roll_integral  + roll_error*dt,  -50, 50);
  yaw_integral   = constrain(yaw_integral   + yaw_error*dt,   -50, 50);

  pid_pitch = Kp_pitch*pitch_error + Ki_pitch*pitch_integral + Kd_pitch*(pitch_error-pitch_prev_error)/dt;
  pid_roll  = Kp_roll *roll_error  + Ki_roll *roll_integral  + Kd_roll *(roll_error -roll_prev_error )/dt;
  pid_yaw   = Kp_yaw  *yaw_error   + Ki_yaw  *yaw_integral   + Kd_yaw  *(yaw_error  -yaw_prev_error  )/dt;

  pitch_prev_error = pitch_error;
  roll_prev_error  = roll_error;
  yaw_prev_error   = yaw_error;
}

// ============================================================
//  MIX MOTOARE — configuratie X
//
//       M2(CCW) --[FATA]-- M1(CW)
//          |                  |
//          |        X         |
//          |                  |
//       M3(CW) --[SPATE]-- M4(CCW)
// ============================================================
void mixMotors() {
  if (!armed || throttle < 10) {
    stopAllMotors();
    pitch_integral=0; roll_integral=0; yaw_integral=0;
    return;
  }
  int base = throttle + MOTOR_IDLE;
  setMotor(PIN_M1, base + pid_pitch - pid_roll - pid_yaw);
  setMotor(PIN_M2, base + pid_pitch + pid_roll + pid_yaw);
  setMotor(PIN_M3, base - pid_pitch - pid_roll + pid_yaw);
  setMotor(PIN_M4, base - pid_pitch + pid_roll - pid_yaw);
}

// ============================================================
//  HANDLERE WEB
// ============================================================
void handleRoot() {
  server.send_P(200, "text/html", INDEX_HTML);
}

void handleControl() {
  // Primeste: /ctrl?t=50&y=-20&p=10&r=5
  if (server.hasArg("t")) cmd_throttle = constrain(server.arg("t").toInt(), 0,    100);
  if (server.hasArg("y")) cmd_yaw      = constrain(server.arg("y").toInt(), -100, 100);
  if (server.hasArg("p")) cmd_pitch    = constrain(server.arg("p").toInt(), -100, 100);
  if (server.hasArg("r")) cmd_roll     = constrain(server.arg("r").toInt(), -100, 100);
  last_cmd_ms = millis();
  server.send(200, "text/plain", "OK");
}

void handleArm() {
  if (server.hasArg("v")) {
    armed = (server.arg("v").toInt() == 1);
    if (!armed) { stopAllMotors(); cmd_throttle=0; }
    Serial.println(armed ? "ARMATA! Atentie!" : "Dezarmata.");
  }
  server.send(200, "text/plain", "OK");
}

void handleStop() {
  armed=false; cmd_throttle=0; cmd_yaw=0; cmd_pitch=0; cmd_roll=0;
  stopAllMotors();
  pitch_integral=0; roll_integral=0; yaw_integral=0;
  Serial.println("STOP DE URGENTA!");
  server.send(200, "text/plain", "OK");
}

// ============================================================
//  SETUP
// ============================================================
void setup() {
  Serial.begin(115200);
  Serial.println("\n=== DRONA ESP32 — Web Control ===");

  // Motoare
  initMotors();
  Serial.println("[OK] Motoare initializate.");

  // MPU6050
  Wire.begin(21, 22);
  mpu.initialize();
  mpu.setFullScaleGyroRange(MPU6050_GYRO_FS_250);
  mpu.setFullScaleAccelRange(MPU6050_ACCEL_FS_2);
  if (mpu.testConnection()) {
    Serial.println("[OK] MPU6050 conectat.");
  } else {
    Serial.println("[ERR] MPU6050 negasit! Verifica SDA/SCL.");
  }
  calibrateMPU();

  // WiFi Access Point
  WiFi.softAP(AP_SSID, AP_PASS);
  Serial.print("[OK] WiFi AP pornit — SSID: ");
  Serial.println(AP_SSID);
  Serial.print("[OK] Deschide in browser: http://");
  Serial.println(WiFi.softAPIP());

  // Rute server
  server.on("/",      handleRoot);
  server.on("/ctrl",  handleControl);
  server.on("/arm",   handleArm);
  server.on("/stop",  handleStop);
  server.begin();
  Serial.println("[OK] Server web pornit.\n");
  Serial.println("--- Pasi conectare ---");
  Serial.println("1. Telefon -> WiFi -> 'Drona-ESP32' (parola: 12345678)");
  Serial.println("2. Browser -> http://192.168.4.1");
  Serial.println("3. Apasa ARM, ridica gaz (stick stanga sus)\n");

  last_loop_us = micros();
  last_cmd_ms  = millis();
}

// ============================================================
//  LOOP
// ============================================================
void loop() {
  // 1. Trateaza requesturile web (prioritate mare)
  server.handleClient();

  // 2. Calculeaza dt precis
  unsigned long now = micros();
  dt = (float)(now - last_loop_us) / 1000000.0f;
  dt = constrain(dt, 0.001f, 0.05f);
  last_loop_us = now;

  // 3. WATCHDOG — opreste daca telefonul s-a deconectat
  if (armed && (millis() - last_cmd_ms > WATCHDOG_MS)) {
    armed = false;
    stopAllMotors();
    Serial.println("[WATCHDOG] Comanda pierduta -> motoare oprite!");
  }

  // 4. Aplica comenzile web la variabilele de control
  //    cmd_throttle: 0..100 -> throttle 0..200
  //    cmd_*:      -100..+100 -> grade / grade-per-sec
  throttle = map(cmd_throttle, 0, 100, 0, 200);
  sp_yaw   = cmd_yaw   / 100.0f * 30.0f;   // ±30 grade/s
  sp_pitch = cmd_pitch / 100.0f * 15.0f;   // ±15 grade
  sp_roll  = cmd_roll  / 100.0f * 15.0f;   // ±15 grade

  // 5. Citeste senzor
  readMPU();

  // 6. PID + Mix motoare
  if (armed) computePID();
  mixMotors();

  // 7. Debug Serial la fiecare 500ms
  static unsigned long dbg_ms = 0;
  if (millis() - dbg_ms > 500) {
    dbg_ms = millis();
    Serial.printf("Arm:%d Thr:%d P:%.1f R:%.1f Y:%.1f Tel:%d\n",
      (int)armed, throttle,
      angle_pitch, angle_roll, angle_yaw,
      WiFi.softAPgetStationNum());
  }

  // 8. Mica pauza — lasa WiFi sa respire
  delayMicroseconds(300);
}

/*
 * ============================================================
 *  GHID DE TUNING PID (motoare 8520, cadru ~80-120g)
 * ============================================================
 *
 *  PAS 1 — Fara elice, verifica Serial Monitor:
 *    - Inclina drona -> P/R/Y se schimba logic?
 *    - Arm + Throttle mic -> motoarele pornesc lin?
 *
 *  PAS 2 — Tuning Kp (creste pana vibra, da inapoi la 60%):
 *    Kp_pitch / Kp_roll: incepe cu 1.0, creste cu 0.3
 *
 *  PAS 3 — Tuning Kd (elimina vibratia rapida):
 *    Kd_pitch / Kd_roll: incepe cu 0.5, creste cu 0.2
 *
 *  PAS 4 — Ki mic (corecteaza deriva constanta):
 *    Ki_*: lasa 0.01-0.05, creste doar daca deriva
 *
 *  VALORI INITIALE BUNE pentru motoare 8520:
 *    Kp=1.8  Ki=0.05  Kd=0.9
 *
 *  SIGURANTA:
 *    - Testeaza INTOTDEAUNA fara elice prima data!
 *    - Butonul STOP opreste imediat toate motoarele
 *    - Daca telefonul se deconecteaza, motoarele se opresc
 *      automat dupa 600ms (WATCHDOG)
 * ============================================================
 */
