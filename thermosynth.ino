#include "max6675.h"  // from adafruit
#include <ESP8266WiFi.h>

const char *ssid = "Galactic Gateway";
const char *password = "bhusanur@123";

WiFiServer server(273);  // boltzman constant in eV
String header;

const int heater = 5;  // SSR
bool heaterOn = false;
bool masterPower = false;  // hard cutoff for the heater
float current = 0.0;
unsigned long lastSample = 0;

const float maxlimit = 450.0;
const float minlimit = 20.0;

unsigned long currentTime = 0;
unsigned long previousTime = 0;
const long timeoutTime = 200;

const int thermoDO = 12;
const int thermoCS = 15;
const int thermoCLK = 14;
MAX6675 thermocouple(thermoCLK, thermoCS, thermoDO);

float target = 0;
float output = 0;
float Kp = 1;
float Ki = 0.005;
float Kd = 20;
const float dt = 0.5;  // PID timestep in seconds
float integral = 0;
float lastError = 0;
float derivative = 0;
const float dA = 0.15f;  // coeff for ~3 s smoothing at 0.5 s steps; avoid sensor noise for derivative
const float h = 1.71;        //2.14 for max scale pid output after normalization 100*(ouput/100)^c where max value of c is h + 1 = 3.14

// for progressbar
float p = 0;
float i = 0;
float d = 0;

float computePID(float error) {
  // if (fabsf(error) <= 10.0f ) {
  //       integral += error * dt;
  //       integral = constrain(integral, -100.0 / Ki, 100.0 / Ki); 
  //   }
  integral += error * dt;
  integral = constrain(integral, -100, 100.0 / Ki);  // windup; allowed negative 
  derivative += dA * ((error - lastError) / dt - derivative);
  float P = error * Kp;
  float I = integral * Ki;
  float D = derivative * Kd;
  lastError = error;

  p = P;
  i = I;
  d = D;

  return constrain(P + I + D, 0, 100);  // limit to 0-100 % of output
}


float computeScale(float Temp, float h) {  // in C, and h is max power - 1
  // Clamp temperature to the valid domain [40.0, 380.0]
  if (Temp < 40.0f) Temp = 40.0f;
  if (Temp > 380.0f) Temp = 380.0f;

  float gain = sqrtf(2.7122f - 0.004172f * Temp);
  float loss = 0.0761f - 0.001749f * Temp;

  float abs_loss = fabsf(loss);

  float num = gain + loss;
  float den = gain + abs_loss;
  // $$c(T) = 1 + h \cdot \frac{\sqrt{2.7122 - 0.004172 \cdot T} - 0.001749 \cdot T + 0.0761}{\sqrt{2.7122 - 0.004172 \cdot T} + 0.001749 \cdot T - 0.0761}$$ computed from experiment

  return constrain(1.0f + h * (num / den), 1, 1 + h);  // probably unnecessary but prevents unforseen bugs
}


const unsigned long window = 2000;  // 2s for sliding window for SSR [time proportions]
unsigned long lastWindow = 0;

void setup() {
  Serial.begin(9600);

  pinMode(heater, OUTPUT);
  digitalWrite(heater, LOW);

  delay(500);  // stabilize MAX

  Serial.print("Connecting to ");
  Serial.println(ssid);
  WiFi.hostname("Thermosynth");
  WiFi.begin(ssid, password);
  while (WiFi.status() != WL_CONNECTED) {
    delay(500);
    Serial.print(".");
  }

  Serial.println("\nWiFi connected.");
  Serial.print("IP address: ");
  Serial.println(WiFi.localIP());
  server.begin();
  lastWindow = millis();
}

void loop() {
  // WARNING: do NOT use ANY delay() in loop()
  //-----------------------------------------------------------------------------------------------------------------------------
  if (millis() - lastSample >= 500) {
    lastSample = millis();
    current = thermocouple.readCelsius();
    if (isnan(current) || current >= maxlimit) {
      heaterOn = false; 
      masterPower = false;  // safety trigger cuts master power
      output = 0;
      integral = 0;
      lastError = 0;
      digitalWrite(heater, LOW);  // deadman
      Serial.println("SAFETY CUTOFF: Sensor Fault or Over-temperature!");
      return;
    }
    Kp = (50 + current) / 150;  // dynamic kp
    float error = target - current;
    if (error > 60) {
      output = 100;
      integral = 0;
      lastError = error;
      p = 100;
      i = 0;
      d = 0;
    } else if (error < -20) {
      output = 0;
      integral = 0;
      lastError = error;
      p = 0;
      i = 0;
      d = 0;
    } else {
      output = computePID(error);
      output = 100.0f * powf(output / 100.0f, computeScale(current, h));  // low output is punished much more than high output for k>1
    }
  }
  //--------------------------------------------------------------------------------------------------------------------------------------------------
  unsigned long elapsed = millis() - lastWindow;
  if (elapsed >= window) {
    lastWindow = millis();
    elapsed = 0;
  }

  if ((elapsed * 100.0f / window <= output) && masterPower) {  // master power subjugates heater control
    digitalWrite(heater, HIGH);
    heaterOn = true;
  } else {
    digitalWrite(heater, LOW);
    heaterOn = false;
    p = 0;
    i = 0;
    d = 0;
  }
  //------------------------------------------------------------------------------------------------------------------------------------------------------
  WiFiClient client = server.available();

  if (client) {
    String currentLine = "";
    currentTime = millis();
    previousTime = currentTime;

    while (client.connected() && currentTime - previousTime <= timeoutTime) {
      currentTime = millis();
      if (client.available()) {
        char c = client.read();
        header += c;
        if (c == '\n') {
          if (currentLine.length() == 0) {

            if (header.indexOf("GET /status") >= 0) {
              client.println("HTTP/1.1 200 OK");
              client.println("Content-type: application/json");
              client.println("Connection: close\n");

              client.print("{\"temp\":");
              client.print(current, 1);
              client.print(",\"target\":");
              client.print(target, 1);
              client.print(",\"heater\":");
              client.print(heaterOn ? "true" : "false");
              client.print(",\"masterPower\":");
              client.print(masterPower ? "true" : "false");
              client.print(",\"output\":");
              client.print(output, 1);
              client.print(",\"p\":");
              client.print(p, 2);
              client.print(",\"i\":");
              client.print(i, 2);
              client.print(",\"d\":");
              client.print(d, 2);
              client.print(",\"kp\":");
              client.print(Kp, 2);
              client.print(",\"ki\":");
              client.print(Ki, 2);
              client.print(",\"kd\":");
              client.print(Kd, 2);
              client.print(",\"uptime\":");
              client.print(millis() / 1000);
              client.print(",\"rssi\":");
              client.print(WiFi.RSSI());
              client.print("}");
              break;
            }

            // API
            if (header.indexOf("GET /set_target?t=") >= 0) {
              int start = header.indexOf("t=") + 2;
              int end = header.indexOf(" ", start);
              float rawTarget = header.substring(start, end).toFloat();
              target = constrain(rawTarget, minlimit, maxlimit);
              client.println("HTTP/1.1 200 OK\nContent-type: text/plain\nConnection: close\n\nOK");
              break;
            }

            if (header.indexOf("GET /power/toggle") >= 0) {
              masterPower = !masterPower;
              client.println("HTTP/1.1 200 OK\nContent-type: text/plain\nConnection: close\n\nOK");
              break;
            }

            // main dashboard
            client.println("HTTP/1.1 200 OK");
            client.println("Content-type:text/html");
            client.println("Cache-Control: max-age=86400");
            client.println("Connection: close\n");

            client.print(R"rawliteral(
<!DOCTYPE html>
<html lang="en">
<head>
  <meta charset="UTF-8">
  <meta name="viewport" content="width=device-width, initial-scale=1.0">
  <title>Thermosynth</title>
  <link rel="preconnect" href="https://fonts.googleapis.com">
  <link rel="preconnect" href="https://fonts.gstatic.com" crossorigin>
  <link href="https://fonts.googleapis.com/css2?family=Inter:wght@400;500;600;700&display=swap" rel="stylesheet">
  <script src="https://cdn.jsdelivr.net/npm/chart.js"></script>
  <style>
    :root {
      --bg: #0a0a0a;
      --card-bg: #141414;
      --border: rgba(255,255,255,0.06);
      --text-main: #ededed;
      --text-muted: #888888;
      --accent: #2563eb;
      --radius: 20px;
    }
    
    body {
      margin: 0;
      padding: 24px;
      font-family: 'Inter', sans-serif;
      background-color: var(--bg);
      color: var(--text-main);
      display: flex;
      justify-content: center;
      -webkit-font-smoothing: antialiased;
    }

    .container {
      width: 100%;
      max-width: 900px;
      display: grid;
      grid-template-columns: repeat(6, 1fr);
      gap: 16px;
    }

    .bento {
      background: var(--card-bg);
      border-radius: var(--radius);
      border: 1px solid var(--border);
      padding: 24px;
      box-shadow: 0 8px 32px rgba(0,0,0,0.2);
      display: flex;
      flex-direction: column;
      position: relative;
      overflow: hidden;
    }

    .label {
      font-size: 0.75rem;
      text-transform: uppercase;
      letter-spacing: 0.05em;
      color: var(--text-muted);
      font-weight: 600;
      margin-bottom: 12px;
    }

    .span-3 { grid-column: span 3; }
    .span-2 { grid-column: span 2; }
    .span-6 { grid-column: span 6; }

    .temp-value {
      font-size: 3.5rem;
      font-weight: 700;
      line-height: 1;
      background: linear-gradient(135deg, #ffffff 0%, #a1a1aa 100%);
      -webkit-background-clip: text;
      -webkit-text-fill-color: transparent;
      margin-bottom: 4px;
    }
    
    .temp-sub {
      font-size: 0.8rem;
      color: var(--text-muted);
      margin-top: 4px;
      font-weight: 500;
    }

    .target-wrapper {
      display: flex;
      flex-direction: column;
      gap: 12px;
      margin-top: auto;
    }

    .target-controls {
      display: flex;
      align-items: center;
      gap: 12px;
    }
    
    .btn {
      background: rgba(255,255,255,0.05);
      border: 1px solid var(--border);
      color: var(--text-main);
      width: 40px;
      height: 40px;
      border-radius: 12px;
      font-size: 1.2rem;
      cursor: pointer;
      display: flex;
      align-items: center;
      justify-content: center;
      transition: all 0.2s;
    }
    .btn:hover { background: rgba(255,255,255,0.1); }
    .btn:active { transform: scale(0.95); }
    
    .fire-btn {
      width: 100%;
      height: 40px;
      background: var(--accent);
      color: white;
      font-size: 1rem;
      font-weight: 600;
      border: none;
    }
    .fire-btn:hover { background: #1d4ed8; }

    .target-input {
      background: transparent;
      border: none;
      color: var(--text-main);
      font-size: 2rem;
      font-weight: 600;
      font-family: 'Inter', sans-serif;
      width: 80px;
      text-align: center;
      outline: none;
    }

    .card-header {
      display: flex;
      justify-content: space-between;
      align-items: center;
      margin-bottom: 12px;
    }
    .card-header .label { margin-bottom: 0; }

    .fx-toggle-btn {
      width: auto;
      height: 26px;
      padding: 0 10px;
      font-size: 0.8rem;
      font-family: monospace;
      font-style: italic;
      border-radius: 8px;
      color: var(--text-muted);
    }
    .fx-toggle-btn.active {
      background: var(--accent);
      color: white;
      border-color: var(--accent);
    }

    .fx-panel {
      display: flex;
      flex-direction: column;
      gap: 10px;
      background: rgba(0, 0, 0, 0.25);
      border: 1px solid var(--border);
      border-radius: 12px;
      padding: 12px;
    }

    .fx-row {
      display: flex;
      align-items: center;
      gap: 8px;
    }

    .fx-prefix {
      font-family: monospace;
      font-size: 0.9rem;
      color: var(--text-muted);
      white-space: nowrap;
    }

    .fx-input {
      background: rgba(255, 255, 255, 0.05);
      border: 1px solid var(--border);
      border-radius: 8px;
      color: var(--text-main);
      font-family: monospace;
      font-size: 0.95rem;
      padding: 6px 10px;
      width: 100%;
      outline: none;
      box-sizing: border-box;
    }
    .fx-input:focus { border-color: var(--accent); }
    .fx-input-sm { width: 65px; text-align: center; }

    .calc-keys {
      display: grid;
      grid-template-columns: repeat(6, 1fr);
      gap: 4px;
    }

    .calc-key {
      background: rgba(255, 255, 255, 0.04);
      border: 1px solid var(--border);
      color: var(--text-main);
      border-radius: 6px;
      padding: 5px 0;
      font-family: monospace;
      font-size: 0.78rem;
      cursor: pointer;
      transition: background 0.15s;
    }
    .calc-key:hover { background: rgba(255, 255, 255, 0.12); }

    .fx-meta {
      display: flex;
      justify-content: space-between;
      align-items: center;
      font-size: 0.72rem;
      color: var(--text-muted);
      font-family: monospace;
    }
    .fx-status-running { color: #10b981; font-weight: 600; }
    .fx-status-error { color: #ef4444; font-weight: 600; }

    .power-status-wrapper {
      display: flex; 
      align-items: center; 
      justify-content: space-between; 
      margin-top: auto;
    }

    .heater-status {
      font-size: 2rem;
      font-weight: 700;
      transition: color 0.3s;
      user-select: none;
    }
    .status-on { color: #10b981; }
    .status-off { color: #ef4444; }

    .power-btn {
      width: auto;
      padding: 0 20px;
      font-size: 0.9rem;
      font-weight: 600;
      text-transform: uppercase;
      letter-spacing: 0.05em;
    }
    
    .power-btn-shutdown { background: #ef4444; color: white; border-color: #ef4444; }
    .power-btn-shutdown:hover { background: #dc2626; }

    .pid-val {
      font-size: 2rem;
      font-weight: 600;
      margin-bottom: 12px;
    }
    
    .progress-bg {
      width: 100%;
      height: 8px;
      background: rgba(255,255,255,0.05);
      border-radius: 4px;
      overflow: hidden;
      margin-top: auto;
      display: flex;
    }
    
    .progress-fill {
      height: 100%;
      width: 0%;
      transition: width 0.3s ease;
    }

    /* PID Component Colors */
    .color-p { color: #a7f3d0 !important; }
    .color-i { color: #bfdbfe !important; }
    .color-d { color: #fed7aa !important; }
    .bg-p { background-color: #a7f3d0; }
    .bg-i { background-color: #bfdbfe; }
    .bg-d { background-color: #fed7aa; }

    .k-val {
      font-size: 1.5rem;
      font-weight: 500;
      margin-top: auto;
    }

    .graph-header {
      display: flex;
      justify-content: space-between;
      align-items: center;
      margin-bottom: 12px;
    }
    .graph-header .label { margin-bottom: 0; }
    .download-btn {
      width: 32px;
      height: 32px;
      font-size: 1rem;
      flex-shrink: 0;
    }

    .graph-scroll-wrapper {
      width: 100%;
      overflow-x: auto;
      scrollbar-width: none; 
      -ms-overflow-style: none; 
    }
    .graph-scroll-wrapper::-webkit-scrollbar { display: none; }
    .graph-container {
      height: 240px;
      width: 100%;
    }

    .footer {
      display: flex;
      justify-content: space-between;
      padding: 12px 24px;
      background: transparent;
      border: 1px solid var(--border);
      border-radius: 16px;
      font-size: 0.8rem;
      color: var(--text-muted);
    }
    .footer-item strong { color: var(--text-main); margin-left: 6px; }

    @media (max-width: 768px) {
      .span-3, .span-2 { grid-column: span 6; }
      .footer { flex-direction: column; gap: 8px; text-align: center; }
    }
  </style>
</head>
<body>

  <div class="container">
    
    <div class="bento span-3">
      <div class="label">Current Temperature</div>
      <div class="temp-value" id="dom-temp">--.-°C</div>
      <div class="temp-sub" id="dom-temp-sub">-- K | -- °F</div>
    </div>

    <div class="bento span-3">
      <div class="card-header">
        <div class="label">Target Temperature</div>
        <button class="btn fx-toggle-btn" id="dom-fx-btn" onclick="App.toggleFxMode()" title="Toggle T(t) Function Mode">f(x)</button>
      </div>
      
      <div class="target-wrapper">
        <!-- Standard Static Target Mode -->
        <div class="target-controls" id="dom-static-controls">
          <button class="btn" onclick="App.adjTarget(-1)">-</button>
          <input type="number" id="dom-target" class="target-input" value="220">
          <button class="btn" onclick="App.adjTarget(1)">+</button>
          <span style="font-size: 1.2rem; font-weight:600; color:var(--text-muted)">°C</span>
        </div>
        <div class="fx-meta" id="dom-static-bounds">
          <span>&forall;t : 40 &le; T(t) &le; 400</span>
          <span id="dom-setpoint-tag"></span>
        </div>

        <!-- Function T(t) Mode -->
        <div class="fx-panel" id="dom-fx-panel" style="display: none;">
          <div class="fx-row">
            <span class="fx-prefix">T(t) =</span>
            <input type="text" id="dom-fx-expr" class="fx-input" placeholder="e.g. 100 + 80*sin(t/2)" value="100 + 50*sin(t)">
          </div>

          <div class="calc-keys">
            <button type="button" class="calc-key" onclick="App.insertToken('t')">t</button>
            <button type="button" class="calc-key" onclick="App.insertToken('sin(')">sin</button>
            <button type="button" class="calc-key" onclick="App.insertToken('cos(')">cos</button>
            <button type="button" class="calc-key" onclick="App.insertToken('exp(')">exp</button>
            <button type="button" class="calc-key" onclick="App.insertToken('ln(')">ln</button>
            <button type="button" class="calc-key" onclick="App.insertToken('^')">^</button>
          </div>

          <div class="fx-row" style="justify-content: space-between;">
            <div class="fx-row">
              <span class="fx-prefix">t:</span>
              <input type="number" id="dom-fx-start" class="fx-input fx-input-sm" value="0" step="0.5">
              <span class="fx-prefix">to</span>
              <input type="number" id="dom-fx-end" class="fx-input fx-input-sm" value="10" step="0.5">
              <span class="fx-prefix">min</span>
            </div>
            <div class="fx-row">
              <span class="fx-prefix">dt=</span>
              <input type="number" id="dom-fx-dt" class="fx-input fx-input-sm" value="0.1" step="0.05" min="0.02">
              <span class="fx-prefix">m</span>
            </div>
          </div>

          <div class="fx-meta">
            <span>&forall;t : 40 &le; T(t) &le; 400</span>
            <span id="dom-fx-status">Idle</span>
          </div>
        </div>

        <button class="btn fire-btn" id="dom-fire-btn" onclick="App.fireTarget()">Fire</button>
      </div>
    </div>

    <div class="bento span-3">
      <div class="label">System Power & Heater</div>
      <div class="power-status-wrapper">
        <div class="heater-status status-off" id="dom-heater">OFF</div>
        <button class="btn power-btn" id="dom-power-btn" onclick="App.togglePower()">Power</button>
      </div>
    </div>

    <div class="bento span-3">
      <div class="label">PID Output</div>
      <div class="pid-val"><span id="dom-output">--.-</span>%</div>
      <div class="progress-bg">
        <div class="progress-fill bg-p" id="dom-p-bar"></div>
        <div class="progress-fill bg-i" id="dom-i-bar"></div>
        <div class="progress-fill bg-d" id="dom-d-bar"></div>
      </div>
    </div>

    <div class="bento span-2">
      <div class="label">Kp</div>
      <div class="k-val color-p" id="dom-kp">-</div>
    </div>
    <div class="bento span-2">
      <div class="label">Ki</div>
      <div class="k-val color-i" id="dom-ki">-</div>
    </div>
    <div class="bento span-2">
      <div class="label">Kd</div>
      <div class="k-val color-d" id="dom-kd">-</div>
    </div>

    <div class="bento span-6">
      <div class="graph-header">
        <div class="label">Temperature History</div>
        <button class="btn download-btn" onclick="App.downloadCSV()" title="Download log as CSV">&#8681;</button>
      </div>
      <div class="graph-scroll-wrapper">
        <div class="graph-container" id="graph-container">
          <canvas id="chart"></canvas>
        </div>
      </div>
    </div>

    <div class="footer span-6">
      <div class="footer-item">WiFi <strong id="dom-ip">Loading...</strong></div>
      <div class="footer-item">RSSI <strong id="dom-rssi">-- dBm</strong></div>
      <div class="footer-item">Sample Rate <strong>4 Hz</strong></div>
      <div class="footer-item">Uptime <strong id="dom-uptime">--:--:--</strong></div>
    </div>

  </div>

  <script>

    const State = {
      heaterOn: false,
      masterPower: false,
      targetLoaded: false,
      startTime: Date.now(),
      activeTarget: null,
      lastPlottedTarget: null,
      fxMode: false,
      fxTimer: null,
      fxCompiled: null,
      fxStartRealMs: 0,
      fxStartT: 0,
      fxEndT: 10
    };

    const DOM = {
      temp: document.getElementById('dom-temp'),
      tempSub: document.getElementById('dom-temp-sub'),
      target: document.getElementById('dom-target'),
      heater: document.getElementById('dom-heater'),
      powerBtn: document.getElementById('dom-power-btn'),
      output: document.getElementById('dom-output'),
      pBar: document.getElementById('dom-p-bar'),
      iBar: document.getElementById('dom-i-bar'),
      dBar: document.getElementById('dom-d-bar'),
      kp: document.getElementById('dom-kp'),
      ki: document.getElementById('dom-ki'),
      kd: document.getElementById('dom-kd'),
      ip: document.getElementById('dom-ip'),
      rssi: document.getElementById('dom-rssi'),
      uptime: document.getElementById('dom-uptime'),
      fxBtn: document.getElementById('dom-fx-btn'),
      staticControls: document.getElementById('dom-static-controls'),
      staticBounds: document.getElementById('dom-static-bounds'),
      setpointTag: document.getElementById('dom-setpoint-tag'),
      fxPanel: document.getElementById('dom-fx-panel'),
      fxExpr: document.getElementById('dom-fx-expr'),
      fxStart: document.getElementById('dom-fx-start'),
      fxEnd: document.getElementById('dom-fx-end'),
      fxDt: document.getElementById('dom-fx-dt'),
      fxStatus: document.getElementById('dom-fx-status'),
      fireBtn: document.getElementById('dom-fire-btn')
    };

    const Graph = {
      instance: null,
      lastGraphTime: 0,
      pxPerPoint: 4,
      history: [],
      pointRadii: [],
      pointColors: [],

      init() {
        this.container = document.getElementById('graph-container');
        this.wrapper = this.container.parentElement;
        const ctx = document.getElementById('chart').getContext('2d');
        this.instance = new Chart(ctx, {
          type: 'line',
          data: {
            labels: [],
            datasets: [
              {
                label: 'Temp °C',
                data: [],
                borderColor: '#ededed',
                borderWidth: 2,
                tension: 0.4,
                pointRadius: 0,
                fill: true,
                backgroundColor: 'rgba(255,255,255,0.02)'
              },
              {
                label: 'Target °C',
                data: [],
                borderColor: 'rgba(148, 163, 184, 0.32)',
                borderWidth: 1.25,
                borderDash: [4, 4],
                tension: 0,
                fill: false,
                pointRadius: this.pointRadii,
                pointHoverRadius: 4,
                pointBackgroundColor: this.pointColors,
                pointBorderColor: 'rgba(148, 163, 184, 0.55)',
                pointBorderWidth: 1
              }
            ]
          },
          options: {
            responsive: true,
            maintainAspectRatio: false,
            animation: false,
            plugins: { legend: { display: false } },
            scales: {
              x: { 
                grid: { display: false, drawBorder: false },
                ticks: { color: '#888', maxTicksLimit: 10 }
              },
              y: { 
                position: 'right',
                grid: { color: 'rgba(255,255,255,0.05)', drawBorder: false },
                ticks: { color: '#888' }
              }
            }
          }
        });
      },

      update(temp, targetVal) {
        const now = Date.now();
        if (now - this.lastGraphTime < 1000) return;
        this.lastGraphTime = now;

        const elapsed = Math.floor((now - State.startTime) / 1000);
        const mins = Math.floor(elapsed / 60);
        const secs = elapsed % 60;
        const timeLabel = `${mins}:${secs.toString().padStart(2, '0')}`;

        const numericTarget = (typeof targetVal === 'number' && !Number.isNaN(targetVal))
          ? targetVal
          : State.activeTarget;

        const targetChanged = numericTarget !== null && numericTarget !== State.lastPlottedTarget;

        this.instance.data.labels.push(timeLabel);
        this.instance.data.datasets[0].data.push(temp);
        this.instance.data.datasets[1].data.push(numericTarget);

        this.pointRadii.push(targetChanged ? 3 : 0);
        this.pointColors.push(targetChanged ? 'rgba(226, 232, 240, 0.7)' : 'transparent');

        if (numericTarget !== null) {
          State.lastPlottedTarget = numericTarget;
        }

        this.history.push({ elapsed, timeLabel, temp, target: numericTarget });

        const wasAtEnd = this.wrapper.scrollLeft + this.wrapper.clientWidth >= this.wrapper.scrollWidth - 20;
        const neededWidth = this.instance.data.labels.length * this.pxPerPoint;
        this.container.style.width = Math.max(this.wrapper.clientWidth, neededWidth) + 'px';
        this.instance.update();

        if (wasAtEnd) this.wrapper.scrollLeft = this.wrapper.scrollWidth;
      }
    };

    const App = {
      init() {
        Graph.init();
        DOM.ip.innerText = window.location.hostname;
        setInterval(() => this.poll(), 250);
      },

      async poll() {
        try {
          const res = await fetch('/status');
          const data = await res.json();
          this.render(data);
        } catch (e) {
          console.error("Polling error", e);
        }
      },

      render(data) {
        if (!State.targetLoaded) {
          DOM.target.value = data.target;
          State.targetLoaded = true;
        }
        if (State.activeTarget === null) {
          State.activeTarget = data.target;
        }

        DOM.temp.innerText = data.temp.toFixed(1) + '°C';
        
        const tempK = (data.temp + 273.15).toFixed(1);
        const tempF = ((data.temp * 9/5) + 32).toFixed(1);
        DOM.tempSub.innerText = `${tempK} K | ${tempF} °F`;

        DOM.output.innerText = data.output.toFixed(1);
        
        let pW = Math.max(0, data.p);
        let iW = Math.max(0, data.i);
        let dW = Math.max(0, data.d);
        let total = pW + iW + dW;
        
        if(total > 0 && data.output > 0) {
            let scale = data.output / total;
            pW *= scale; iW *= scale; dW *= scale;
        } else {
            pW = iW = dW = 0;
        }
        
        DOM.pBar.style.width = pW + '%';
        DOM.iBar.style.width = iW + '%';
        DOM.dBar.style.width = dW + '%';
        
        DOM.kp.innerText = data.kp;
        DOM.ki.innerText = data.ki;
        DOM.kd.innerText = data.kd;
        
        DOM.rssi.innerText = data.rssi + ' dBm';
        DOM.uptime.innerText = this.formatTime(data.uptime);

        State.heaterOn = data.heater;
        if(State.heaterOn) {
          DOM.heater.innerText = 'ON';
          DOM.heater.className = 'heater-status status-on';
        } else {
          DOM.heater.innerText = 'OFF';
          DOM.heater.className = 'heater-status status-off';
        }

        State.masterPower = data.masterPower;
        if(State.masterPower) {
          DOM.powerBtn.innerText = 'Shutdown';
          DOM.powerBtn.className = 'btn power-btn power-btn-shutdown';
        } else {
          DOM.powerBtn.innerText = 'Power';
          DOM.powerBtn.className = 'btn power-btn';
        }

        Graph.update(data.temp, data.target);
      },

      toggleFxMode() {
        State.fxMode = !State.fxMode;
        DOM.fxBtn.classList.toggle('active', State.fxMode);
        DOM.staticControls.style.display = State.fxMode ? 'none' : 'flex';
        DOM.staticBounds.style.display = State.fxMode ? 'none' : 'flex';
        DOM.fxPanel.style.display = State.fxMode ? 'flex' : 'none';
        if (!State.fxMode) {
          this.stopFx();
        }
      },

      insertToken(token) {
        const el = DOM.fxExpr;
        const start = el.selectionStart;
        const end = el.selectionEnd;
        el.value = el.value.substring(0, start) + token + el.value.substring(end);
        el.focus();
        el.selectionStart = el.selectionEnd = start + token.length;
      },

      compileFx(expr) {
        let clean = expr
          .replace(/\^/g, '**')
          .replace(/\bln\(/g, 'Math.log(')
          .replace(/\bsin\(/g, 'Math.sin(')
          .replace(/\bcos\(/g, 'Math.cos(')
          .replace(/\bexp\(/g, 'Math.exp(')
          .replace(/\bpi\b/gi, 'Math.PI')
          .replace(/\be\b/g, 'Math.E');

        clean = clean
          .replace(/(\d)(t\b)/g, '$1*$2')
          .replace(/(\d)(Math\.)/g, '$1*$2')
          .replace(/(\))(\()/g, '$1*$2');

        const stripped = clean.replace(/Math\.(log|sin|cos|exp|PI|E)/g, '');
        if (/[^0-9t+\-*/().\s]/.test(stripped)) {
          throw new Error("Invalid token");
        }

        const fn = new Function('t', `return (${clean});`);
        const testVal = fn(parseFloat(DOM.fxStart.value) || 0);
        if (typeof testVal !== 'number' || Number.isNaN(testVal)) {
          throw new Error("NaN result");
        }
        return fn;
      },

      stopFx(statusText = 'Idle') {
        if (State.fxTimer) {
          clearInterval(State.fxTimer);
          State.fxTimer = null;
        }
        DOM.fireBtn.innerText = 'Fire';
        DOM.fireBtn.style.background = '';
        DOM.fxStatus.className = '';
        DOM.fxStatus.innerText = statusText;
      },

      async tickFx() {
        const elapsedMin = (Date.now() - State.fxStartRealMs) / 60000;
        const currentT = State.fxStartT + elapsedMin;

        if (currentT > State.fxEndT) {
          this.stopFx(`Done (t=${State.fxEndT}m)`);
          return;
        }

        let rawT = State.fxCompiled(currentT);
        if (!Number.isFinite(rawT)) return;

        const clampedT = Math.min(400, Math.max(40, rawT));
        const isClamped = rawT > 400 || rawT < 40;

        DOM.target.value = clampedT.toFixed(1);
        State.activeTarget = clampedT;
        DOM.fxStatus.className = 'fx-status-running';
        DOM.fxStatus.innerText = `t=${currentT.toFixed(2)}m → ${clampedT.toFixed(1)}°C${isClamped ? ' [CAP]' : ''}`;

        await fetch(`/set_target?t=${clampedT.toFixed(2)}`);
      },

      async fireTarget() {
        if (!State.fxMode) {
          const val = parseFloat(DOM.target.value);
          if (!isNaN(val)) {
            const clamped = Math.min(400, Math.max(40, val));
            DOM.target.value = clamped;
            State.activeTarget = clamped;
            if (DOM.setpointTag) {
              DOM.setpointTag.innerText = `Set → ${clamped}°C`;
              clearTimeout(this._tagTimer);
              this._tagTimer = setTimeout(() => { DOM.setpointTag.innerText = ''; }, 3000);
            }
            await fetch(`/set_target?t=${clamped}`);
          }
          return;
        }

        if (State.fxTimer) {
          this.stopFx('Stopped');
          return;
        }

        const startT = parseFloat(DOM.fxStart.value);
        const endT = parseFloat(DOM.fxEnd.value);
        const dtMin = parseFloat(DOM.fxDt.value);

        if (isNaN(startT) || isNaN(endT) || isNaN(dtMin) || dtMin <= 0 || endT <= startT) {
          DOM.fxStatus.className = 'fx-status-error';
          DOM.fxStatus.innerText = 'Check t / dt bounds';
          return;
        }

        try {
          State.fxCompiled = this.compileFx(DOM.fxExpr.value);
        } catch (e) {
          DOM.fxStatus.className = 'fx-status-error';
          DOM.fxStatus.innerText = 'Syntax Error';
          return;
        }

        State.fxStartT = startT;
        State.fxEndT = endT;
        State.fxStartRealMs = Date.now();

        DOM.fireBtn.innerText = 'Stop f(t)';
        DOM.fireBtn.style.background = '#ef4444';

        await this.tickFx();
        const intervalMs = Math.max(250, dtMin * 60000);
        State.fxTimer = setInterval(() => this.tickFx(), intervalMs);
      },

      adjTarget(delta) {
        let current = parseFloat(DOM.target.value) || 0;
        current += delta;
        DOM.target.value = current;
      },

      async togglePower() {
        await fetch('/power/toggle');
      },

      downloadCSV() {
        if (Graph.history.length === 0) return;
        let csv = 'elapsed_seconds,time_label,temperature_C,target_C\n';
        Graph.history.forEach(row => {
          csv += `${row.elapsed},${row.timeLabel},${row.temp},${row.target ?? ''}\n`;
        });
        const blob = new Blob([csv], { type: 'text/csv' });
        const url = URL.createObjectURL(blob);
        const a = document.createElement('a');
        a.href = url;
        a.download = `thermosynth_${new Date().toISOString().replace(/[:.]/g, '-')}.csv`;
        document.body.appendChild(a);
        a.click();
        a.remove();
        URL.revokeObjectURL(url);
      },

      formatTime(sec) {
        const h = Math.floor(sec / 3600).toString().padStart(2, '0');
        const m = Math.floor((sec % 3600) / 60).toString().padStart(2, '0');
        const s = Math.floor(sec % 60).toString().padStart(2, '0');
        return `${h}:${m}:${s}`;
      }
    };

    window.onload = () => App.init();
  </script>
</body>
</html>
)rawliteral");

            client.println();
            break;
          } else {
            currentLine = "";
          }
        } else if (c != '\r') {
          currentLine += c;
        }
      }
    }
    header = "";
    client.stop();
    //--------------------------------------------------------------------------------------------------------------------------------------
  }
}