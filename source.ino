#include "max6675.h" // from adafruit
#include <ESP8266WiFi.h>


const char* ssid     = "Interstellar Gateway";
const char* password = "loremipsum";

WiFiServer server(86); // boltzman constant in eV
String header;


const int HEATER_PIN = 2; // GPIO 2 (SSR)


bool heaterOn = false;
float current = 0.0;
unsigned long lastSample = 0;


const float MAX_TEMP_LIMIT = 300.0;
const float MIN_TEMP_LIMIT = 20.0;


unsigned long currentTime = 0;
unsigned long previousTime = 0; 
const long timeoutTime = 2000;


const int thermoDO = 12;
const int thermoCS = 15;
const int thermoCLK = 14;
MAX6675 thermocouple(thermoCLK, thermoCS, thermoDO);


float target = 0;
float output = 0;
float Kp = 0.2; 
float Ki = 0.014;
float Kd = 0.06;
const float dt = 0.5; // PID timestep in seconds
float integral = 0;
float lastError = 0;
float computePID(float error){
	integral += error * dt;
	float derivative = (error - lastError)/dt;
	float P = error * Kp;
	float I = integral * Ki;
	float D = derivative * Kd;
	lastError = error;
	return constrain(P + I + D, 0, 100); // limit to 0-100 % of output
}


const unsigned long window = 2000; // 2s for sliding window for SSR [time proportions]
unsigned long lastWindow = 0;


void setup() {
  Serial.begin(9600);
  
  pinMode(HEATER_PIN, OUTPUT);
  digitalWrite(HEATER_PIN, LOW);


  delay(500); // stabilize MAX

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
-----------------------------------------------------------------------------------------------------------------------------
  if (millis() - lastSample >= 500) {
    lastSample = millis();
    current = thermocouple.readCelsius();
    if (isnan(current) || current >= MAX_TEMP_LIMIT) {
      heaterOn = false;
      output = 0;
      integral = 0;
      lastError = 0;
      digitalWrite(HEATER_PIN, LOW); // deadman
      Serial.println("SAFETY CUTOFF: Sensor Fault or Over-temperature!");
      return;
    }
	float error = target - current;
	if(error > 40){
		output = 100;
		integral = 0;
		lastError = error;
	} else if(error < -40){
		output = 0;
		integral = 0;
		lastError = error;
	}else{
		output = computePID(error);
	}
  }
--------------------------------------------------------------------------------------------------------------------------------------------------
unsigned long elapsed = millis() - lastWindow;
if (elapsed >= window){
	lastWindow = millis();
	elapsed = 0;
}

if(elapsed*100.0f/window <= output){ // PWM essentially but over the period of a window
		digitalWrite(HEATER_PIN, HIGH);
		heaterOn = true;
}else{
		digitalWrite(HEATER_PIN, LOW);
		heaterOn = false;
}
------------------------------------------------------------------------------------------------------------------------------------------------------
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
              
              client.print("{\"temp\":"); client.print(current, 1);
              client.print(",\"target\":"); client.print(target, 1);
              client.print(",\"heater\":"); client.print(heaterOn ? "true" : "false");
              client.print(",\"output\":"); client.print(output, 1);
              client.print(",\"kp\":"); client.print(Kp, 2);
              client.print(",\"ki\":"); client.print(Ki, 2);
              client.print(",\"kd\":"); client.print(Kd, 2);
              client.print(",\"uptime\":"); client.print(millis() / 1000);
              client.print(",\"rssi\":"); client.print(WiFi.RSSI());
              client.print("}");
              break; 
            }
            
          // API 
            if (header.indexOf("GET /set_target?t=") >= 0) {
              int start = header.indexOf("t=") + 2;
              int end = header.indexOf(" ", start);
              float rawTarget = header.substring(start, end).toFloat();
              target = constrain(rawTarget, MIN_TEMP_LIMIT, MAX_TEMP_LIMIT);
              client.println("HTTP/1.1 200 OK\nContent-type: text/plain\nConnection: close\n\nOK");
              break;
            }


            // main dashboard

            client.println("HTTP/1.1 200 OK");
            client.println("Content-type:text/html");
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
    

    .target-controls {
      display: flex;
      align-items: center;
      gap: 12px;
      margin-top: auto;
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


    .heater-status {
      font-size: 2rem;
      font-weight: 700;
      margin-top: auto;
      transition: color 0.3s;
      cursor: pointer;
      user-select: none;
    }
    .status-on { color: #10b981; }
    .status-off { color: #ef4444; }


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
    }
    .progress-fill {
      height: 100%;
      background: var(--text-main);
      width: 0%;
      transition: width 0.3s ease;
    }


    .k-val {
      font-size: 1.5rem;
      font-weight: 500;
      margin-top: auto;
    }


    .graph-scroll-wrapper {
      width: 100%;
      overflow-x: auto;
      scrollbar-width: none; /* Firefox */
      -ms-overflow-style: none; /* IE and Edge */
    }
    .graph-scroll-wrapper::-webkit-scrollbar {
      display: none; /* Chrome, Safari, Opera */
    }
    .graph-container {
      height: 240px;
      min-width: 700px;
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
    </div>


    <div class="bento span-3">
      <div class="label">Target Temperature</div>
      <div class="target-controls">
        <button class="btn" onclick="App.adjTarget(-1)">-</button>
        <input type="number" id="dom-target" class="target-input" value="220" onchange="App.setTarget(this.value)">
        <button class="btn" onclick="App.adjTarget(1)">+</button>
        <span style="font-size: 1.2rem; font-weight:600; color:var(--text-muted)">°C</span>
      </div>
    </div>


    <div class="bento span-3">
      <div class="label">Heater Status</div>
      <div class="heater-status status-off" id="dom-heater" onclick="App.toggleHeater()">OFF</div>
    </div>


    <div class="bento span-3">
      <div class="label">PID Output</div>
      <div class="pid-val"><span id="dom-output">--.-</span>%</div>
      <div class="progress-bg">
        <div class="progress-fill" id="dom-pid-bar"></div>
      </div>
    </div>

    <div class="bento span-2">
      <div class="label">Kp</div>
      <div class="k-val" id="dom-kp">-</div>
    </div>
    <div class="bento span-2">
      <div class="label">Ki</div>
      <div class="k-val" id="dom-ki">-</div>
    </div>
    <div class="bento span-2">
      <div class="label">Kd</div>
      <div class="k-val" id="dom-kd">-</div>
    </div>

    <!-- Graph -->
    <div class="bento span-6">
      <div class="label">Temperature History (5 Min)</div>
      <div class="graph-scroll-wrapper">
        <div class="graph-container">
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
      target: 220,
      startTime: Date.now()
    };


    const DOM = {
      temp: document.getElementById('dom-temp'),
      target: document.getElementById('dom-target'),
      heater: document.getElementById('dom-heater'),
      output: document.getElementById('dom-output'),
      pidBar: document.getElementById('dom-pid-bar'),
      kp: document.getElementById('dom-kp'),
      ki: document.getElementById('dom-ki'),
      kd: document.getElementById('dom-kd'),
      ip: document.getElementById('dom-ip'),
      rssi: document.getElementById('dom-rssi'),
      uptime: document.getElementById('dom-uptime')
    };


    const Graph = {
      instance: null,
      maxPoints: 300, // 5 mins at 1 point/sec
      lastGraphTime: 0,
      
      init() {
        const ctx = document.getElementById('chart').getContext('2d');
        this.instance = new Chart(ctx, {
          type: 'line',
          data: {
            labels: [],
            datasets: [{
              label: 'Temp °C',
              data: [],
              borderColor: '#ededed',
              borderWidth: 2,
              tension: 0.4,
              pointRadius: 0,
              fill: true,
              backgroundColor: 'rgba(255,255,255,0.02)'
            }]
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
                grid: { color: 'rgba(255,255,255,0.05)', drawBorder: false },
                ticks: { color: '#888' }
              }
            }
          }
        });
      },

      update(temp) {
        const now = Date.now();
        // Restrict graph data insertion to once per second (1 Hz)
        if (now - this.lastGraphTime < 1000) return;
        this.lastGraphTime = now;

        const elapsed = Math.floor((now - State.startTime) / 1000);
        const mins = Math.floor(elapsed / 60);
        const secs = elapsed % 60;
        const timeLabel = `${mins}:${secs.toString().padStart(2, '0')}`;

        this.instance.data.labels.push(timeLabel);
        this.instance.data.datasets[0].data.push(temp);

        if (this.instance.data.labels.length > this.maxPoints) {
          this.instance.data.labels.shift();
          this.instance.data.datasets[0].data.shift();
        }
        this.instance.update();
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
        if (document.activeElement !== DOM.target) {
          DOM.target.value = data.target;
          State.target = data.target;
        }

        DOM.temp.innerText = data.temp.toFixed(1) + '°C';
        DOM.output.innerText = data.output.toFixed(1);
        DOM.pidBar.style.width = data.output + '%';
        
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

        Graph.update(data.temp);
      },

      async setTarget(val) {
        State.target = parseFloat(val);
        await fetch(`/set_target?t=${State.target}`);
      },

      adjTarget(delta) {
        let current = parseFloat(DOM.target.value) || 0;
        current += delta;
        DOM.target.value = current;
        this.setTarget(current);
      },

      async toggleHeater() {
        const nextState = !State.heaterOn;
        await fetch(nextState ? '/heater/on' : '/heater/off');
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
--------------------------------------------------------------------------------------------------------------------------------------
  }
}
