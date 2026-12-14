#include <WiFi.h>
#include <WebServer.h>
#include <ESP32Servo.h>
#include <Preferences.h>
#include <math.h>

// --- CONFIGURAÇÕES DE REDE ---
const char* ssid = "ESP32_Servos";
const char* password = "12345678";

WebServer server(80);
Preferences prefs;

// --- CONFIGURAÇÃO DOS SERVOS ---
const int numServos = 6;
Servo servos[numServos];

// Pinos configurados: GPIO 7, 1, 3, 4, 5, 6 (GPIO 0 agora é do sensor EMG)
const int servoPins[numServos] = {7, 1, 3, 4, 5, 6};

// Limites máximos visuais medidos nos sliders (0 até visualMax[i])
const int visualMax[numServos] = {90, 90, 90, 90, 80, 120};

// Direção invertida: índices 1 (GPIO 1), 3 (GPIO 4) e 4 (GPIO 5) começam em 180° reais (0° visual)
const bool invertServo[numServos] = {false, true, false, true, true, false};

// Posição inicial (Home) em ângulos reais:
// Visuais 0° -> Reais: {0, 180, 0, 180, 180, 0}
int defaultPos[numServos] = {0, 180, 0, 180, 180, 0};

// Controle de posição com Filtro de Ruído e Suavização (ângulos reais)
int targetPos[numServos]      = {0, 180, 0, 180, 180, 0};
float filteredPos[numServos]  = {0.0, 180.0, 0.0, 180.0, 180.0, 0.0};
int lastWrittenPos[numServos] = {-1, -1, -1, -1, -1, -1};

// --- PARÂMETROS DE VELOCIDADE, SUAVIDADE E FILTRO ---
int moveSpeed = 60;         // Velocidade máxima (10 a 100%)
int smoothness = 50;        // Suavidade / Amortecimento EMA (0 = direto, 95 = muito amortecido)
const float DEADBAND = 0.4; // Banda morta (graus) para filtrar micro-ruídos de jitter
unsigned long lastMotionTick = 0;
const int MOTION_INTERVAL_MS = 15; // Atualização a ~66Hz

// --- ARMAZENAMENTO DE POSES NOMEADAS ---
#define MAX_POSES 30
struct Pose {
  String name;
  int angles[numServos];
};

Pose savedPoses[MAX_POSES];
int poseCount = 0;

// --- REPRODUTOR DE SEQUÊNCIA PERSONALIZADA ---
int playQueue[100];
int queueLen = 0;
int currentQueueIdx = 0;
bool isPlaying = false;
bool isLooping = false;
int stepDelay = 800;
unsigned long lastStepTime = 0;
bool waitingStepDelay = false;

// --- SENSOR EMG ---
// SIG -> 20k -> GPIO 0 -> 10k -> GND (divide a tensão por 3)
const int EMG_PIN = 0;
const int EMG_SAMPLE_MS = 5;
const int EMG_MIN_RANGE = 100;   // diferença mínima (mV no pino) na calibração

bool emgEnabled = false;         // sempre inicia desligado, por segurança
float emgLevel = 0;              // 0 = aberta, 1 = fechada
int emgFirm = 50;                // firmeza: segura a contração (0 a 100)
float emgValue = 0;              // mV no pino, filtrado
int emgRest = 100;
int emgMax = 1200;
int emgOnPct = 60;               // % da faixa para fechar TOTAL
int emgOffPct = 15;              // % abaixo disso fica ABERTA
bool emgCalibrated = false;
String emgOpenPose = "";
String emgClosePose = "";

// Histórico para o gráfico do painel (1 amostra a cada 20 ms)
const int SCOPE_N = 150;
uint16_t scopeRaw[SCOPE_N], scopeEnv[SCOPE_N];
uint32_t scopeSeq = 0;

// Calibração: 0 parado, 1 relaxe, 2 prepare, 3 contraia
int calState = 0;
unsigned long calStart = 0;
float calSum = 0, calPeak = 0;
long calCount = 0;
String calMsg = "";

int findPoseIndexByName(String name);

// --- FUNÇÃO DE SEGURANÇA (LIMITA O ÂNGULO REAL AOS LIMITES MEDIDOS) ---
int clampRealAngle(int id, int realVal) {
  int visVal = invertServo[id] ? (180 - realVal) : realVal;
  visVal = constrain(visVal, 0, visualMax[id]);
  return invertServo[id] ? (180 - visVal) : visVal;
}

// --- PÁGINA WEB ---
const char index_html[] PROGMEM = R"rawliteral(
<!DOCTYPE html>
<html lang="pt-BR">
<head>
  <meta charset="UTF-8">
  <meta name="viewport" content="width=device-width, initial-scale=1.0">
  <title>Controle 6 Servos - ESP32-C3</title>
  <style>
    body {
      font-family: Arial, sans-serif;
      background-color: #121212;
      color: #ffffff;
      margin: 0;
      padding: 15px;
      display: flex;
      justify-content: center;
    }
    .container {
      width: 100%;
      max-width: 520px;
      background: #1e1e1e;
      padding: 20px;
      border-radius: 12px;
      box-shadow: 0 4px 15px rgba(0,0,0,0.6);
    }
    h2, h3 { color: #00e676; margin-top: 0; text-align: center; }
    .servo-box, .ctrl-box {
      background: #252525;
      padding: 12px;
      border-radius: 8px;
      margin-bottom: 12px;
    }
    .servo-header {
      display: flex;
      justify-content: space-between;
      align-items: center;
      margin-bottom: 8px;
      font-size: 14px;
      font-weight: bold;
    }
    .slider-row {
      display: flex;
      align-items: center;
      gap: 10px;
    }
    input[type=range] {
      flex: 1;
      width: 100%;
      accent-color: #00e676;
      cursor: pointer;
    }
    .btn-mini {
      padding: 6px 10px;
      font-size: 12px;
      background: #29b6f6;
      color: #121212;
      border: none;
      border-radius: 6px;
      font-weight: bold;
      cursor: pointer;
      white-space: nowrap;
    }
    .btn-group {
      display: grid;
      grid-template-columns: 1fr 1fr;
      gap: 10px;
      margin-top: 12px;
    }
    button {
      padding: 11px;
      border: none;
      border-radius: 8px;
      font-weight: bold;
      font-size: 14px;
      cursor: pointer;
      color: #121212;
      background: #00e676;
    }
    button.sec { background: #29b6f6; }
    button.warn { background: #ffa726; }
    button.danger { background: #ef5350; color: #fff; }
    button:active { opacity: 0.8; }
    .section {
      margin-top: 22px;
      padding-top: 16px;
      border-top: 1px solid #333;
    }
    .input-row {
      display: flex;
      gap: 8px;
      margin-bottom: 12px;
    }
    input[type=text] {
      flex: 1;
      padding: 10px;
      border-radius: 8px;
      border: 1px solid #444;
      background: #141414;
      color: #fff;
      font-size: 14px;
    }
    .pose-list {
      background: #141414;
      padding: 10px;
      border-radius: 8px;
      max-height: 180px;
      overflow-y: auto;
      font-size: 13px;
    }
    .pose-item {
      padding: 8px;
      border-bottom: 1px solid #2a2a2a;
      display: flex;
      justify-content: space-between;
      align-items: center;
      gap: 6px;
    }
    .pose-item:last-child { border-bottom: none; }
    .status-bar {
      text-align: center;
      font-size: 13px;
      color: #aaa;
      margin-top: 12px;
      font-weight: bold;
    }
    .hint {
      font-size: 12px;
      color: #999;
      margin-bottom: 8px;
    }
  </style>
</head>
<body>
  <div class="container">
    <h2>Controle de 6 Servos</h2>
    <p style="text-align:center;margin-bottom:12px"><a href="/painel" style="color:#29b6f6;font-weight:bold">📊 Abrir painel ao vivo</a></p>
    <div id="sliders"></div>

    <div class="btn-group">
      <button class="sec" onclick="saveAllHome()">💾 Gravar Inicial (Todos)</button>
      <button class="warn" onclick="goHome()">🏠 Ir para Inicial</button>
    </div>

    <div class="section">
      <h3>Dinâmica e Filtro de Ruído</h3>
      <div class="ctrl-box">
        <div class="servo-header">
          <span>⚡ Velocidade de Movimento</span>
          <span id="speedVal">60%</span>
        </div>
        <input type="range" id="speedSlider" min="10" max="100" value="60" oninput="onSpeedChange(this.value)">
      </div>

      <div class="ctrl-box">
        <div class="servo-header">
          <span>🌊 Suavidade (Amortecimento)</span>
          <span id="smoothVal">50%</span>
        </div>
        <input type="range" id="smoothSlider" min="0" max="95" value="50" oninput="onSmoothChange(this.value)">
        <div class="hint" style="margin-top:6px; margin-bottom:0;">Filtro digital anti-ruído ativo (banda morta + rampa exponencial).</div>
      </div>
    </div>

    <div class="section">
      <h3>Gravar Poses Gerais (Letras ou Números)</h3>
      <div class="input-row">
        <input type="text" id="poseName" placeholder="Nome da pose (ex: A, B, 1, 2...)" maxlength="15">
        <button onclick="recordNamedPose()">➕ Gravar Pose</button>
      </div>
      <div class="pose-list" id="poseList">Nenhuma pose gravada.</div>
    </div>

    <div class="section">
      <h3>Controle por EMG</h3>
      <div class="ctrl-box">
        <div class="servo-header"><span>Sinal</span><span id="emgInfo">-</span></div>
        <progress id="emgBar" max="100" value="0" style="width:100%;"></progress>
        <div class="status-bar" id="emgMsg"></div>
      </div>
      <div class="ctrl-box">
        <div class="servo-header"><span>Pose RELAXADO (mão aberta)</span><select id="openSel" onchange="emgCfg()"></select></div>
        <div class="servo-header"><span>Pose CONTRAÍDO (mão fechada)</span><select id="closeSel" onchange="emgCfg()"></select></div>
      </div>
      <div class="ctrl-box">
        <div class="servo-header"><span>Força para fechar total</span><span id="onVal">60%</span></div>
        <input type="range" id="onPct" style="width:100%;" min="15" max="90" value="60" onchange="emgCfg()">
        <div class="servo-header"><span>Zona de repouso (aberta)</span><span id="offVal">15%</span></div>
        <input type="range" id="offPct" style="width:100%;" min="5" max="80" value="15" onchange="emgCfg()">
        <div class="servo-header"><span>Firmeza (segura a contração)</span><span id="firmVal">50</span></div>
        <input type="range" id="firm" style="width:100%;" min="0" max="100" value="50" onchange="emgCfg()">
      </div>
      <div class="btn-group">
        <button class="sec" onclick="fetch('/emgCal')">🎯 Calibrar</button>
        <button id="emgBtn" onclick="emgToggle()">▶️ Ativar EMG</button>
      </div>
    </div>

    <div class="section">
      <h3>Reproduzir na Sequência Desejada</h3>
      <div class="hint">Digite os nomes/números separados por vírgula (ex: A, B, 1, A) ou deixe vazio para tocar todas na ordem:</div>
      <div class="input-row">
        <input type="text" id="seqInput" placeholder="Ex: A, 1, B, 2">
      </div>

      <div class="ctrl-box">
        <div class="servo-header">
          <span>⏱️ Pausa após atingir a pose</span>
          <span id="delayVal">800 ms</span>
        </div>
        <input type="range" min="100" max="3000" step="100" value="800" oninput="updateDelay(this.value)">
      </div>

      <div class="btn-group">
        <button class="sec" onclick="playSequence(false)">▶️ Executar 1x</button>
        <button class="warn" onclick="playSequence(true)">🔁 Executar Loop</button>
      </div>
      <div class="btn-group">
        <button class="danger" onclick="stopSeq()">⏹️ Parar</button>
        <button class="danger" onclick="clearAllPoses()">🗑️ Apagar Poses</button>
      </div>

      <div class="status-bar" id="statusText">Carregando...</div>
    </div>
  </div>

  <script>
    const pins = [7, 1, 3, 4, 5, 6];
    const invert = [false, true, false, true, true, false];
    const maxVis = [90, 90, 90, 90, 80, 120];
    const container = document.getElementById('sliders');
    let lastSend = 0;
    let isDragging = false;

    for (let i = 0; i < 6; i++) {
      container.innerHTML += `
        <div class="servo-box">
          <div class="servo-header">
            <span>Servo ${i + 1} (GPIO ${pins[i]}) [Máx: ${maxVis[i]}°]</span>
            <span id="val${i}">0° (Real: 0°)</span>
          </div>
          <div class="slider-row">
            <input type="range" min="0" max="${maxVis[i]}" value="0" id="s${i}"
              onmousedown="isDragging=true" ontouchstart="isDragging=true"
              oninput="onSlide(${i}, this.value)">
            <button class="btn-mini" onclick="saveSingleServo(${i})">💾 Gravar</button>
          </div>
        </div>
      `;
    }

    document.querySelectorAll('.slider-row input').forEach((slider, idx) => {
      slider.addEventListener('change', (e) => {
        isDragging = false;
        const visVal = Math.min(Math.max(parseInt(e.target.value), 0), maxVis[idx]);
        const realAngle = visualToReal(idx, visVal);
        sendServo(idx, realAngle);
      });
    });

    function visualToReal(id, visVal) {
      return invert[id] ? (180 - visVal) : visVal;
    }

    function realToVisual(id, realVal) {
      let vis = invert[id] ? (180 - realVal) : realVal;
      return Math.min(Math.max(vis, 0), maxVis[id]);
    }

    function updateLabel(id, visVal, realVal) {
      document.getElementById('val' + id).innerText = `${visVal}° / ${maxVis[id]}° (Real: ${realVal}°)`;
    }

    function onSlide(id, visVal) {
      visVal = Math.min(Math.max(parseInt(visVal), 0), maxVis[id]);
      const realVal = visualToReal(id, visVal);
      updateLabel(id, visVal, realVal);

      const now = Date.now();
      if (now - lastSend > 40) {
        sendServo(id, realVal);
        lastSend = now;
      }
    }

    function sendServo(id, realVal) {
      fetch(`/set?s=${id}&v=${realVal}`);
    }

    function onSpeedChange(val) {
      document.getElementById('speedVal').innerText = val + '%';
      fetch(`/setMotion?speed=${val}`);
    }

    function onSmoothChange(val) {
      document.getElementById('smoothVal').innerText = val + '%';
      fetch(`/setMotion?smooth=${val}`);
    }

    function saveSingleServo(id) {
      fetch(`/saveSingle?s=${id}`).then(() => {
        alert(`Posição inicial do Servo ${id + 1} (GPIO ${pins[id]}) salva!`);
      });
    }

    function saveAllHome() {
      fetch('/saveHome').then(() => {
        alert('Posição inicial de TODOS os 6 servos salva na memória!');
      });
    }

    function goHome() {
      fetch('/goHome').then(() => syncState());
    }

    function recordNamedPose() {
      const nameInput = document.getElementById('poseName');
      const name = nameInput.value.trim();
      if (!name) {
        alert('Digite uma letra, número ou nome para a pose!');
        return;
      }
      fetch(`/record?name=${encodeURIComponent(name)}`)
        .then(r => r.text())
        .then(res => {
          if (res === 'FULL') {
            alert('Limite máximo de 30 poses atingido!');
          } else {
            nameInput.value = '';
            syncState();
          }
        });
    }

    function loadPose(name) {
      fetch(`/loadPose?name=${encodeURIComponent(name)}`).then(() => syncState());
    }

    function deletePose(name) {
      fetch(`/deletePose?name=${encodeURIComponent(name)}`).then(() => syncState());
    }

    function clearAllPoses() {
      if (confirm('Deseja apagar todas as poses gravadas?')) {
        fetch('/clear').then(() => syncState());
      }
    }

    function updateDelay(val) {
      document.getElementById('delayVal').innerText = val + ' ms';
      fetch(`/setDelay?d=${val}`);
    }

    function playSequence(loop) {
      const seq = document.getElementById('seqInput').value.trim();
      fetch(`/play?loop=${loop ? 1 : 0}&seq=${encodeURIComponent(seq)}`)
        .then(r => r.text())
        .then(res => {
          if (res === 'EMPTY') {
            alert('Nenhuma pose válida encontrada para executar.');
          }
          syncState();
        });
    }

    function stopSeq() {
      fetch('/stop').then(() => syncState());
    }

    function syncState() {
      if (isDragging) return;
      fetch('/status')
        .then(r => r.json())
        .then(data => {
          data.pos.forEach((realAngle, i) => {
            const visAngle = realToVisual(i, realAngle);
            document.getElementById('s' + i).value = visAngle;
            updateLabel(i, visAngle, realAngle);
          });

          document.getElementById('speedSlider').value = data.speed;
          document.getElementById('speedVal').innerText = data.speed + '%';
          document.getElementById('smoothSlider').value = data.smooth;
          document.getElementById('smoothVal').innerText = data.smooth + '%';

          const statusEl = document.getElementById('statusText');
          if (data.playing) {
            statusEl.innerText = data.looping ? 'Status: Executando sequência em LOOP...' : 'Status: Executando sequência (1x)...';
            statusEl.style.color = '#00e676';
          } else {
            statusEl.innerText = `Status: Parado | ${data.poses.length} pose(s) salva(s)`;
            statusEl.style.color = '#aaa';
          }

          fillSelects(data.poses.map(p => p.name));

          const listEl = document.getElementById('poseList');
          if (data.poses.length === 0) {
            listEl.innerHTML = 'Nenhuma pose gravada.';
          } else {
            listEl.innerHTML = data.poses.map(p => `
              <div class="pose-item">
                <div>
                  <strong style="color:#00e676;">[${p.name}]</strong>
                  <span style="color:#ccc;"> ${p.angles.join('°, ')}°</span>
                </div>
                <div style="display:flex; gap:5px;">
                  <button class="btn-mini" onclick="loadPose('${p.name}')">Testar</button>
                  <button class="btn-mini" style="background:#ef5350; color:#fff;" onclick="deletePose('${p.name}')">X</button>
                </div>
              </div>
            `).join('');
          }
        });
    }

    let emgOn = false, cfgLoaded = false, poseKey = null, emgSel = ['', ''];

    function fillSelects(names) {
      const key = JSON.stringify(names);
      if (key === poseKey) return;
      poseKey = key;
      ['openSel', 'closeSel'].forEach((id, i) => {
        const el = document.getElementById(id);
        el.innerHTML = '';
        el.add(new Option('-- escolha --', ''));
        names.forEach(n => el.add(new Option(n, n)));
        el.value = names.includes(emgSel[i]) ? emgSel[i] : '';
      });
    }

    function emgCfg() {
      const v = id => document.getElementById(id).value;
      emgSel = [v('openSel'), v('closeSel')];
      fetch(`/emgCfg?open=${encodeURIComponent(emgSel[0])}&close=${encodeURIComponent(emgSel[1])}&on=${v('onPct')}&off=${v('offPct')}&firm=${v('firm')}`)
        .then(() => cfgLoaded = false);
    }

    function emgToggle() {
      fetch(`/emgEnable?e=${emgOn ? 0 : 1}`).then(r => r.text()).then(res => {
        if (res === 'NOCAL') alert('Calibre o sensor primeiro.');
        if (res === 'NOPOSE') alert('Escolha as duas poses.');
      });
    }

    function emgPoll() {
      fetch('/emg').then(r => r.json()).then(d => {
        emgOn = d.enabled;
        if (!cfgLoaded) {
          cfgLoaded = true;
          emgSel = [d.open, d.close];
          document.getElementById('openSel').value = d.open;
          document.getElementById('closeSel').value = d.close;
          document.getElementById('onPct').value = d.onPct;
          document.getElementById('offPct').value = d.offPct;
          document.getElementById('firm').value = d.firm;
        }
        document.getElementById('onVal').innerText = d.onPct + '%';
        document.getElementById('offVal').innerText = d.offPct + '%';
        document.getElementById('firmVal').innerText = d.firm;
        document.getElementById('emgBar').value = d.pct;
        document.getElementById('emgInfo').innerText = `${d.mv} mV | ${d.pct}% | mão ${d.level}% fechada`;
        document.getElementById('emgMsg').innerText = d.msg;
        document.getElementById('emgBtn').innerText = emgOn ? '⏹️ Desativar EMG' : '▶️ Ativar EMG';
      });
    }

    syncState();
    setInterval(syncState, 1200);
    setInterval(emgPoll, 250);
  </script>
</body>
</html>
)rawliteral";

// --- PAINEL AO VIVO ---
const char painel_html[] PROGMEM = R"rawliteral(
<!DOCTYPE html>
<html lang="pt-BR"><head><meta charset="UTF-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>Painel Biônico</title>
<style>
*{box-sizing:border-box;margin:0;padding:0}
body{background:#03070d radial-gradient(ellipse at 50% 0,#0b2236,#03070d 70%);color:#cfefff;font-family:Consolas,Menlo,monospace;min-height:100vh;padding:14px}
header{display:flex;justify-content:space-between;align-items:center;gap:10px;flex-wrap:wrap;margin-bottom:12px}
h1{font-size:clamp(16px,2.4vw,28px);letter-spacing:.3em;color:#00e5ff;text-shadow:0 0 14px #00e5ff}
#st{font-size:13px;letter-spacing:.2em}
.grid{display:grid;gap:12px;grid-template-columns:2fr 1fr 1fr}
.card{background:rgba(8,28,44,.65);border:1px solid #12496a;border-radius:6px;padding:12px;position:relative;box-shadow:0 0 22px rgba(0,229,255,.08) inset}
.card:before,.card:after{content:"";position:absolute;width:16px;height:16px;border:2px solid #00e5ff}
.card:before{left:-1px;top:-1px;border-right:0;border-bottom:0}
.card:after{right:-1px;bottom:-1px;border-left:0;border-top:0}
h2{font-size:11px;letter-spacing:.25em;color:#5ea9c9;margin-bottom:8px}
.wide{grid-column:1/-1}
#scope{width:100%;height:34vh;min-height:200px;display:block}
#gauge,#hand{width:100%;height:240px;display:block}
.stats{display:grid;grid-template-columns:1fr 1fr;gap:8px}
.stat{border-left:2px solid #00e5ff;padding:4px 8px;background:rgba(0,229,255,.05)}
.stat small{display:block;font-size:9px;letter-spacing:.18em;color:#5ea9c9}
.stat b{font-size:22px;color:#fff}
.srv{display:grid;grid-template-columns:70px 1fr 56px;gap:10px;align-items:center;margin:6px 0;font-size:12px}
.bar{height:10px;background:#07202f;overflow:hidden}
.bar i{display:block;height:100%;width:0;background:linear-gradient(90deg,#0077ff,#00e5ff,#7dffb0);box-shadow:0 0 10px #00e5ff;transition:width .1s}
nav{display:flex;gap:8px;flex-wrap:wrap;margin-top:12px}
nav button,nav a{background:transparent;border:1px solid #00e5ff;color:#00e5ff;font:inherit;font-size:12px;padding:8px 14px;cursor:pointer;text-decoration:none}
body.rec nav{display:none}
@media(max-width:900px){.grid{grid-template-columns:1fr}}
</style></head><body>
<header><h1>◢ INTERFACE BIÔNICA</h1><div id="st">CONECTANDO...</div></header>
<div class="grid">
 <div class="card wide"><h2>SINAL EMG EM TEMPO REAL — 10 s</h2><canvas id="scope"></canvas></div>
 <div class="card"><h2>TELEMETRIA NEUROMUSCULAR</h2><div class="stats">
  <div class="stat"><small>SINAL NO PINO</small><b id="mv">0</b> mV</div>
  <div class="stat"><small>SAÍDA DO SENSOR</small><b id="volt">0.00</b> V</div>
  <div class="stat"><small>ATIVAÇÃO</small><b id="pct">0</b> %</div>
  <div class="stat"><small>PICO DA SESSÃO</small><b id="peak">0</b> mV</div>
  <div class="stat"><small>CONTRAÇÕES</small><b id="count">0</b></div>
  <div class="stat"><small>CONTRAÇÃO ATUAL</small><b id="hold">0.0</b> s</div>
  <div class="stat"><small>REPOUSO CALIBRADO</small><b id="rest">0</b> mV</div>
  <div class="stat"><small>MÁXIMO CALIBRADO</small><b id="mx">0</b> mV</div>
 </div></div>
 <div class="card"><h2>FORÇA DE PREENSÃO</h2><canvas id="gauge"></canvas></div>
 <div class="card"><h2>MODELO DIGITAL (ILUSTRATIVO)</h2><canvas id="hand"></canvas></div>
 <div class="card wide"><h2>ATUADORES</h2><div id="servos"></div></div>
</div>
<nav>
 <button onclick="fetch('/emgCal')">CALIBRAR</button>
 <button id="en" onclick="toggle()">ATIVAR EMG</button>
 <button onclick="rec()">MODO GRAVAÇÃO</button>
 <a href="/">CONTROLE</a>
</nav>
<script>
const $=id=>document.getElementById(id), N=500, hist=[];
for(let i=0;i<N;i++)hist.push([0,0]);
let d={level:0,onMv:0,offMv:0,enabled:false},seq=0,shown=0,peak=0,count=0,since=0;
for(let i=0;i<6;i++)$('servos').innerHTML+=`<div class="srv"><span>SERVO ${i+1}</span><div class="bar"><i id="b${i}"></i></div><span id="a${i}">0°</span></div>`;
function rec(){document.body.classList.add('rec');document.documentElement.requestFullscreen?.()}
document.addEventListener('dblclick',()=>{document.body.classList.remove('rec');if(document.fullscreenElement)document.exitFullscreen()});
function toggle(){fetch('/emgEnable?e='+(d.enabled?0:1)).then(r=>r.text()).then(t=>{if(t!=='OK')alert('Calibre e escolha as duas poses na página de controle.')})}
async function poll(){
 try{
  d=await(await fetch('/scope?since='+seq)).json();
  seq=d.seq;
  d.s.forEach(p=>{hist.push(p);hist.shift();peak=Math.max(peak,p[1])});
  const active=d.cal&&d.level>=15;
  if(active&&!since){since=Date.now();count++} else if(!active&&d.level<5)since=0;
  const v=d.s.length?d.s[d.s.length-1][1]:hist[N-1][1];
  $('mv').textContent=v; $('volt').textContent=(v*3/1000).toFixed(2); $('pct').textContent=d.pct;
  $('peak').textContent=peak; $('count').textContent=count; $('rest').textContent=d.rest; $('mx').textContent=d.max;
  d.servo.forEach((x,i)=>{$('b'+i).style.width=x+'%';$('a'+i).textContent=d.deg[i]+'°'});
  $('st').textContent=d.msg||(d.enabled?'● EMG ATIVO':'○ EMG EM ESPERA');
  $('st').style.color=d.enabled?'#7dffb0':'#ffb74d';
  $('en').textContent=d.enabled?'DESATIVAR EMG':'ATIVAR EMG';
 }catch(e){$('st').textContent='SEM CONEXÃO';$('st').style.color='#ff5370'}
 setTimeout(poll,100);
}
function ctx(id){const c=$(id),r=devicePixelRatio||1,w=c.clientWidth,h=c.clientHeight;
 if(c.width!==Math.round(w*r)){c.width=Math.round(w*r);c.height=Math.round(h*r)}
 const g=c.getContext('2d');g.setTransform(r,0,0,r,0,0);g.clearRect(0,0,w,h);return[g,w,h]}
function scope(){
 const[g,w,h]=ctx('scope');
 const top=Math.max(300,d.max*1.25||0,...hist.map(p=>p[0]));
 const y=v=>h-6-(v/top)*(h-14), x=i=>i*w/(N-1);
 g.strokeStyle='#0d3247';g.lineWidth=1;g.beginPath();
 for(let i=0;i<=20;i++){g.moveTo(i*w/20,0);g.lineTo(i*w/20,h)}
 for(let i=0;i<=6;i++){g.moveTo(0,i*h/6);g.lineTo(w,i*h/6)}
 g.stroke();
 const line=(k,col,lw,glow)=>{g.beginPath();hist.forEach((p,i)=>i?g.lineTo(x(i),y(p[k])):g.moveTo(x(i),y(p[k])));
  g.strokeStyle=col;g.lineWidth=lw;g.shadowColor=col;g.shadowBlur=glow;g.stroke();g.shadowBlur=0};
 line(0,'rgba(0,150,255,.55)',1,0);
 line(1,'#00ffd0',2.5,14);
 g.lineTo(w,h);g.lineTo(0,h);g.fillStyle='rgba(0,255,208,.09)';g.fill();
 if(d.cal)[[d.onMv,'#ff4f81','FECHAMENTO TOTAL'],[d.offMv,'#ffb74d','REPOUSO']].forEach(([v,c,t])=>{
  g.setLineDash([6,6]);g.strokeStyle=c;g.beginPath();g.moveTo(0,y(v));g.lineTo(w,y(v));g.stroke();g.setLineDash([]);
  g.fillStyle=c;g.font='10px monospace';g.fillText(t,8,y(v)-4)});
}
function gauge(){
 const[g,w,h]=ctx('gauge'),cx=w/2,cy=h/2,R=Math.min(w,h)/2-14,a0=.75*Math.PI,sw=1.5*Math.PI;
 for(let i=0;i<48;i++){const on=i/48<shown/100,a=a0+sw*i/48;
  g.strokeStyle=on?`hsl(${185-i*3.5},100%,55%)`:'#0d3247';g.shadowColor=g.strokeStyle;g.shadowBlur=on?12:0;
  g.lineWidth=16;g.beginPath();g.arc(cx,cy,R-8,a,a+sw/48*.7);g.stroke()}
 g.shadowBlur=0;g.fillStyle='#fff';g.textAlign='center';g.font='bold 52px monospace';g.fillText(Math.round(shown),cx,cy+14);
 g.font='11px monospace';g.fillStyle='#5ea9c9';g.fillText('% FECHADA',cx,cy+36);
}
function hand(){
 const[g,w,h]=ctx('hand'),k=shown/100,s=Math.min(w/220,h/240);
 g.translate(w/2,h/2);g.scale(s,s);g.lineCap='round';g.lineJoin='round';
 g.strokeStyle='#00e5ff';g.shadowColor='#00e5ff';g.shadowBlur=10;
 const dot=(x,y,r)=>{g.beginPath();g.arc(x,y,r,0,7);g.fillStyle='#fff';g.fill()};
 const chain=(x,y,ang,lens,bend)=>{let a=ang;dot(x,y,3.5);lens.forEach((l,i)=>{a+=bend*(i?1:.5);
  const nx=x+Math.cos(a)*l,ny=y+Math.sin(a)*l;g.lineWidth=9-i*2;g.beginPath();g.moveTo(x,y);g.lineTo(nx,ny);g.stroke();x=nx;y=ny;dot(x,y,3.5)})};
 const wy=100;
 [[-34,5,-1.75,[34,26,20]],[-9,-4,-1.62,[40,30,22]],[17,-2,-1.5,[38,28,21]],[40,10,-1.35,[28,22,18]]].forEach(([x,y,a,l])=>{
  g.lineWidth=3;g.beginPath();g.moveTo(x/3,wy);g.lineTo(x,y);g.stroke();chain(x,y,a,l,k*1.35)});
 g.lineWidth=3;g.beginPath();g.moveTo(-10,wy);g.lineTo(-42,62);g.stroke();
 chain(-42,62,-2.45,[34,26],k*1.2);
 dot(0,wy,6);
}
function draw(){shown+=(d.level-shown)*.15;
 if(since)$('hold').textContent=((Date.now()-since)/1000).toFixed(1);
 scope();gauge();hand();requestAnimationFrame(draw)}
poll();draw();
</script></body></html>
)rawliteral";

// --- MOTOR DE MOVIMENTO SUAVE + FILTRO ANTI-RUÍDO ---
void updateServosSmooth() {
  unsigned long now = millis();
  if (now - lastMotionTick < MOTION_INTERVAL_MS) return;
  lastMotionTick = now;

  float maxStep = 0.25f + (moveSpeed / 100.0f) * 4.75f;
  float alpha = 1.0f - (smoothness / 100.0f);
  if (alpha < 0.04f) alpha = 0.04f;

  for (int i = 0; i < numServos; i++) {
    int safeTarget = clampRealAngle(i, targetPos[i]);
    float error = (float)safeTarget - filteredPos[i];

    if (fabs(error) <= DEADBAND) {
      filteredPos[i] = (float)safeTarget;
    } else {
      float step = error * alpha;
      if (step > maxStep) step = maxStep;
      if (step < -maxStep) step = -maxStep;

      if (fabs(step) < 0.15f) {
        step = (error > 0) ? 0.15f : -0.15f;
      }

      filteredPos[i] += step;
    }

    int outAngle = clampRealAngle(i, (int)round(filteredPos[i]));

    if (outAngle != lastWrittenPos[i]) {
      servos[i].write(outAngle);
      lastWrittenPos[i] = outAngle;
    }
  }
}

bool allServosReachedTarget() {
  for (int i = 0; i < numServos; i++) {
    if (abs(lastWrittenPos[i] - targetPos[i]) > 1) {
      return false;
    }
  }
  return true;
}

// --- FUNÇÕES DE MEMÓRIA (NVS / PREFERENCES) ---
void loadSavedHome() {
  prefs.begin("servo-home", true);
  for (int i = 0; i < numServos; i++) {
    String key = "s" + String(i);
    int loadedVal = prefs.getInt(key.c_str(), defaultPos[i]);
    targetPos[i] = clampRealAngle(i, loadedVal);
  }
  moveSpeed = prefs.getInt("speed", 60);
  smoothness = prefs.getInt("smooth", 50);
  prefs.end();
}

void saveMotionPrefs() {
  prefs.begin("servo-home", false);
  prefs.putInt("speed", moveSpeed);
  prefs.putInt("smooth", smoothness);
  prefs.end();
}

void savePosesToFlash() {
  prefs.begin("servo-poses", false);
  prefs.clear();
  prefs.putInt("count", poseCount);
  for (int p = 0; p < poseCount; p++) {
    prefs.putString(("n" + String(p)).c_str(), savedPoses[p].name);
    for (int i = 0; i < numServos; i++) {
      String k = "p" + String(p) + "_" + String(i);
      prefs.putInt(k.c_str(), clampRealAngle(i, savedPoses[p].angles[i]));
    }
  }
  prefs.end();
}

void loadPosesFromFlash() {
  prefs.begin("servo-poses", true);
  poseCount = prefs.getInt("count", 0);
  if (poseCount > MAX_POSES) poseCount = MAX_POSES;
  for (int p = 0; p < poseCount; p++) {
    savedPoses[p].name = prefs.getString(("n" + String(p)).c_str(), String(p + 1));
    for (int i = 0; i < numServos; i++) {
      String k = "p" + String(p) + "_" + String(i);
      int loaded = prefs.getInt(k.c_str(), defaultPos[i]);
      savedPoses[p].angles[i] = clampRealAngle(i, loaded);
    }
  }
  prefs.end();
}

int findPoseIndexByName(String name) {
  name.trim();
  for (int i = 0; i < poseCount; i++) {
    if (savedPoses[i].name.equalsIgnoreCase(name)) {
      return i;
    }
  }
  return -1;
}

// --- LÓGICA DO EMG ---
void loadEmgPrefs() {
  prefs.begin("emg", true);
  emgRest = prefs.getInt("rest", 100);
  emgMax = prefs.getInt("max", 1200);
  emgOnPct = prefs.getInt("on2", 60);
  emgOffPct = prefs.getInt("off2", 15);
  emgFirm = prefs.getInt("firm", 50);
  emgCalibrated = prefs.getBool("cal", false);
  emgOpenPose = prefs.getString("open", "");
  emgClosePose = prefs.getString("close", "");
  prefs.end();
}

void saveEmgPrefs() {
  prefs.begin("emg", false);
  prefs.putInt("rest", emgRest);
  prefs.putInt("max", emgMax);
  prefs.putInt("on2", emgOnPct);
  prefs.putInt("off2", emgOffPct);
  prefs.putInt("firm", emgFirm);
  prefs.putBool("cal", emgCalibrated);
  prefs.putString("open", emgOpenPose);
  prefs.putString("close", emgClosePose);
  prefs.end();
}

int emgPercent() {
  int range = max(emgMax - emgRest, 1);
  return constrain((int)((emgValue - emgRest) * 100 / range), 0, 100);
}

void updateCalibration(unsigned long now) {
  unsigned long t = now - calStart;
  if (calState == 1) {
    calMsg = "RELAXE o braço...";
    if (t > 1000) { calSum += emgValue; calCount++; }  // ignora o 1º segundo
    if (t >= 4000) { calState = 2; calStart = now; }
  } else if (calState == 2) {
    calMsg = "Prepare-se para contrair...";
    if (t >= 1500) { calState = 3; calStart = now; calPeak = 0; }
  } else if (calState == 3) {
    calMsg = "CONTRAIA com força!";
    if (emgValue > calPeak) calPeak = emgValue;
    if (t >= 3000) {
      int rest = calCount ? (int)(calSum / calCount) : 0;
      calState = 0;
      if ((int)calPeak - rest >= EMG_MIN_RANGE) {
        emgRest = rest;
        emgMax = (int)calPeak;
        emgCalibrated = true;
        saveEmgPrefs();
        calMsg = "Calibrado!";
      } else {
        calMsg = "Falhou: sinal fraco. Revise os eletrodos.";
      }
    }
  }
}

// Move a mão para um ponto entre a pose aberta (0) e a fechada (1)
bool applyLevel(float level) {
  int a = findPoseIndexByName(emgOpenPose);
  int f = findPoseIndexByName(emgClosePose);
  if (a == -1 || f == -1) return false;
  for (int i = 0; i < numServos; i++) {
    float ang = savedPoses[a].angles[i] + level * (savedPoses[f].angles[i] - savedPoses[a].angles[i]);
    targetPos[i] = clampRealAngle(i, (int)round(ang));
  }
  return true;
}

void updateEmg() {
  static unsigned long lastSample = 0;
  unsigned long now = millis();
  if (now - lastSample < EMG_SAMPLE_MS) return;
  lastSample = now;

  // Sobe rápido e desce devagar: evita a mão abrir enquanto você mantém a contração
  float raw = analogReadMilliVolts(EMG_PIN);
  float releaseMs = 100.0f + emgFirm * 15.0f;
  float alpha = (raw > emgValue) ? 0.05f : EMG_SAMPLE_MS / releaseMs;
  if (calState != 0) alpha = 0.05f;
  emgValue += alpha * (raw - emgValue);

  static unsigned long lastScope = 0;
  if (now - lastScope >= 20) {
    lastScope = now;
    scopeRaw[scopeSeq % SCOPE_N] = (uint16_t)raw;
    scopeEnv[scopeSeq % SCOPE_N] = (uint16_t)emgValue;
    scopeSeq++;
  }

  if (calState != 0) { updateCalibration(now); return; }
  if (!emgCalibrated) return;

  float level = (float)(emgPercent() - emgOffPct) / (emgOnPct - emgOffPct);
  level = constrain(level, 0.0f, 1.0f);
  if (level > 0.9f) level = 1.0f;
  if (level < 0.05f) level = 0.0f;

  // ignora pequenas oscilações para os servos não tremerem
  bool extreme = (level == 0.0f || level == 1.0f) && level != emgLevel;
  if (!extreme && fabs(level - emgLevel) < 0.08f) return;
  emgLevel = level;

  if (emgEnabled && !applyLevel(emgLevel)) {
    emgEnabled = false;
    calMsg = "EMG desativado: pose não encontrada.";
  }
}

void handleEmg() {
  String json = "{\"enabled\":" + String(emgEnabled ? "true" : "false");
  json += ",\"level\":" + String((int)(emgLevel * 100));
  json += ",\"firm\":" + String(emgFirm);
  json += ",\"mv\":" + String((int)emgValue);
  json += ",\"pct\":" + String(emgCalibrated ? emgPercent() : 0);
  json += ",\"onPct\":" + String(emgOnPct);
  json += ",\"offPct\":" + String(emgOffPct);
  json += ",\"open\":\"" + emgOpenPose + "\"";
  json += ",\"close\":\"" + emgClosePose + "\"";
  json += ",\"msg\":\"" + calMsg + "\"}";
  server.send(200, "application/json", json);
}

void handlePainel() {
  server.send_P(200, "text/html", painel_html);
}

// Envia só as amostras novas desde o último pedido
String scopeJson(uint32_t since) {
  if (since > scopeSeq || scopeSeq - since > SCOPE_N) since = scopeSeq > SCOPE_N ? scopeSeq - SCOPE_N : 0;

  String j;
  j.reserve(2600);
  j += "{\"seq\":" + String(scopeSeq) + ",\"s\":[";
  for (uint32_t i = since; i < scopeSeq; i++) {
    if (i > since) j += ",";
    j += "[" + String(scopeRaw[i % SCOPE_N]) + "," + String(scopeEnv[i % SCOPE_N]) + "]";
  }
  j += "],\"servo\":[";
  for (int i = 0; i < numServos; i++) {
    int vis = invertServo[i] ? 180 - lastWrittenPos[i] : lastWrittenPos[i];
    j += String(constrain(vis * 100 / visualMax[i], 0, 100)) + (i < numServos - 1 ? "," : "");
  }
  j += "],\"deg\":[";
  for (int i = 0; i < numServos; i++) {
    j += String(lastWrittenPos[i]) + (i < numServos - 1 ? "," : "");
  }
  int range = emgMax - emgRest;
  j += "],\"enabled\":" + String(emgEnabled ? "true" : "false");
  j += ",\"cal\":" + String(emgCalibrated ? "true" : "false");
  j += ",\"pct\":" + String(emgCalibrated ? emgPercent() : 0);
  j += ",\"level\":" + String((int)(emgLevel * 100));
  j += ",\"rest\":" + String(emgRest);
  j += ",\"max\":" + String(emgMax);
  j += ",\"onMv\":" + String(emgRest + range * emgOnPct / 100);
  j += ",\"offMv\":" + String(emgRest + range * emgOffPct / 100);
  j += ",\"msg\":\"" + String(calState != 0 ? calMsg : String("")) + "\"}";
  return j;
}

void handleScope() {
  uint32_t since = strtoul(server.arg("since").c_str(), nullptr, 10);
  server.send(200, "application/json", scopeJson(since));
}

// Painel via USB: envia os dados a cada 50 ms e recebe 'C' (calibrar) e 'E' (liga/desliga)
void startCalibration();
void setEmg(bool on);

void updateSerial() {
  static unsigned long lastSend = 0;
  static uint32_t sentSeq = 0;
  while (Serial.available()) {
    char c = Serial.read();
    if (c == 'C') startCalibration();
    if (c == 'E') setEmg(!emgEnabled);
  }
  if (millis() - lastSend < 50) return;
  lastSend = millis();
  String line = scopeJson(sentSeq);
  if (Serial.availableForWrite() >= (int)line.length() + 2) {  // não trava sem o PC lendo
    Serial.println(line);
    sentSeq = scopeSeq;
  }
}

void handleEmgCfg() {
  emgOpenPose = server.arg("open");
  emgClosePose = server.arg("close");
  if (server.hasArg("on")) emgOnPct = constrain(server.arg("on").toInt(), 15, 90);
  if (server.hasArg("off")) emgOffPct = constrain(server.arg("off").toInt(), 5, 80);
  if (server.hasArg("firm")) emgFirm = constrain(server.arg("firm").toInt(), 0, 100);
  if (emgOffPct > emgOnPct - 10) emgOffPct = emgOnPct - 10;  // histerese
  saveEmgPrefs();
  server.send(200, "text/plain", "OK");
}

void startCalibration() {
  emgEnabled = false;
  isPlaying = false;
  calState = 1;
  calStart = millis();
  calSum = 0;
  calCount = 0;
}

void handleEmgCal() {
  startCalibration();
  server.send(200, "text/plain", "OK");
}

// Retorna "OK", "NOCAL" ou "NOPOSE"
const char* enableEmg(bool on) {
  emgEnabled = false;
  if (!on) { calMsg = "EMG desativado"; return "OK"; }
  if (!emgCalibrated || calState != 0) return "NOCAL";
  if (findPoseIndexByName(emgOpenPose) == -1 || findPoseIndexByName(emgClosePose) == -1) return "NOPOSE";
  isPlaying = false;
  emgLevel = 0;
  applyLevel(0);
  emgEnabled = true;
  calMsg = "EMG ativo";
  return "OK";
}

void setEmg(bool on) { enableEmg(on); }

void handleEmgEnable() {
  server.send(200, "text/plain", enableEmg(server.arg("e") == "1"));
}

// --- ROTAS DO SERVIDOR WEB ---
void handleRoot() {
  server.send(200, "text/html", index_html);
}

void handleStatus() {
  String json = "{";
  json += "\"playing\":" + String(isPlaying ? "true" : "false") + ",";
  json += "\"looping\":" + String(isLooping ? "true" : "false") + ",";
  json += "\"speed\":" + String(moveSpeed) + ",";
  json += "\"smooth\":" + String(smoothness) + ",";

  json += "\"pos\":[";
  for (int i = 0; i < numServos; i++) {
    json += String(targetPos[i]) + (i < numServos - 1 ? "," : "");
  }
  json += "],";

  json += "\"poses\":[";
  for (int p = 0; p < poseCount; p++) {
    json += "{\"name\":\"" + savedPoses[p].name + "\",\"angles\":[";
    for (int i = 0; i < numServos; i++) {
      json += String(savedPoses[p].angles[i]) + (i < numServos - 1 ? "," : "");
    }
    json += "]}" + String(p < poseCount - 1 ? "," : "");
  }
  json += "]}";

  server.send(200, "application/json", json);
}

void handleSetServo() {
  emgEnabled = false;
  if (server.hasArg("s") && server.hasArg("v")) {
    isPlaying = false;
    int id = server.arg("s").toInt();
    int val = server.arg("v").toInt();
    if (id >= 0 && id < numServos) {
      int safeVal = clampRealAngle(id, val);
      if (targetPos[id] != safeVal) {
        targetPos[id] = safeVal;
      }
    }
  }
  server.send(200, "text/plain", "OK");
}

void handleSetMotion() {
  if (server.hasArg("speed")) {
    moveSpeed = constrain(server.arg("speed").toInt(), 10, 100);
  }
  if (server.hasArg("smooth")) {
    smoothness = constrain(server.arg("smooth").toInt(), 0, 95);
  }
  saveMotionPrefs();
  server.send(200, "text/plain", "OK");
}

void handleSaveSingle() {
  if (server.hasArg("s")) {
    int id = server.arg("s").toInt();
    if (id >= 0 && id < numServos) {
      prefs.begin("servo-home", false);
      String key = "s" + String(id);
      prefs.putInt(key.c_str(), clampRealAngle(id, targetPos[id]));
      prefs.end();
    }
  }
  server.send(200, "text/plain", "OK");
}

void handleSaveHome() {
  prefs.begin("servo-home", false);
  for (int i = 0; i < numServos; i++) {
    String key = "s" + String(i);
    prefs.putInt(key.c_str(), clampRealAngle(i, targetPos[i]));
  }
  prefs.end();
  server.send(200, "text/plain", "OK");
}

void handleGoHome() {
  emgEnabled = false;
  isPlaying = false;
  loadSavedHome();
  server.send(200, "text/plain", "OK");
}

void handleRecord() {
  if (server.hasArg("name")) {
    String name = server.arg("name");
    name.trim();
    if (name.length() > 0) {
      int existingIdx = findPoseIndexByName(name);
      if (existingIdx != -1) {
        for (int i = 0; i < numServos; i++) {
          savedPoses[existingIdx].angles[i] = clampRealAngle(i, targetPos[i]);
        }
        savePosesToFlash();
        server.send(200, "text/plain", "UPDATED");
        return;
      }

      if (poseCount < MAX_POSES) {
        savedPoses[poseCount].name = name;
        for (int i = 0; i < numServos; i++) {
          savedPoses[poseCount].angles[i] = clampRealAngle(i, targetPos[i]);
        }
        poseCount++;
        savePosesToFlash();
        server.send(200, "text/plain", "OK");
        return;
      } else {
        server.send(200, "text/plain", "FULL");
        return;
      }
    }
  }
  server.send(200, "text/plain", "ERR");
}

void handleLoadPose() {
  emgEnabled = false;
  if (server.hasArg("name")) {
    int idx = findPoseIndexByName(server.arg("name"));
    if (idx != -1) {
      isPlaying = false;
      for (int i = 0; i < numServos; i++) {
        targetPos[i] = clampRealAngle(i, savedPoses[idx].angles[i]);
      }
    }
  }
  server.send(200, "text/plain", "OK");
}

void handleDeletePose() {
  if (server.hasArg("name")) {
    int idx = findPoseIndexByName(server.arg("name"));
    if (idx != -1) {
      isPlaying = false;
      for (int p = idx; p < poseCount - 1; p++) {
        savedPoses[p] = savedPoses[p + 1];
      }
      poseCount--;
      savePosesToFlash();
    }
  }
  server.send(200, "text/plain", "OK");
}

void handleClear() {
  emgEnabled = false;
  isPlaying = false;
  poseCount = 0;
  queueLen = 0;
  savePosesToFlash();
  server.send(200, "text/plain", "OK");
}

void handlePlay() {
  emgEnabled = false;
  if (poseCount == 0) {
    server.send(200, "text/plain", "EMPTY");
    return;
  }

  queueLen = 0;
  String seqStr = server.hasArg("seq") ? server.arg("seq") : "";
  seqStr.trim();

  if (seqStr.length() == 0) {
    for (int i = 0; i < poseCount && queueLen < 100; i++) {
      playQueue[queueLen++] = i;
    }
  } else {
    int start = 0;
    while (start < (int)seqStr.length() && queueLen < 100) {
      int comma = seqStr.indexOf(',', start);
      String token = (comma == -1) ? seqStr.substring(start) : seqStr.substring(start, comma);
      token.trim();
      int idx = findPoseIndexByName(token);
      if (idx != -1) {
        playQueue[queueLen++] = idx;
      }
      if (comma == -1) break;
      start = comma + 1;
    }
  }

  if (queueLen == 0) {
    server.send(200, "text/plain", "EMPTY");
    return;
  }

  isLooping = (server.hasArg("loop") && server.arg("loop") == "1");
  currentQueueIdx = 0;
  isPlaying = true;
  waitingStepDelay = false;

  int firstPose = playQueue[0];
  for (int i = 0; i < numServos; i++) {
    targetPos[i] = clampRealAngle(i, savedPoses[firstPose].angles[i]);
  }

  server.send(200, "text/plain", "OK");
}

void handleStop() {
  emgEnabled = false;
  isPlaying = false;
  server.send(200, "text/plain", "OK");
}

void handleSetDelay() {
  if (server.hasArg("d")) {
    stepDelay = constrain(server.arg("d").toInt(), 100, 10000);
  }
  server.send(200, "text/plain", "OK");
}

void setup() {
  Serial.setTxBufferSize(1024);
  Serial.begin(115200);

  loadSavedHome();
  loadPosesFromFlash();
  loadEmgPrefs();
  analogSetPinAttenuation(EMG_PIN, ADC_11db);

  ESP32PWM::allocateTimer(0);
  ESP32PWM::allocateTimer(1);
  ESP32PWM::allocateTimer(2);
  ESP32PWM::allocateTimer(3);

  for (int i = 0; i < numServos; i++) {
    targetPos[i] = clampRealAngle(i, targetPos[i]);
    filteredPos[i] = (float)targetPos[i];
    lastWrittenPos[i] = targetPos[i];
    servos[i].setPeriodHertz(50);
    servos[i].attach(servoPins[i], 500, 2400);
    servos[i].write(targetPos[i]);
  }

  WiFi.softAP(ssid, password);

  server.on("/", handleRoot);
  server.on("/status", handleStatus);
  server.on("/set", handleSetServo);
  server.on("/setMotion", handleSetMotion);
  server.on("/saveSingle", handleSaveSingle);
  server.on("/saveHome", handleSaveHome);
  server.on("/goHome", handleGoHome);
  server.on("/record", handleRecord);
  server.on("/loadPose", handleLoadPose);
  server.on("/deletePose", handleDeletePose);
  server.on("/clear", handleClear);
  server.on("/play", handlePlay);
  server.on("/stop", handleStop);
  server.on("/setDelay", handleSetDelay);

  server.on("/painel", handlePainel);
  server.on("/scope", handleScope);
  server.on("/emg", handleEmg);
  server.on("/emgCfg", handleEmgCfg);
  server.on("/emgCal", handleEmgCal);
  server.on("/emgEnable", handleEmgEnable);

  server.begin();
}

void loop() {
  server.handleClient();

  updateEmg();
  updateSerial();
  updateServosSmooth();

  if (isPlaying && queueLen > 0) {
    if (!waitingStepDelay) {
      if (allServosReachedTarget()) {
        waitingStepDelay = true;
        lastStepTime = millis();
      }
    } else {
      if (millis() - lastStepTime >= (unsigned long)stepDelay) {
        waitingStepDelay = false;
        currentQueueIdx++;

        if (currentQueueIdx >= queueLen) {
          if (isLooping) {
            currentQueueIdx = 0;
          } else {
            isPlaying = false;
            return;
          }
        }

        int nextPose = playQueue[currentQueueIdx];
        for (int i = 0; i < numServos; i++) {
          targetPos[i] = clampRealAngle(i, savedPoses[nextPose].angles[i]);
        }
      }
    }
  }
}
