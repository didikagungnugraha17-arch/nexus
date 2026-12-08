#include "esp_camera.h"
#include <WiFi.h>
#include "esp_http_server.h"

// Konfigurasi ESP32-CAM 
static const char* AP_SSID      = "NEXUS CAM";
static const char* AP_PASSWORD  = "12080517"; 
static const uint8_t AP_CHANNEL = 1;           
static const uint8_t AP_MAX_CONN = 2;          

// Pin AI Thinker ESP32-CAM 
#define PWDN_GPIO_NUM     32
#define RESET_GPIO_NUM    -1
#define XCLK_GPIO_NUM      0
#define SIOD_GPIO_NUM     26
#define SIOC_GPIO_NUM     27
#define Y9_GPIO_NUM       35
#define Y8_GPIO_NUM       34
#define Y7_GPIO_NUM       39
#define Y6_GPIO_NUM       36
#define Y5_GPIO_NUM       21
#define Y4_GPIO_NUM       19
#define Y3_GPIO_NUM       18
#define Y2_GPIO_NUM        5
#define VSYNC_GPIO_NUM    25
#define HREF_GPIO_NUM     23
#define PCLK_GPIO_NUM     22

#define FLASH_LED_PIN      4
static const unsigned long FLASH_MAX_MS = 15000UL;

httpd_handle_t web_httpd = NULL;
httpd_handle_t stream_httpd = NULL;

volatile bool flashActive = false;
unsigned long flashStartMs = 0;

void setFlashState(bool on) {
  flashActive = on;
  digitalWrite(FLASH_LED_PIN, on ? HIGH : LOW);
  if (on) {
    flashStartMs = millis();
  }
}

void startCameraAP() {
  WiFi.disconnect(true, true);
  delay(100);
  WiFi.mode(WIFI_AP);
  delay(100);
  WiFi.setSleep(false);

  IPAddress local_ip(192, 168, 4, 1);
  IPAddress gateway(192, 168, 4, 1);
  IPAddress subnet(255, 255, 255, 0);
  WiFi.softAPConfig(local_ip, gateway, subnet);

  bool ok = WiFi.softAP(AP_SSID, AP_PASSWORD, AP_CHANNEL, false, AP_MAX_CONN);
  delay(200);

  WiFi.setTxPower(WIFI_POWER_19_5dBm);

  Serial.printf("[AP] Status: %s | SSID: %s | CH: %u | IP: %s\n",
                ok ? "AKTIF" : "GAGAL",
                AP_SSID,
                AP_CHANNEL,
                WiFi.softAPIP().toString().c_str());
}

static const char INDEX_HTML[] PROGMEM = R"rawliteral(
<!DOCTYPE html>
<html lang="id">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1, viewport-fit=cover">
<meta name="theme-color" content="#0b0f19">
<title>NEXUS CAM</title>
<style>
  :root{
    --bg:#0b0f19; --panel:#131a2a; --card:#1b2438; --line:#27324b;
    --text:#e8edf7; --muted:#8c98b3; --accent:#3b82f6; --flash:#fbbf24; --ok:#22c55e; --bad:#ef4444;
  }
  *{box-sizing:border-box;-webkit-tap-highlight-color:transparent}
  html,body{height:100%;margin:0}
  body{
    background:var(--bg);color:var(--text);
    font-family:system-ui,-apple-system,Segoe UI,Roboto,sans-serif;
    display:flex;flex-direction:column;height:100dvh;overflow:hidden;
    user-select:none;-webkit-user-select:none;
  }
  #stage{flex:1;position:relative;background:#000;overflow:hidden;min-height:0}
  #stream{
    position:absolute;left:50%;top:50%;
    object-fit:contain;
    transform:translate(-50%,-50%);
    will-change:transform;
  }
  #badge{
    position:absolute;top:10px;left:10px;z-index:2;
    display:flex;align-items:center;gap:7px;
    background:rgba(11,15,25,.65);backdrop-filter:blur(6px);
    padding:6px 12px;border-radius:999px;font-size:12px;font-weight:600;
  }
  #dot{width:9px;height:9px;border-radius:50%;background:var(--bad)}
  #dot.live{background:var(--ok);box-shadow:0 0 8px var(--ok);animation:pulse 1.6s infinite}
  @keyframes pulse{50%{opacity:.4}}
  #fsBtn{
    position:absolute;top:10px;right:10px;z-index:2;width:40px;height:40px;
    border:0;border-radius:12px;color:var(--text);font-size:18px;
    background:rgba(11,15,25,.65);backdrop-filter:blur(6px);
  }
  #panel{
    background:var(--panel);border-top:1px solid var(--line);
    padding:12px 12px calc(12px + env(safe-area-inset-bottom));
    display:flex;flex-direction:column;gap:10px;flex-shrink:0;
  }
  #title{display:none;font-weight:700;font-size:15px;letter-spacing:.3px}
  #title small{display:block;color:var(--muted);font-weight:500;font-size:11px;margin-top:2px}
  .row{display:grid;gap:8px}
  .row.two{grid-template-columns:1fr 1fr}
  .row.three{grid-template-columns:1fr 1fr 1fr}
  .btn{
    display:flex;flex-direction:column;align-items:center;justify-content:center;gap:4px;
    background:var(--card);color:var(--text);border:1px solid var(--line);
    border-radius:14px;padding:10px 6px;font-size:12px;font-weight:600;
    transition:transform .1s, background .2s, border-color .2s;
  }
  .btn .ic{font-size:20px;line-height:1}
  .btn:active{transform:scale(.95)}
  .btn.on{background:rgba(59,130,246,.18);border-color:var(--accent);color:#cfe0ff}
  #flashBtn{padding:14px 6px;font-size:13px}
  #flashBtn.on{
    background:linear-gradient(135deg,#f59e0b,var(--flash));color:#1a1204;border-color:var(--flash);
    box-shadow:0 0 18px rgba(251,191,36,.55);
  }
  .label{display:flex;justify-content:space-between;font-size:11px;color:var(--muted);margin:2px 2px -2px;text-transform:uppercase;letter-spacing:.8px}
  .angle-range{width:100%;accent-color:var(--accent)}
  @media (orientation:landscape){
    body{flex-direction:row}
    #panel{
      width:220px;border-top:0;border-left:1px solid var(--line);
      padding:10px calc(10px + env(safe-area-inset-right)) 10px 10px;
      overflow-y:auto;gap:8px;
    }
    #title{display:block}
    .btn{flex-direction:row;gap:8px;padding:9px 8px;font-size:12px;justify-content:flex-start}
    .btn .ic{font-size:17px}
    body.hidepanel #panel{display:none}
    #panelToggle{display:flex}
  }
  #panelToggle{
    display:none;position:absolute;bottom:10px;right:10px;z-index:2;
    width:40px;height:40px;align-items:center;justify-content:center;
    border:0;border-radius:12px;color:var(--text);font-size:18px;
    background:rgba(11,15,25,.65);backdrop-filter:blur(6px);
  }
</style>
</head>
<body>
  <div id="stage">
    <div id="badge"><span id="dot"></span><span id="status">Menghubungkan...</span></div>
    <button id="fsBtn" onclick="toggleFullscreen()" aria-label="Layar penuh">&#x26F6;</button>
    <button id="panelToggle" onclick="document.body.classList.toggle('hidepanel');fitStream()" aria-label="Sembunyikan panel">&#9776;</button>
    <img id="stream" alt="">
  </div>

  <div id="panel">
    <div id="title">NEXUS CAM<small>Jaringan lokal 192.168.4.1</small></div>

    <button id="flashBtn" class="btn" onclick="toggleFlash()">
      <span class="ic">&#128294;</span><span id="flashTxt">Flash: MATI</span>
    </button>

    <div class="label">Gambar</div>
    <div class="row two">
      <button id="hmirrorBtn" class="btn" onclick="toggleSensor('hmirror')"><span class="ic">&#8660;</span><span id="hmirrorTxt">Mirror: MATI</span></button>
      <button id="vflipBtn" class="btn" onclick="toggleSensor('vflip')"><span class="ic">&#8661;</span><span id="vflipTxt">Flip: MATI</span></button>
    </div>

    <div class="label"><span>Luruskan sudut</span><span id="angleVal">0&deg;</span></div>
    <input class="angle-range" id="angleSlider" type="range" min="-180" max="180" step="1" value="0" oninput="setAngle(this.value)">
    <div class="row three">
      <button class="btn" onclick="rotateView(-90)"><span class="ic">&#8634;</span>-90&deg;</button>
      <button class="btn" onclick="rotateView(90)"><span class="ic">&#8635;</span>+90&deg;</button>
      <button class="btn" onclick="rotateView(0,true)"><span class="ic">&#9211;</span>0&deg;</button>
    </div>
  </div>

<script>
  const img = document.getElementById('stream');
  const stage = document.getElementById('stage');
  const dot = document.getElementById('dot');
  const statusTxt = document.getElementById('status');
  const angleSlider = document.getElementById('angleSlider');
  const angleVal = document.getElementById('angleVal');
  let angle = 0;
  let flashTimer = null;
  let retryTimer = null;
  let isLive = false;

  function startStream(){
    if (retryTimer) { clearTimeout(retryTimer); retryTimer = null; }
    img.src = 'http://' + (location.hostname || '192.168.4.1') + ':81/stream?t=' + Date.now();
  }
  img.onload = function(){
    if (!isLive) {
      isLive = true;
      dot.className = 'live';
      statusTxt.textContent = 'LIVE';
      fitStream();
    }
  };
  img.onerror = function(){
    isLive = false;
    dot.className = '';
    statusTxt.textContent = 'Terputus, mencoba lagi...';
    if (!retryTimer) {
      retryTimer = setTimeout(startStream, 800);
    }
  };
  startStream();

  function normalizeAngle(deg){
    let a = Number(deg) % 360;
    if (a > 180) a -= 360;
    if (a < -180) a += 360;
    return Math.round(a);
  }

  function fitStream(){
    const w = stage.clientWidth, h = stage.clientHeight;
    const sideways = Math.abs(Math.round(angle / 90)) % 2 === 1;
    img.style.width  = (sideways ? h : w) + 'px';
    img.style.height = (sideways ? w : h) + 'px';
    img.style.transform = 'translate(-50%,-50%) rotate(' + angle + 'deg)';
    angleSlider.value = angle;
    angleVal.textContent = angle + '\u00B0';
  }
  function setAngle(deg){ angle = normalizeAngle(deg); fitStream(); }
  function rotateView(delta, reset){ angle = reset ? 0 : normalizeAngle(angle + delta); fitStream(); }
  window.addEventListener('resize', fitStream);
  window.addEventListener('orientationchange', function(){ setTimeout(fitStream, 200); });
  fitStream();

  let flashOn = 0;
  function setFlashUI(on){
    flashOn = on ? 1 : 0;
    if (flashTimer) { clearTimeout(flashTimer); flashTimer = null; }
    document.getElementById('flashBtn').classList.toggle('on', !!flashOn);
    document.getElementById('flashTxt').textContent = 'Flash: ' + (flashOn ? 'NYALA' : 'MATI');
    if (flashOn) flashTimer = setTimeout(() => setFlashUI(false), 15000);
  }
  async function toggleFlash(){
    const next = flashOn ? 0 : 1;
    try{
      const r = await fetch('/control?var=flash&val=' + next);
      if (r.ok) {
        const d = await r.json();
        setFlashUI(d.flash ? 1 : 0);
        return;
      }
    }catch(e){}
    setFlashUI(next);
  }

  const state = {vflip:0, hmirror:0};
  async function toggleSensor(name){
    const next = state[name] ? 0 : 1;
    try{
      const r = await fetch('/control?var=' + name + '&val=' + next);
      if (r.ok) {
        const d = await r.json();
        state[name] = d[name] ? 1 : 0;
      } else {
        state[name] = next;
      }
    }catch(e){
      state[name] = next;
    }
    document.getElementById(name + 'Btn').classList.toggle('on', !!state[name]);
    const label = (name === 'hmirror') ? 'Mirror' : 'Flip';
    document.getElementById(name + 'Txt').textContent = label + ': ' + (state[name] ? 'NYALA' : 'MATI');
  }

  function toggleFullscreen(){
    if (!document.fullscreenElement) {
      (document.documentElement.requestFullscreen || document.documentElement.webkitRequestFullscreen || function(){}).call(document.documentElement);
    } else {
      (document.exitFullscreen || document.webkitExitFullscreen || function(){}).call(document.documentElement);
    }
    setTimeout(fitStream, 250);
  }
</script>
</body>
</html>
)rawliteral";

static esp_err_t index_handler(httpd_req_t *req) {
  httpd_resp_set_type(req, "text/html");
  return httpd_resp_send(req, INDEX_HTML, HTTPD_RESP_USE_STRLEN);
}

static esp_err_t control_handler(httpd_req_t *req) {
  char query[64];
  char var[16];
  char val[8];

  if (httpd_req_get_url_query_str(req, query, sizeof(query)) != ESP_OK ||
      httpd_query_key_value(query, "var", var, sizeof(var)) != ESP_OK ||
      httpd_query_key_value(query, "val", val, sizeof(val)) != ESP_OK) {
    httpd_resp_send_404(req);
    return ESP_FAIL;
  }

  int value = atoi(val) ? 1 : 0;
  sensor_t *s = esp_camera_sensor_get();
  char resp[48];

  if (!strcmp(var, "flash")) {
    setFlashState(value != 0);
    snprintf(resp, sizeof(resp), "{\"ok\":true,\"flash\":%d}", flashActive ? 1 : 0);
  } else if (!strcmp(var, "vflip")) {
    if (!s) { httpd_resp_send_500(req); return ESP_FAIL; }
    s->set_vflip(s, value);
    snprintf(resp, sizeof(resp), "{\"ok\":true,\"vflip\":%d}", value);
  } else if (!strcmp(var, "hmirror")) {
    if (!s) { httpd_resp_send_500(req); return ESP_FAIL; }
    s->set_hmirror(s, value);
    snprintf(resp, sizeof(resp), "{\"ok\":true,\"hmirror\":%d}", value);
  } else {
    httpd_resp_send_404(req);
    return ESP_FAIL;
  }

  httpd_resp_set_type(req, "application/json");
  return httpd_resp_send(req, resp, HTTPD_RESP_USE_STRLEN);
}

#define PART_BOUNDARY "123456789000000000000987654321"
static const char* STREAM_CONTENT_TYPE = "multipart/x-mixed-replace;boundary=" PART_BOUNDARY;
static const char* STREAM_BOUNDARY = "\r\n--" PART_BOUNDARY "\r\n";
static const char* STREAM_PART = "Content-Type: image/jpeg\r\nContent-Length: %u\r\n\r\n";

static esp_err_t stream_handler(httpd_req_t *req) {
  camera_fb_t *fb = NULL;
  esp_err_t res = ESP_OK;
  char part_buf[64];

  res = httpd_resp_set_type(req, STREAM_CONTENT_TYPE);
  if (res != ESP_OK) return res;

  while (true) {
    fb = esp_camera_fb_get();
    if (!fb) {
      res = ESP_FAIL;
    } else {
      size_t hlen = snprintf(part_buf, sizeof(part_buf), STREAM_PART, (unsigned int)fb->len);
      res = httpd_resp_send_chunk(req, STREAM_BOUNDARY, strlen(STREAM_BOUNDARY));
      if (res == ESP_OK) res = httpd_resp_send_chunk(req, part_buf, hlen);
      if (res == ESP_OK) res = httpd_resp_send_chunk(req, (const char *)fb->buf, fb->len);
      esp_camera_fb_return(fb);
    }
    if (res != ESP_OK) break;
    delay(20);
  }
  return res;
}

void startServers() {
  httpd_config_t config = HTTPD_DEFAULT_CONFIG();
  config.lru_purge_enable = true;

  httpd_uri_t index_uri   = {"/",        HTTP_GET, index_handler,   NULL};
  httpd_uri_t control_uri = {"/control", HTTP_GET, control_handler, NULL};
  httpd_uri_t stream_uri  = {"/stream",  HTTP_GET, stream_handler,  NULL};

  config.server_port = 80;
  if (httpd_start(&web_httpd, &config) == ESP_OK) {
    httpd_register_uri_handler(web_httpd, &index_uri);
    httpd_register_uri_handler(web_httpd, &control_uri);
  }

  config.server_port += 1;
  config.ctrl_port   += 1;
  if (httpd_start(&stream_httpd, &config) == ESP_OK) {
    httpd_register_uri_handler(stream_httpd, &stream_uri);
  }
}

void setup() {
  Serial.begin(115200);

  pinMode(FLASH_LED_PIN, OUTPUT);
  setFlashState(false);

  camera_config_t config;
  config.sccb_i2c_port = -1;
  config.ledc_channel = LEDC_CHANNEL_0;
  config.ledc_timer   = LEDC_TIMER_0;
  config.pin_d0 = Y2_GPIO_NUM;
  config.pin_d1 = Y3_GPIO_NUM;
  config.pin_d2 = Y4_GPIO_NUM;
  config.pin_d3 = Y5_GPIO_NUM;
  config.pin_d4 = Y6_GPIO_NUM;
  config.pin_d5 = Y7_GPIO_NUM;
  config.pin_d6 = Y8_GPIO_NUM;
  config.pin_d7 = Y9_GPIO_NUM;
  config.pin_xclk = XCLK_GPIO_NUM;
  config.pin_pclk = PCLK_GPIO_NUM;
  config.pin_vsync = VSYNC_GPIO_NUM;
  config.pin_href = HREF_GPIO_NUM;
  config.pin_sccb_sda = SIOD_GPIO_NUM;
  config.pin_sccb_scl = SIOC_GPIO_NUM;
  config.pin_pwdn = PWDN_GPIO_NUM;
  config.pin_reset = RESET_GPIO_NUM;
  config.xclk_freq_hz = 20000000;
  config.pixel_format = PIXFORMAT_JPEG;
  config.grab_mode = CAMERA_GRAB_LATEST;

  // Resolusi diturunkan ke QVGA (320x240) agar lebih stabil di ruang terbuka
  if (psramFound()) {
    config.frame_size = FRAMESIZE_QVGA;
    config.jpeg_quality = 20;
    config.fb_count = 2;
    config.fb_location = CAMERA_FB_IN_PSRAM;
  } else {
    config.frame_size = FRAMESIZE_QQVGA;
    config.jpeg_quality = 22;
    config.fb_count = 1;
    config.fb_location = CAMERA_FB_IN_DRAM;
  }

  esp_err_t err = esp_camera_init(&config);
  if (err != ESP_OK) {
    Serial.printf("Kamera gagal diinisialisasi: 0x%x\n", err);
    return;
  }

  startCameraAP();
  startServers();
}

void loop() {
  if (flashActive && (millis() - flashStartMs >= FLASH_MAX_MS)) {
    setFlashState(false);
  }
  delay(50);
}
