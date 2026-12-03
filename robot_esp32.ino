#include "esp_camera.h"
#include "soc/soc.h"
#include "soc/rtc_cntl_reg.h"
#include <WiFi.h>
#include <WebServer.h>

// ============================================================
// PINOS DA CAMERA (AI-THINKER)
// ============================================================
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

// ============================================================
// PINOS DO MOTOR (L298N)
// ============================================================
int gpLb = 14;
int gpLf = 13;
int gpRb = 33;
int gpRf = 15;
int gpLed = 4;
int ENR  = 2;
int ENL  = 12;

// ============================================================
// WIFI DO ROBO
// ============================================================
const char* AP_SSID  = "PROJETOEVA";
const char* AP_SENHA = "alertadefofura";
WebServer server(80);

// ============================================================
// PARAMETROS AJUSTAVEIS
// ============================================================
enum CorAlvo { RED, YELLOW, BLUE, GREEN };
CorAlvo TARGET_COLOR = RED;

int VELOCIDADE_BUSCA       = 145;
int VELOCIDADE_APROX       = 185;
int VELOCIDADE_ESTOURO     = 255;
int VELOCIDADE_RECUO       = 150;
int VELOCIDADE_RECUPERACAO = 160;
int VELOCIDADE_MANUAL      = 180;

int LIMIAR_PIXELS_MINIMO   = 28;
int LIMIAR_AREA_ESTOURO    = 1900;
int PASSO_AMOSTRAGEM       = 3;

unsigned long TEMPO_ESTOURO_MS              = 1700;
unsigned long TEMPO_MAXIMO_APROXIMANDO_MS   = 5200;
unsigned long TEMPO_SEM_PROGRESSO_MS        = 1400;
unsigned long TEMPO_RECUO_MS                = 420;
unsigned long TEMPO_GIRO_RECUP_MS           = 420;

int BRILHO_MIN = 85;
int SAT_MIN    = 35;
bool ledLigado = false;

volatile bool cameraBloqueada = false;

// ============================================================
// MODOS E ESTADOS
// ============================================================
enum ModoRobo { MODO_AUTONOMO, MODO_MANUAL };
ModoRobo modoAtual = MODO_AUTONOMO;

enum Estado { AGUARDANDO, PROCURANDO, APROXIMANDO, ESTOURANDO, RECUPERANDO, PRONTO };
Estado estadoAtual = AGUARDANDO;
volatile bool missaoIniciada = false;

enum ComandoManual { CMD_STOP, CMD_FRENTE, CMD_RE, CMD_ESQ, CMD_DIR };
ComandoManual comandoManualAtual = CMD_STOP;

unsigned long tEstouroInicio = 0;
unsigned long tAproximandoInicio = 0;
unsigned long tRecuperacaoInicio = 0;
int ultimaAreaBoa = 0;
unsigned long tUltimoProgresso = 0;
bool recuperacaoGirandoDireita = true;

// ============================================================
// MOTOR
// ============================================================
void initMotors() {
  pinMode(gpLb, OUTPUT);
  pinMode(gpLf, OUTPUT);
  pinMode(gpRb, OUTPUT);
  pinMode(gpRf, OUTPUT);
  pinMode(gpLed, OUTPUT);
  pinMode(ENR, OUTPUT);
  pinMode(ENL, OUTPUT);

  ledcSetup(2, 5000, 8);
  ledcSetup(12, 5000, 8);
  ledcAttachPin(ENR, 2);
  ledcAttachPin(ENL, 12);
  ledcWrite(ENR, 0);
  ledcWrite(ENL, 0);
}

void WheelAct(int speed_R, int speed_L, int nLf, int nLb, int nRf, int nRb) {
  ledcWrite(ENR, speed_R);
  ledcWrite(ENL, speed_L);
  digitalWrite(gpLf, nLf);
  digitalWrite(gpLb, nLb);
  digitalWrite(gpRf, nRf);
  digitalWrite(gpRb, nRb);
}

void motorParar()                { WheelAct(0, 0, LOW, LOW, LOW, LOW); }
void motorFrente(int v)          { WheelAct(v, v, HIGH, LOW, HIGH, LOW); }
void motorRe(int v)              { WheelAct(v, v, LOW, HIGH, LOW, HIGH); }
void motorGiraDir(int v)         { WheelAct(v, v, HIGH, LOW, LOW, HIGH); }
void motorGiraEsq(int v)         { WheelAct(v, v, LOW, HIGH, HIGH, LOW); }
void motorCurva(int vEsq, int vDir) { WheelAct(vDir, vEsq, HIGH, LOW, HIGH, LOW); }

// ============================================================
// CAMERA
// ============================================================
void initCamera() {
  camera_config_t config;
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
  config.pin_xclk  = XCLK_GPIO_NUM;
  config.pin_pclk  = PCLK_GPIO_NUM;
  config.pin_vsync = VSYNC_GPIO_NUM;
  config.pin_href  = HREF_GPIO_NUM;
  config.pin_sccb_sda = SIOD_GPIO_NUM;
  config.pin_sccb_scl = SIOC_GPIO_NUM;
  config.pin_pwdn  = PWDN_GPIO_NUM;
  config.pin_reset = RESET_GPIO_NUM;
  
  config.xclk_freq_hz = 10000000; 
  config.pixel_format = PIXFORMAT_RGB565; 
  config.frame_size   = FRAMESIZE_QQVGA;
  
  if (psramFound()) {
    config.fb_count   = 2; 
    config.fb_location = CAMERA_FB_IN_PSRAM;
  } else {
    config.fb_count   = 1; 
    config.fb_location = CAMERA_FB_IN_DRAM;
  }
  config.grab_mode    = CAMERA_GRAB_LATEST;

  esp_err_t err = esp_camera_init(&config);
  if (err != ESP_OK) {
    Serial.printf("Falha ao iniciar camera: 0x%x\n", err);
    return;
  }

  sensor_t *s = esp_camera_sensor_get();
  s->set_vflip(s, 1);
  s->set_hmirror(s, 1);
  s->set_whitebal(s, 1);       
  s->set_awb_gain(s, 1);       
  s->set_wb_mode(s, 0);        
  s->set_exposure_ctrl(s, 1);  
  s->set_gain_ctrl(s, 1);      
  s->set_aec2(s, 0);           
  s->set_saturation(s, 0);     
  s->set_contrast(s, 0);       
  s->set_brightness(s, 0);
}

// ============================================================
// COR
// ============================================================
inline int saturacaoRGB(uint8_t r, uint8_t g, uint8_t b) {
  uint8_t mx = max(r, max(g, b));
  uint8_t mn = min(r, min(g, b));
  return (int)mx - (int)mn;
}

bool pixelBateComAlvo(uint8_t r, uint8_t g, uint8_t b) {
  int brilho = r + g + b;
  if (brilho < BRILHO_MIN) return false;
  int sat = saturacaoRGB(r, g, b);
  if (sat < SAT_MIN) return false;

  if (TARGET_COLOR == RED) {
    return ((r > 80) && (r - g >= 35) && (r - b >= 35)) || ((r > 95) && (g < r - 20) && (b < r - 25));
  }
  if (TARGET_COLOR == YELLOW) {
    return ((r > 95) && (g > 95) && (b < 110) && (abs((int)r - (int)g) <= 55)) || ((r > b + 45) && (g > b + 45) && (abs((int)r - (int)g) <= 65));
  }
  if (TARGET_COLOR == BLUE) {
    return ((b > 75) && (b - r >= 30) && (b - g >= 20)) || ((b > 95) && (r < b - 20) && (g < b - 10));
  }
  if (TARGET_COLOR == GREEN) {
    bool verde1 = (g > 80) && (g - r >= 22) && (g - b >= 22);
    bool verde2 = (g > 95) && (b < g - 15) && (r < g - 10);
    bool pareceAmarelo = (r > 70) && (abs((int)r - (int)g) < 35) && (b < r - 20);
    return (verde1 || verde2) && !pareceAmarelo;
  }
  return false;
}

// ============================================================
// ANALISE DO FRAME
// ============================================================
void analisarFrame(int &pixelsEsq, int &pixelsCentro, int &pixelsDir, int &areaTotal) {
  pixelsEsq = pixelsCentro = pixelsDir = areaTotal = 0;

  if (cameraBloqueada) return; 
  cameraBloqueada = true;

  camera_fb_t *fb = esp_camera_fb_get();
  if (!fb) { cameraBloqueada = false; return; }

  int largura = fb->width;
  int altura  = fb->height;
  uint16_t *pixels = (uint16_t *)fb->buf;

  int faixa1 = largura / 3;
  int faixa2 = (largura * 2) / 3;
  int yIni = altura / 8;
  int yFim = altura - (altura / 8);

  for (int y = yIni; y < yFim; y += PASSO_AMOSTRAGEM) {
    for (int x = 0; x < largura; x += PASSO_AMOSTRAGEM) {
      uint16_t pix = pixels[y * largura + x];
      pix = (pix >> 8) | (pix << 8);
      uint8_t r = ((pix >> 11) & 0x1F) << 3;
      uint8_t g = ((pix >> 5)  & 0x3F) << 2;
      uint8_t b = (pix & 0x1F) << 3;

      if (pixelBateComAlvo(r, g, b)) {
        areaTotal++;
        if (x < faixa1) pixelsEsq++;
        else if (x < faixa2) pixelsCentro++;
        else pixelsDir++;
      }
    }
  }
  esp_camera_fb_return(fb);
  cameraBloqueada = false;
}

// ============================================================
// TEXTO DA INTERFACE
// ============================================================
String nomeCorAtual() {
  switch (TARGET_COLOR) {
    case RED: return "Vermelho"; case YELLOW: return "Amarelo";
    case BLUE: return "Azul"; case GREEN: return "Verde";
  }
  return "?";
}

String nomeEstadoAtual() {
  switch (estadoAtual) {
    case AGUARDANDO: return "Aguardando"; case PROCURANDO: return "Procurando balao";
    case APROXIMANDO: return "Aproximando"; case ESTOURANDO: return "Estourando!";
    case RECUPERANDO: return "Recuperando"; case PRONTO: return "Missao concluida";
  }
  return "?";
}

String nomeModoAtual() { return (modoAtual == MODO_MANUAL) ? "MANUAL" : "AUTONOMO"; }

String nomeComandoManual() {
  switch (comandoManualAtual) {
    case CMD_FRENTE: return "Frente"; case CMD_RE: return "Re";
    case CMD_ESQ: return "Esquerda"; case CMD_DIR: return "Direita"; case CMD_STOP: return "Parado";
  }
  return "Parado";
}

// ============================================================
// PAGINA DA CÂMERA ISOLADA 
// ============================================================
void paginaCameraIsolada() {
  String html = "<!DOCTYPE html><html><head><meta charset='utf-8'>";
  html += "<meta name='viewport' content='width=device-width, initial-scale=1'>";
  html += "<title>AD174 - Camera Monitor</title>";
  html += "<style>body{margin:0;background:#111;display:flex;justify-content:center;align-items:center;height:100vh;color:#fff;font-family:Arial;}</style></head><body>";
  html += "<div style='text-align:center;'>";
  html += "  <h3>Visao do Cacador em Tempo Real</h3>";
  html += "  <img id='liveImage' src='' style='width:95vw;max-width:480px;border-radius:12px;border:4px solid #333;transform:scaleX(-1);'>";
  html += "</div>";
  html += "<script>";
  html += "  setInterval(() => {";
  html += "    let img = document.getElementById('liveImage');";
  html += "    let tempImg = new Image();";
  html += "    tempImg.onload = function() { img.src = this.src; };"; 
  html += "    tempImg.src = '/capture?t=' + Date.now();";
  html += "  }, 150);";
  html += "</script></body></html>";
  server.send(200, "text/html", html);
}

// ============================================================
// PAGINA WEB PRINCIPAL (ATUALIZADA SEM RECARREGAMENTO)
// ============================================================
void paginaPrincipal() {
  String html = "<!DOCTYPE html><html><head><meta charset='utf-8'>";
  html += "<meta name='viewport' content='width=device-width, initial-scale=1.0, user-scalable=no'>";
  html += "<title>AD174 - Cacador de Balao</title>";
  html += "<style>";
  html += "body{font-family:Arial,sans-serif;text-align:center;background:#1f1f1f;color:#fff;padding:18px;margin:0;-webkit-user-select:none;user-select:none;}";
  html += ".box{max-width:480px;margin:0 auto;background:#2a2a2a;padding:18px;border-radius:18px;box-shadow:0 0 20px rgba(0,0,0,.25);}";
  html += "h2{margin-top:0}";
  html += "button{width:92%;padding:16px;margin:7px;font-size:18px;border:none;border-radius:12px;font-weight:bold;cursor:pointer;touch-action:manipulation;}";
  html += ".r{background:#c0392b;color:#fff;} .y{background:#f1c40f;color:#111;} .b{background:#2980b9;color:#fff;} .g{background:#27ae60;color:#fff;}";
  html += ".start{background:#8e44ad;color:#fff;} .manual{background:#16a085;color:#fff;} .auto{background:#34495e;color:#fff;} .stop{background:#e74c3c;color:#fff;}";
  html += ".navbtn{width:28%;margin:6px;padding:22px 16px;font-size:22px;background:#34495e;color:#fff;user-select:none;-webkit-user-select:none;}";
  html += ".small{font-size:14px;color:#bbb} hr{border:none;border-top:1px solid #444;margin:18px 0;} a{color:#aaa}";
  html += "</style></head><body>";

  html += "<div class='box'>";
  html += "<h2>Cacador de Balao - AD174</h2>";
  
  html += "<p>Cor selecionada: <b id='lblCor'>" + nomeCorAtual() + "</b></p>";
  html += "<p>Modo: <b id='lblModo'>" + nomeModoAtual() + "</b></p>";
  html += "<p>Estado: <b id='lblEstado'>" + nomeEstadoAtual() + "</b></p>";
  html += "<p id='panelManual' style='display:" + String(modoAtual == MODO_MANUAL ? "block" : "none") + "'>Comando manual: <b id='lblCmd'>" + nomeComandoManual() + "</b></p>";

  html += "<hr>";
  html += "<h3>Visao da Camera Ao Vivo</h3>";
  html += "<button style='background:#e67e22;color:#fff;' onclick=\"window.open('/cam', '_blank')\">ABRIR CÂMERA EM OUTRA ABA ↗</button>";
  html += "<button id='btnCam' style='background:#2980b9;color:#fff;' onclick='toggleCamera()'>VER NESTA ABA</button>";
  html += "<div id='cameraContainer' style='display:none;margin-top:10px;'>";
  html += "  <img id='liveImage' src='' style='width:100%;max-width:320px;border-radius:12px;border:3px solid #444;transform:scaleX(-1);'>";
  html += "</div>";

  html += "<hr>";
  html += "<h3>Iluminacao da Camera (Flash)</h3>";
  html += "<button id='btnFlash' style='background:" + String(ledLigado ? "#d35400" : "#7f8c8d") + ";color:#fff;' onclick='enviarRequisicao(\"/toggleled\")'>" + String(ledLigado ? "DESLIGAR FLASH" : "LIGAR FLASH") + "</button>";

  html += "<hr>";
  html += "<h3>Escolher cor do balao</h3>";
  html += "<button class='r' onclick='enviarRequisicao(\"/cor?c=r\")'>VERMELHO</button>";
  html += "<button class='y' onclick='enviarRequisicao(\"/cor?c=y\")'>AMARELO</button>";
  html += "<button class='b' onclick='enviarRequisicao(\"/cor?c=b\")'>AZUL</button>";
  html += "<button class='g' onclick='enviarRequisicao(\"/cor?c=g\")'>VERDE</button>";

  html += "<hr>";
  html += "<h3>Missao automatica</h3>";
  html += "<button class='start' onclick='enviarRequisicao(\"/iniciar\")'>INICIAR MISSAO</button>";
  html += "<button class='auto' onclick='enviarRequisicao(\"/modo?m=auto\")'>MODO AUTONOMO</button>";

  html += "<hr>";
  html += "<h3>Controle manual (Segure para mover)</h3>";
  html += "<button class='manual' onclick='enviarRequisicao(\"/modo?m=manual\")'>MUDAR PARA MODO MANUAL</button>";

  // INTERFACE DE BOTÕES DE PRESSIONAR
  html += "<div style='margin-top:10px; user-select: none; -webkit-user-select: none;'>";
  html += "  <button class='navbtn' onmousedown='enviarCmd(\"f\")' onmouseup='enviarCmd(\"s\")' ontouchstart='enviarCmd(\"f\")' ontouchend='enviarCmd(\"s\")'>▲</button><br>";
  html += "  <button class='navbtn' onmousedown='enviarCmd(\"e\")' onmouseup='enviarCmd(\"s\")' ontouchstart='enviarCmd(\"e\")' ontouchend='enviarCmd(\"s\")'>◀</button>";
  html += "  <button class='navbtn' style='background:#e74c3c;' onclick='enviarCmd(\"s\")'>■</button>";
  html += "  <button class='navbtn' onmousedown='enviarCmd(\"d\")' onmouseup='enviarCmd(\"s\")' ontouchstart='enviarCmd(\"d\")' ontouchend='enviarCmd(\"s\")'>▶</button><br>";
  html += "  <button class='navbtn' onmousedown='enviarCmd(\"r\")' onmouseup='enviarCmd(\"s\")' ontouchstart='enviarCmd(\"r\")' ontouchend='enviarCmd(\"s\")'>▼</button>";
  html += "</div>";

  html += "<hr><p class='small'>Debug: <a href='/debugcor'>ver RGB da camera</a></p>";
  html += "</div>";

  // JAVASCRIPT CORRIGIDO: Ajax sem recarregar e lógica push-button
  html += "<script>";
  html += "function enviarRequisicao(url) {";
  html += "  fetch(url).then(() => atualizarStatus());";
  html += "}";
  
  html += "function enviarCmd(comando) {";
  html += "  fetch('/cmd?c=' + comando);";
  html += "}";

  html += "function atualizarStatus() {";
  html += "  fetch('/status').then(res => res.json()).then(data => {";
  html += "    document.getElementById('lblCor').innerText = data.cor;";
  html += "    document.getElementById('lblModo').innerText = data.modo;";
  html += "    document.getElementById('lblEstado').innerText = data.estado;";
  html += "    let panel = document.getElementById('panelManual');";
  html += "    let btnFlash = document.getElementById('btnFlash');";
  
  html += "    if(data.led) { btnFlash.innerText = 'DESLIGAR FLASH'; btnFlash.style.background = '#d35400'; }";
  html += "    else { btnFlash.innerText = 'LIGAR FLASH'; btnFlash.style.background = '#7f8c8d'; }";
  
  html += "    if(data.modo === 'MANUAL') { panel.style.display = 'block'; document.getElementById('lblCmd').innerText = data.comando; }";
  html += "    else { panel.style.display = 'none'; }";
  html += "  }).catch(err => console.log(err));";
  html += "}";
  html += "setInterval(atualizarStatus, 1000);"; 
  
  html += "let camInterval = null;";
  html += "function toggleCamera() {";
  html += "  let container = document.getElementById('cameraContainer');";
  html += "  let img = document.getElementById('liveImage');";
  html += "  let btn = document.getElementById('btnCam');";
  html += "  if (container.style.display === 'none') {";
  html += "    container.style.display = 'block'; btn.innerText = 'FECHAR VISÃO'; btn.style.background = '#e74c3c';";
  html += "    camInterval = setInterval(() => {";
  html += "      let tempImg = new Image(); tempImg.onload = function() { img.src = this.src; }; tempImg.src = '/capture?t=' + Date.now();";
  html += "    }, 150);"; 
  html += "  } else {";
  html += "    container.style.display = 'none'; btn.innerText = 'VER NESTA ABA'; btn.style.background = '#2980b9';";
  html += "    clearInterval(camInterval); img.src = '';";
  html += "  }";
  html += "}";
  html += "</script>";

  html += "</body></html>";
  server.send(200, "text/html", html);
}

// ============================================================
// ROTAS WEB E ENDPOINTS (MUDADO DE REDIRECT 303 PARA CONTINUO)
// ============================================================
void escolherCor() {
  if (server.hasArg("c")) {
    String c = server.arg("c");
    if (c == "r") TARGET_COLOR = RED; else if (c == "y") TARGET_COLOR = YELLOW;
    else if (c == "b") TARGET_COLOR = BLUE; else if (c == "g") TARGET_COLOR = GREEN;
  }
  server.send(200, "text/plain", "OK");
}

void alternarLedFlash() {
  ledLigado = !ledLigado;
  if (ledLigado) ledcWrite(7, 180); 
  else ledcWrite(7, 0);
  server.send(200, "text/plain", "OK");
}

void capturarFoto() {
  if (cameraBloqueada) {
    server.send(503, "text/plain", "Ocupada"); 
    return;
  }
  cameraBloqueada = true;

  camera_fb_t *fb = esp_camera_fb_get();
  if (!fb) {
    cameraBloqueada = false;
    server.send(500, "text/plain", "Erro no sensor da camera");
    return;
  }

  uint8_t *jpeg_buf = NULL;
  size_t jpeg_len = 0;
  
  bool convertido = frame2jpg(fb, 50, &jpeg_buf, &jpeg_len);
  esp_camera_fb_return(fb);
  cameraBloqueada = false; 

  if (!convertido) {
    server.send(500, "text/plain", "Erro de conversao JPEG");
    return;
  }

  server.send_P(200, "image/jpeg", (const char*)jpeg_buf, jpeg_len);
  free(jpeg_buf); 
}

void obtenerStatus() {
  String json = "{\"cor\":\"" + nomeCorAtual() + 
                "\",\"modo\":\"" + nomeModoAtual() + 
                "\",\"estado\":\"" + nomeEstadoAtual() + 
                "\",\"comando\":\"" + nomeComandoManual() + 
                "\",\"led\":" + String(ledLigado ? "true" : "false") + "}";
  server.send(200, "application/json", json);
}

void iniciarMissao() {
  modoAtual = MODO_AUTONOMO; missaoIniciada = true; estadoAtual = PROCURANDO;
  ultimaAreaBoa = 0; tUltimoProgresso = millis(); comandoManualAtual = CMD_STOP;
  server.send(200, "text/plain", "OK");
}

void trocarModo() {
  if (server.hasArg("m")) {
    String m = server.arg("m");
    if (m == "manual") {
      modoAtual = MODO_MANUAL; missaoIniciada = false; estadoAtual = AGUARDANDO;
      comandoManualAtual = CMD_STOP; motorParar();
    } else if (m == "auto") {
      modoAtual = MODO_AUTONOMO; comandoManualAtual = CMD_STOP; motorParar();
      estadoAtual = AGUARDANDO; missaoIniciada = false;
    }
  }
  server.send(200, "text/plain", "OK");
}

void comandoManualWeb() {
  if (server.hasArg("c")) {
    String c = server.arg("c");
    modoAtual = MODO_MANUAL; missaoIniciada = false; estadoAtual = AGUARDANDO;
    if (c == "f") comandoManualAtual = CMD_FRENTE; else if (c == "r") comandoManualAtual = CMD_RE;
    else if (c == "e") comandoManualAtual = CMD_ESQ; else if (c == "d") comandoManualAtual = CMD_DIR;
    else { comandoManualAtual = CMD_STOP; motorParar(); }
  }
  server.send(200, "text/plain", "OK");
}

void debugCor() {
  camera_fb_t *fb = esp_camera_fb_get();
  if (!fb) { server.send(500, "text/plain", "sem frame"); return; }
  int largura = fb->width, altura = fb->height;
  uint16_t *pixels = (uint16_t *)fb->buf;
  long sr = 0, sg = 0, sb = 0; int n = 0;
  for (int y = altura / 3; y < 2 * altura / 3; y += 2) {
    for (int x = largura / 3; x < 2 * largura / 3; x += 2) {
      uint16_t pix = pixels[y * largura + x]; pix = (pix >> 8) | (pix << 8);
      uint8_t r = ((pix >> 11) & 0x1F) << 3, g = ((pix >> 5)  & 0x3F) << 2, b = (pix & 0x1F) << 3;
      sr += r; sg += g; sb += b; n++;
    }
  }
  esp_camera_fb_return(fb);
  int mr = n ? sr / n : 0, mg = n ? sg / n : 0, mb = n ? sb / n : 0;
  int sat = max(mr, max(mg, mb)) - min(mr, min(mg, mb));
  String out = "R=" + String(mr) + " G=" + String(mg) + " B=" + String(mb) + " SAT=" + String(sat) + " CorSelecionada=" + nomeCorAtual() + " Modo=" + nomeModoAtual();
  server.send(200, "text/plain", out);
}

void initWebServer() {
  server.on("/", paginaPrincipal);
  server.on("/cam", paginaCameraIsolada); 
  server.on("/cor", escolherCor);
  server.on("/toggleled", alternarLedFlash);
  server.on("/iniciar", iniciarMissao);
  server.on("/modo", trocarModo);
  server.on("/cmd", comandoManualWeb);
  server.on("/debugcor", debugCor);
  server.on("/capture", capturarFoto); 
  server.on("/status", obtenerStatus);
  server.begin();
}

// ============================================================
// RECUPERACAO E CONTROLE MANUAL
// ============================================================
void entrarEmRecuperacao(const char* motivo) {
  estadoAtual = RECUPERANDO; tRecuperacaoInicio = millis();
  recuperacaoGirandoDireita = !recuperacaoGirandoDireita;
}

void executarControleManual() {
  switch (comandoManualAtual) {
    case CMD_FRENTE: motorFrente(VELOCIDADE_MANUAL); break;
    case CMD_RE: motorRe(VELOCIDADE_MANUAL); break;
    case CMD_ESQ: motorGiraEsq(VELOCIDADE_MANUAL); break;
    case CMD_DIR: motorGiraDir(VELOCIDADE_MANUAL); break;
    default: motorParar(); break;
  }
}

// ============================================================
// SETUP
// ============================================================
void setup() {
  WRITE_PERI_REG(RTC_CNTL_BROWN_OUT_REG, 0);
  Serial.begin(115200);
  delay(500);
  initMotors();
  initCamera();
  pinMode(gpLed, OUTPUT);
  ledcSetup(7, 5000, 8);
  ledcAttachPin(gpLed, 7);
  for (int i = 0; i < 3; i++) { ledcWrite(7, 40); delay(100); ledcWrite(7, 0); delay(100); }
  motorParar();
  WiFi.mode(WIFI_AP);
  WiFi.softAP(AP_SSID, AP_SENHA);
  initWebServer();
}

// ============================================================
// LOOP PRINCIPAL
// ============================================================
void loop() {
  server.handleClient();
  yield(); 

  if (modoAtual == MODO_MANUAL) { executarControleManual(); delay(25); return; }
  if (!missaoIniciada) { motorParar(); delay(25); return; }

  int esq = 0, centro = 0, dir = 0, area = 0;
  analisarFrame(esq, centro, dir, area);

  switch (estadoAtual) {
    case AGUARDANDO: motorParar(); break;
    case PROCURANDO:
      motorGiraDir(VELOCIDADE_BUSCA);
      if (area > LIMIAR_PIXELS_MINIMO) {
        estadoAtual = APROXIMANDO; tAproximandoInicio = millis(); tUltimoProgresso = millis(); ultimaAreaBoa = area;
      }
      break;
    case APROXIMANDO:
      if (area < LIMIAR_PIXELS_MINIMO) { estadoAtual = PROCURANDO; break; }
      if (area > LIMIAR_AREA_ESTOURO) { estadoAtual = ESTOURANDO; tEstouroInicio = millis(); break; }
      if (millis() - tAproximandoInicio > TEMPO_MAXIMO_APROXIMANDO_MS) { entrarEmRecuperacao("Tempo esgotado"); break; }
      
      if (area > ultimaAreaBoa + 35) {
        ultimaAreaBoa = area; tUltimoProgresso = millis();
      } else if (millis() - tUltimoProgresso > TEMPO_SEM_PROGRESSO_MS) {
        entrarEmRecuperacao("Obstaculo possivel"); break;
      }

      if (centro >= esq && centro >= dir) motorFrente(VELOCIDADE_APROX);
      else if (esq > dir) motorCurva(VELOCIDADE_APROX - 65, VELOCIDADE_APROX);
      else motorCurva(VELOCIDADE_APROX, VELOCIDADE_APROX - 65);
      break;
    case ESTOURANDO:
      motorFrente(VELOCIDADE_ESTOURO);
      if (millis() - tEstouroInicio > TEMPO_ESTOURO_MS) estadoAtual = PRONTO;
      break;
    case RECUPERANDO: {
      unsigned long dt = millis() - tRecuperacaoInicio;
      if (dt < TEMPO_RECUO_MS) motorRe(VELOCIDADE_RECUO);
      else if (dt < TEMPO_RECUO_MS + TEMPO_GIRO_RECUP_MS) {
        if (recuperacaoGirandoDireita) motorGiraDir(VELOCIDADE_RECUPERACAO); else motorGiraEsq(VELOCIDADE_RECUPERACAO);
      } else {
        motorParar(); estadoAtual = PROCURANDO; tUltimoProgresso = millis(); ultimaAreaBoa = 0;
      }
      break;
    }
    case PRONTO:
      motorParar();
      for (int i = 0; i < 6; i++) { ledcWrite(7, 60); delay(60); ledcWrite(7, 0); delay(60); }
      missaoIniciada = false; estadoAtual = AGUARDANDO; delay(500);
      break;
  }
  delay(35);
}