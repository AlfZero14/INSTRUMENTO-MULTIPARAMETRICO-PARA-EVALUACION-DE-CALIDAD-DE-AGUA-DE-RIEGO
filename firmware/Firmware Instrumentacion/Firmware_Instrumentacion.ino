// Instrumentacion Industrial - UNP. Firmware nominal del prototipo.
// ESP32 DevKitC 32D, dos ADS1115 y OLED I2C.
// Modelos: informe resumido, secciones 9.6-9.13 y 10.
// No utilizar como calibracion experimental. Turbidez y CE:
// se informa tension ADC en V hasta obtener patrones y modelo definitivo.
#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <math.h>
#include <WiFi.h>
#include <ESPAsyncWebServer.h>
#include <LittleFS.h>
#include <time.h>

// ---- Configuración WiFi (hotspot del celular) ----
const char* WIFI_SSID = "TU_RED_WIFI";
const char* WIFI_PASS = "TU_CLAVE_WIFI";

// ---- Configuración de log CSV ----
constexpr uint32_t INTERVALO_LOG_MS = 10000;
constexpr size_t   MAX_LOG_BYTES    = 500*1024;
const char* LOG_PATH   = "/datos_v2.csv";
const char* LOG_HEADER = "uptime_s,epoch_s,temp_c,turb_adc_v,orp_mv,ph,ce_adc_v,adc_temp_v,adc_turb_v,adc_orp_v,adc_ph_v,adc_ce_v,raw_temp_v,raw_turb_v,raw_orp_v,raw_ph_v,raw_ce_v";

// ---- Constantes del circuito nominal (informe, capitulo 9) ----
constexpr int ALTO = 64;  // Cambiar a 32 si la OLED es 128x32.
constexpr float ADC_VDD = 3.3f;
constexpr float ADC_LSB = 0.000125f;  // PGA +/-4.096 V.
constexpr float ADC_CERO = ADC_LSB / 2.0f;
// PT100: 1 mA, AD620 Rg=601 ohm, REF=100 mV.
// CVD: R(T)=100 + 0.39083*T - 0.00005775*T^2.
constexpr float PT_I = 0.001f;
constexpr float PT_R0 = 100.0f;
constexpr float PT_A = 0.0039083f;
constexpr float PT_B = -0.0000005775f;
constexpr float PT_G = 1.0f + 49400.0f / 601.0f;
constexpr float PT_REF = 0.1f;
constexpr float PT_CARGA = 13300.0f / (13300.0f + 330.0f);
constexpr float PT_LIM = 3.31835f;
// pH: Vo = 1.7 + 3.9*E; E=S(T)*(7-pH).
constexpr float PH_OFFSET = 1.7f;
constexpr float PH_G = 3.9f;
constexpr float PH_S25 = 0.05916f;
// ORP: Vo = 1.7 - (30/37.4)*E.
constexpr float ORP_OFFSET = 1.7f;
constexpr float ORP_G = 30.0f / 37.4f;
// Turbidez: Vo=3.7*Vs-6.435 antes del limitador.
// El umbral nominal TL431 es 3.1936 V. No equivale a NTU.
constexpr float TURB_G = 3.7f;
constexpr float TURB_OFFSET = 6.435f;
constexpr float TURB_LIM = 3.1936f;
constexpr float TURB_VMIN = 0.1f;
// CE: TDS Meter V1.0 sin funcion de transferencia validada.
// No se aplica el polinomio SEN0244 ni se inventa una calibracion.

constexpr uint8_t DIR_PT100 = 0x48;
static_assert(DIR_PT100==0x48 || DIR_PT100==0x49, "Revisar DIR_PT100");
constexpr uint8_t U6=DIR_PT100, U8=(U6==0x48 ? 0x49 : 0x48);
constexpr uint8_t botones[]={32,33,27};
enum {TEMP_AGUA, TURB, REDOX, ACIDEZ, COND, TOTAL};
const uint8_t chip[]={U6,U6,U6,U8,U8};
const uint8_t canal[]={2,1,0,1,0};
const char* nombre[]={"Temperatura","Turbidez (ADC)","ORP","pH","Conductividad (ADC)"};
const char* corto[]={"Temp","Turb","ORP","pH","CE"};
const char* unidad[]={"C","V","mV","","V"};
const uint8_t decimales[]={1,3,0,2,3};
float volt[TOTAL]={NAN,NAN,NAN,NAN,NAN};
float bruto[TOTAL]={NAN,NAN,NAN,NAN,NAN};
float valor[TOTAL]={NAN,NAN,NAN,NAN,NAN};
Adafruit_SSD1306 lcd(128,ALTO,&Wire,-1);
uint8_t oled=0, seleccion=0;
bool resumen=false, actualizar=true;

size_t   logSize = 0;
uint32_t logLines = 0;
bool     logListo = false;
uint32_t ultimoLog = 0;

AsyncWebServer server(80);
AsyncWebSocket ws("/ws");

bool responde(uint8_t dir){
  Wire.beginTransmission(dir);
  return Wire.endTransmission()==0;
}

bool registro(uint8_t dir,uint8_t reg,uint16_t &dato){
  Wire.beginTransmission(dir);
  Wire.write(reg);
  if(Wire.endTransmission()!=0) return false;
  if(Wire.requestFrom(dir,(uint8_t)2)!=2) return false;
  dato=uint16_t(Wire.read())<<8;
  dato|=Wire.read();
  return true;
}

float leerADC(uint8_t i){
  uint8_t dir=chip[i];
  uint16_t cfg=0xC3E3u | (uint16_t(canal[i])<<12);
  Wire.beginTransmission(dir);
  Wire.write((uint8_t)1);
  Wire.write((uint8_t)(cfg>>8));
  Wire.write((uint8_t)cfg);
  if(Wire.endTransmission()!=0) return NAN;
  uint32_t inicio=millis();
  delay(2);
  do {
    uint16_t estado,dato;
    if(!registro(dir,1,estado)) return NAN;
    if((estado&0x7FFF)!=(cfg&0x7FFF)) return NAN;
    if(estado&0x8000){
      if(!registro(dir,0,dato)) return NAN;
      return int16_t(dato)*ADC_LSB;
    }
    delay(1);
  } while(millis()-inicio<25);
  return NAN;
}

// Rango util single-ended. El PGA no permite exceder VDD.
// Un voltaje cercano al riel se considera saturado, no extrapolable.
bool util(float v){
  return isfinite(v) && v >= -ADC_CERO && v < ADC_VDD - 0.001f;
}

// Inversion estable de Callendar-Van Dusen, rama T >= 0.
float convertirPT(float v){
  if(!util(v) || v >= PT_LIM) return NAN;
  const float va = v / PT_CARGA;
  const float r = (PT_REF + (va - PT_REF)/PT_G) / PT_I;
  const float c = r/PT_R0 - 1.0f;
  const float disc = PT_A*PT_A + 4.0f*PT_B*c;
  if(disc < 0.0f) return NAN;
  const float t = 2.0f*c / (PT_A + sqrtf(disc));
  // Solo se admite la tolerancia de cuantizacion en los extremos.
  if(t < -0.01f || t > 100.01f) return NAN;
  return constrain(t, 0.0f, 100.0f);
}

float convertirPH(float v, float t){
  if(!util(v) || !isfinite(t)) return NAN;
  const float slope = PH_G * PH_S25 * (t+273.15f)/298.15f;
  const float ph = 7.0f - (v-PH_OFFSET)/slope;
  const float tol = ADC_LSB / slope;
  return (ph >= -tol && ph <= 14.0f+tol)
         ? constrain(ph,0.0f,14.0f) : NAN;
}

float convertirORP(float v){
  if(!util(v)) return NAN;
  const float mv = 1000.0f*(ORP_OFFSET-v)/ORP_G;
  const float tol = 1000.0f*ADC_LSB/ORP_G;
  return (mv >= -2000.0f-tol && mv <= 2000.0f+tol)
         ? constrain(mv,-2000.0f,2000.0f) : NAN;
}

// Reconstruccion de la salida del sensor optico, solo orientativa.
// Se omite si la etapa esta cerca del umbral o fuera de ventana.
float estimarSensorTurb(float v){
  if(!util(v) || v < TURB_VMIN || v >= TURB_LIM-0.02f) return NAN;
  return (v+TURB_OFFSET)/TURB_G;
}

void convertir(){
  for(int i=0;i<TOTAL;i++) valor[i]=NAN;
  valor[TEMP_AGUA] = convertirPT(volt[TEMP_AGUA]);
  valor[REDOX] = convertirORP(volt[REDOX]);
  // Sin temperatura valida no se informa pH compensado.
  valor[ACIDEZ] = convertirPH(volt[ACIDEZ], valor[TEMP_AGUA]);
  // No se inventan porcentajes, NTU ni mS/cm.
  if(util(volt[TURB])) valor[TURB]=volt[TURB];
  if(util(volt[COND])) valor[COND]=volt[COND];
}

const char* estadoCanal(int i){
  if(!isfinite(volt[i])) return "Error ADS / I2C";
  if(!util(volt[i])) return "Limite de entrada";
  if(i==TURB){
    if(!isfinite(estimarSensorTurb(volt[i]))) return "Fuera zona lineal";
    return "V ADC; NTU pend.";
  }
  if(i==COND) return "V ADC; CE pend.";
  if(i==ACIDEZ && !isfinite(valor[TEMP_AGUA])) return "Sin temperatura";
  if(!isfinite(valor[i])) return "Fuera de rango";
  return "Modelo nominal";
}

void pulsadores(){
  static bool previa[3]={},estable[3]={};
  static uint32_t cambio[3]={};
  uint32_t ahora=millis();
  for(int k=0;k<3;k++){
    bool baja=digitalRead(botones[k])==LOW;
    if(baja!=previa[k]){previa[k]=baja; cambio[k]=ahora;}
    if(baja!=estable[k] && ahora-cambio[k]>=30){
      estable[k]=baja;
      if(!baja) continue;
      if(k==1) resumen=!resumen;
      else {
        seleccion=(seleccion+(k==0 ? TOTAL-1 : 1))%TOTAL;
        resumen=false;
      }
      actualizar=true;
    }
  }
}

void dibujar(){
  if(!oled) return;
  lcd.clearDisplay();
  lcd.setTextColor(SSD1306_WHITE);
  lcd.setTextWrap(false);
  lcd.setTextSize(1);
  char s[40];
  int desde=resumen ? ((ALTO==32 && (millis()/3000)%2)?3:0) : seleccion;
  int hasta=resumen ? ((ALTO==32 && desde==0)?3:TOTAL) : seleccion+1;
  if(resumen){
    lcd.setCursor(0,0);
    lcd.print(ALTO==64?"CALIDAD DEL AGUA":(desde?"RESUMEN 2/2":"RESUMEN 1/2"));
  }
  for(int i=desde;i<hasta;i++){
    const char* u=unidad[i];
    if(isfinite(valor[i])) snprintf(s,sizeof(s),"%.*f %s",decimales[i],valor[i],u);
    else snprintf(s,sizeof(s),"--");
    if(resumen){
      lcd.setCursor(0,(ALTO==64?13:8)+(i-desde)*(ALTO==64?10:8));
      lcd.print(i==seleccion?">":" ");
      lcd.print(corto[i]);
      lcd.setCursor(42,lcd.getCursorY());
      lcd.print(s);
      
    }else{
      lcd.setCursor(0,0); lcd.print(nombre[i]);
      lcd.setTextSize(ALTO==64 && strlen(s)<=10 ? 2:1);
      lcd.setCursor(0,ALTO==64?15:8); lcd.print(s);
      lcd.setTextSize(1);
      lcd.setCursor(0,ALTO==64?38:16);
      if(isfinite(volt[i])) snprintf(s,sizeof(s),"0x%02X A%d  %.4f V",chip[i],canal[i],volt[i]);
      else snprintf(s,sizeof(s),"0x%02X A%d  --",chip[i],canal[i]);
      lcd.print(s);
      lcd.setCursor(0,ALTO==64?53:24); lcd.print(estadoCanal(i));
    }
  }
  lcd.display();
}

void initLog() {
  if (!LittleFS.begin(false)) {
    Serial.println("LittleFS: no se pudo montar");
    logListo = false;
    return;
  }
  logListo = true;
  if (!LittleFS.exists(LOG_PATH)) {
    File f = LittleFS.open(LOG_PATH, "w");
    if (f) { f.println(LOG_HEADER); f.close(); Serial.println("CSV creado con cabecera"); }
  }
  File f = LittleFS.open(LOG_PATH, "r");
  logSize = 0; logLines = 0;
  if (f) {
    logSize = f.size();
    while (f.available()) if (f.read() == '\n') logLines++;
    f.close();
  }
  Serial.printf("LittleFS OK. Log: %u bytes, %u filas\n", (unsigned)logSize, (unsigned)logLines);
}

void escribirCSV() {
  if (!logListo || logSize >= MAX_LOG_BYTES) return;

  File f = LittleFS.open(LOG_PATH, "a");
  if (!f) return;

  String fila; fila.reserve(220);
  fila += String(millis() / 1000); fila += ",";
  time_t now = time(nullptr);
  if (now > 1000000000) fila += String((unsigned long)now);
  fila += ",";

  auto addv = [&](float v, int dec) {
    if (isfinite(v)) { char b[16]; snprintf(b, sizeof(b), "%.*f", dec, v); fila += b; }
    fila += ",";
  };
  addv(valor[TEMP_AGUA], 2);
  addv(valor[TURB], 3);
  addv(valor[REDOX], 1);
  addv(valor[ACIDEZ], 2);
  addv(valor[COND], 3);
  for(int j=0;j<TOTAL;j++) addv(volt[j], 5);
  for(int j=0;j<TOTAL;j++) addv(bruto[j], 5);

  if (fila.endsWith(",")) fila.remove(fila.length() - 1);
  fila += "\n";
  f.print(fila);
  logSize = f.size(); logLines++; f.close();
}

bool conectarWiFi(){
  Serial.printf("Conectando a %s", WIFI_SSID);
  WiFi.mode(WIFI_STA);
  WiFi.begin(WIFI_SSID, WIFI_PASS);
  uint32_t t0 = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - t0 < 15000) { delay(300); Serial.print("."); }
  if (WiFi.status() == WL_CONNECTED) {
    Serial.println(); Serial.print("WiFi OK. IP: "); Serial.println(WiFi.localIP()); return true;
  }
  Serial.println("\nWiFi FALLO (timeout). Modo local sin web."); return false;
}

void agregarNumeroJSON(String &s, float v, int dec) {
  if (!isfinite(v)) s += "null"; else s += String(v, dec);
}

String armarJSON() {
  String json; json.reserve(240);
  json += "{\"temp\":";  agregarNumeroJSON(json, valor[TEMP_AGUA], 1);
  json += ",\"turb\":";  agregarNumeroJSON(json, valor[TURB], 3);
  json += ",\"orp\":";   agregarNumeroJSON(json, valor[REDOX], 0);
  json += ",\"ph\":";    agregarNumeroJSON(json, valor[ACIDEZ], 2);
  json += ",\"ce\":";    agregarNumeroJSON(json, valor[COND], 3);
  json += ",\"ms\":";    json += millis();
  json += ",\"logKB\":"; json += String(logSize / 1024.0, 1);
  json += ",\"logLines\":"; json += logLines;
  json += "}";
  return json;
}

void enviarWebSocket() { if (ws.count() == 0) return; ws.textAll(armarJSON()); }

void onWsEvent(AsyncWebSocket *server, AsyncWebSocketClient *client,
               AwsEventType type, void *arg, uint8_t *data, size_t len) {
  if (type == WS_EVT_CONNECT) {
    Serial.printf("WS cliente #%u conectado desde %s\n", client->id(), client->remoteIP().toString().c_str());
    client->text(armarJSON());
  } else if (type == WS_EVT_DISCONNECT) {
    Serial.printf("WS cliente #%u desconectado\n", client->id());
  } else if (type == WS_EVT_ERROR) {
    Serial.printf("WS error en cliente #%u: %u\n", client->id(), *((uint16_t*)arg));
  }
}

// ---- Página HTML con encabezado UNP + gráficas + log ----
const char PAGINA_HTML[] PROGMEM = R"HTML(
<!doctype html>
<html lang="es">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>Monitoreo de calidad de agua - UNP</title>
<style>
  :root { --bg:#f2f4f7; --card:#fff; --txt:#1e293b; --muted:#64748b; --line:#0ea5e9; }
  * { box-sizing: border-box; }
  body { font-family: system-ui, -apple-system, sans-serif; margin:0; padding:14px; background:var(--bg); color:var(--txt); }
  .encabezado {
    display:flex; justify-content:space-between; align-items:flex-start;
    flex-wrap:wrap; gap:8px; margin-bottom:10px;
    padding-bottom:10px; border-bottom:2px solid #cbd5e1;
  }
  .curso { font-size:12px; font-weight:700; text-transform:uppercase; letter-spacing:.05em; color:var(--line); }
  h1 { font-size:20px; margin:2px 0 0; }
  .universidad {
    font-size:13px; font-weight:600; color:var(--muted);
    background:var(--card); padding:6px 10px; border-radius:8px;
    box-shadow:0 1px 2px rgba(0,0,0,.06);
  }
  .barra { display:flex; justify-content:space-between; align-items:center; gap:8px; margin-bottom:12px; }
  .estado { padding:4px 10px; border-radius:12px; font-size:12px; font-weight:600; background:#e2e8f0; color:#475569; }
  .estado.ok { background:#dcfce7; color:#166534; }
  .estado.mal { background:#fee2e2; color:#991b1b; }
  .botones { display:flex; gap:6px; overflow-x:auto; padding-bottom:4px; margin-bottom:12px; }
  .botones button { flex:0 0 auto; padding:8px 14px; border:1px solid #cbd5e1; background:#fff; border-radius:20px; font-size:13px; font-weight:600; color:#334155; cursor:pointer; }
  .botones button.activo { background:var(--line); border-color:var(--line); color:#fff; }
  .tarjeta { background:var(--card); border-radius:14px; padding:14px; box-shadow:0 1px 4px rgba(0,0,0,.08); margin-bottom:12px; }
  .valor-grande { font-size:38px; font-weight:800; line-height:1.1; font-variant-numeric:tabular-nums; }
  .unidad-grande { font-size:16px; font-weight:600; color:var(--muted); margin-left:4px; }
  .subtitulo { font-size:13px; color:var(--muted); margin-top:2px; }
  .stats { display:flex; gap:14px; margin-top:8px; font-size:12px; color:var(--muted); }
  .stats b { color:var(--txt); font-variant-numeric:tabular-nums; }
  canvas { width:100%; height:210px; display:block; }
  .grid-mini { display:grid; grid-template-columns:1fr 1fr; gap:8px; margin-bottom:12px; }
  .mini { background:var(--card); border-radius:12px; padding:10px 12px; box-shadow:0 1px 3px rgba(0,0,0,.06); }
  .mini .n { font-size:11px; color:var(--muted); text-transform:uppercase; letter-spacing:.03em; }
  .mini .v { font-size:18px; font-weight:700; font-variant-numeric:tabular-nums; margin-top:2px; }
  .btn, .btn-sec { display:inline-block; padding:8px 14px; border-radius:8px; font-size:13px; font-weight:600; text-decoration:none; cursor:pointer; border:none; line-height:1; }
  .btn { background:var(--line); color:#fff; }
  .btn-sec { background:#e2e8f0; color:#334155; }
  .pie { font-size:12px; color:var(--muted); text-align:center; margin-top:8px; }
</style>
</head>
<body>

  <header class="encabezado">
    <div class="titulo-bloque">
      <div class="curso">Instrumentación Industrial</div>
      <h1>Monitoreo de calidad de agua</h1>
    </div>
    <div class="universidad">Universidad Nacional de Piura</div>
  </header>

  <div class="barra">
    <span id="estado" class="estado">Conectando...</span>
    <span id="hora" style="font-size:12px;color:#64748b">--:--:--</span>
  </div>

  <div class="botones" id="botones">
    <button data-k="temp" class="activo">Temperatura</button>
    <button data-k="turb">Turbidez</button>
    <button data-k="orp">ORP</button>
    <button data-k="ph">pH</button>
    <button data-k="ce">Conductividad</button>
  </div>

  <div class="tarjeta">
    <div><span class="valor-grande" id="vGrande">--</span><span class="unidad-grande" id="uGrande"></span></div>
    <div class="subtitulo" id="subGrande">Esperando datos...</div>
    <div class="stats">
      <span>Mín <b id="sMin">--</b></span>
      <span>Máx <b id="sMax">--</b></span>
      <span>Prom <b id="sAvg">--</b></span>
    </div>
  </div>

  <div class="tarjeta"><canvas id="grafica"></canvas></div>

  <div class="grid-mini" id="mini"></div>

  <div class="tarjeta">
    <div style="display:flex;justify-content:space-between;align-items:center;gap:10px">
      <div style="flex:1;min-width:0">
        <div style="font-weight:700;font-size:14px">Registro CSV</div>
        <div id="logInfo" style="font-size:12px;color:#64748b;margin-top:2px">--</div>
      </div>
      <div style="display:flex;gap:6px;flex-shrink:0">
        <a href="/download" class="btn">Descargar</a>
        <button onclick="limpiarLog()" class="btn-sec">Limpiar</button>
      </div>
    </div>
  </div>

  <div class="pie">Buffer local: <span id="nPuntos">0</span> muestras (~60 s) · Paquetes: <span id="paquetes">0</span></div>

<script>
const MAX_PUNTOS = 120;
const DEF = {
  temp: { nombre:'Temperatura', unidad:'°C', dec:1, color:'#ef4444' },
  turb: { nombre:'Turbidez (voltaje ADC; NTU pendiente)', unidad:'V', dec:3, color:'#f59e0b' },
  orp:  { nombre:'ORP', unidad:'mV', dec:0, color:'#8b5cf6' },
  ph:   { nombre:'pH', unidad:'', dec:2, color:'#10b981' },
  ce:   { nombre:'Conductividad (voltaje ADC; calibración pendiente)', unidad:'V', dec:3, color:'#3b82f6' }
};
const HIST = { temp:[], turb:[], orp:[], ph:[], ce:[] };
let seleccion = 'temp';
let paquetes = 0;
const elEstado = document.getElementById('estado');
const elHora = document.getElementById('hora');
const canvas = document.getElementById('grafica');
const ctx = canvas.getContext('2d');
const mini = document.getElementById('mini');

Object.keys(DEF).forEach(k => {
  const d = document.createElement('div');
  d.className = 'mini';
  d.innerHTML = `<div class="n">${DEF[k].nombre}</div><div class="v" id="mini_${k}">--</div>`;
  mini.appendChild(d);
});

document.getElementById('botones').addEventListener('click', e => {
  if (e.target.tagName !== 'BUTTON') return;
  seleccion = e.target.dataset.k;
  document.querySelectorAll('#botones button').forEach(b => b.classList.toggle('activo', b === e.target));
  actualizarCabecera(); dibujar();
});

function fmt(v, dec, u) {
  if (v === null || v === undefined || !isFinite(v)) return '--';
  return Number(v).toFixed(dec) + (u ? ' ' + u : '');
}

function actualizarCabecera() {
  const d = DEF[seleccion]; const arr = HIST[seleccion];
  const validos = arr.filter(x => x !== null && isFinite(x));
  const ultimo = arr.length ? arr[arr.length - 1] : null;
  document.getElementById('vGrande').textContent = ultimo === null ? '--' : Number(ultimo).toFixed(d.dec);
  document.getElementById('uGrande').textContent = d.unidad;
  document.getElementById('subGrande').textContent = d.nombre;
  if (validos.length) {
    const min = Math.min(...validos), max = Math.max(...validos);
    const avg = validos.reduce((a,b)=>a+b,0) / validos.length;
    document.getElementById('sMin').textContent = min.toFixed(d.dec) + ' ' + d.unidad;
    document.getElementById('sMax').textContent = max.toFixed(d.dec) + ' ' + d.unidad;
    document.getElementById('sAvg').textContent = avg.toFixed(d.dec) + ' ' + d.unidad;
  } else {
    document.getElementById('sMin').textContent = '--';
    document.getElementById('sMax').textContent = '--';
    document.getElementById('sAvg').textContent = '--';
  }
}

function ajustarCanvas() {
  const dpr = window.devicePixelRatio || 1;
  const rect = canvas.getBoundingClientRect();
  canvas.width = Math.round(rect.width * dpr);
  canvas.height = Math.round(rect.height * dpr);
  ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
}

function dibujar() {
  const d = DEF[seleccion]; const arr = HIST[seleccion];
  const W = canvas.width / (window.devicePixelRatio || 1);
  const H = canvas.height / (window.devicePixelRatio || 1);
  ctx.clearRect(0, 0, W, H);
  ctx.fillStyle = '#f8fafc'; ctx.fillRect(0, 0, W, H);
  ctx.strokeStyle = '#e2e8f0'; ctx.lineWidth = 1;
  for (let i = 1; i <= 4; i++) {
    const y = (H / 5) * i;
    ctx.beginPath(); ctx.moveTo(0, y); ctx.lineTo(W, y); ctx.stroke();
  }
  const validos = arr.filter(x => x !== null && isFinite(x));
  if (validos.length < 2) {
    ctx.fillStyle = '#94a3b8'; ctx.font = '13px system-ui, sans-serif'; ctx.textAlign = 'center';
    ctx.fillText('Acumulando muestras...', W/2, H/2); return;
  }
  let min = Math.min(...validos), max = Math.max(...validos);
  if (min === max) { min -= 1; max += 1; }
  const pad = (max - min) * 0.1; min -= pad; max += pad;
  const margen = { l: 44, r: 10, t: 10, b: 22 };
  const cw = W - margen.l - margen.r; const ch = H - margen.t - margen.b;
  ctx.fillStyle = '#64748b'; ctx.font = '10px system-ui, sans-serif'; ctx.textAlign = 'right'; ctx.textBaseline = 'middle';
  for (let i = 0; i <= 4; i++) {
    const val = max - (max - min) * (i / 4);
    const y = margen.t + (ch * i) / 4;
    ctx.fillText(val.toFixed(d.dec), margen.l - 6, y);
  }
  ctx.strokeStyle = d.color; ctx.lineWidth = 2; ctx.lineJoin = 'round'; ctx.lineCap = 'round';
  ctx.beginPath(); let iniciado = false; const n = arr.length;
  for (let i = 0; i < n; i++) {
    const v = arr[i];
    if (v === null || !isFinite(v)) { iniciado = false; continue; }
    const x = margen.l + (n <= 1 ? 0 : (i / (MAX_PUNTOS - 1)) * cw);
    const y = margen.t + ch - ((v - min) / (max - min)) * ch;
    if (!iniciado) { ctx.moveTo(x, y); iniciado = true; } else ctx.lineTo(x, y);
  }
  ctx.stroke();
  const ult = arr[n-1];
  const xU = margen.l + ((n - 1) / (MAX_PUNTOS - 1)) * cw;
  const yU = margen.t + ch - ((ult - min) / (max - min)) * ch;
  if (ult !== null && isFinite(ult)) {
    ctx.fillStyle = d.color; ctx.beginPath(); ctx.arc(xU, yU, 4, 0, Math.PI * 2); ctx.fill();
  }
  ctx.fillStyle = '#94a3b8'; ctx.textAlign = 'left'; ctx.textBaseline = 'top';
  ctx.fillText('~60 s atrás', margen.l, H - 14);
  ctx.textAlign = 'right'; ctx.fillText('ahora', W - margen.r, H - 14);
}

async function limpiarLog() {
  if (!confirm('¿Borrar todos los registros del CSV?')) return;
  try {
    const r = await fetch('/clearlog', {method:'POST'});
    if (r.ok) alert('Registro borrado'); else alert('Error al borrar');
  } catch(e) { alert('Error de red'); }
}

function conectar() {
  const proto = location.protocol === 'https:' ? 'wss://' : 'ws://';
  const ws = new WebSocket(proto + location.host + '/ws');
  ws.onopen = () => { elEstado.textContent = 'En vivo'; elEstado.className = 'estado ok'; };
  ws.onclose = () => { elEstado.textContent = 'Desconectado. Reintentando...'; elEstado.className = 'estado mal'; setTimeout(conectar, 2000); };
  ws.onerror = () => { elEstado.textContent = 'Error WebSocket'; elEstado.className = 'estado mal'; };
  ws.onmessage = (ev) => {
    try {
      const d = JSON.parse(ev.data);
      Object.keys(DEF).forEach(k => {
        const v = (d[k] === null || d[k] === undefined) ? null : Number(d[k]);
        HIST[k].push(v);
        if (HIST[k].length > MAX_PUNTOS) HIST[k].shift();
        document.getElementById('mini_' + k).textContent = fmt(v, DEF[k].dec, DEF[k].unidad);
      });
      paquetes++;
      document.getElementById('paquetes').textContent = paquetes;
      document.getElementById('nPuntos').textContent = HIST[seleccion].length;
      elHora.textContent = new Date().toLocaleTimeString();
      document.getElementById('logInfo').textContent = (d.logKB||0).toFixed(1) + ' KB · ' + (d.logLines||0) + ' filas';
      actualizarCabecera(); dibujar();
    } catch (e) { console.error(e); }
  };
}

window.addEventListener('resize', () => { ajustarCanvas(); dibujar(); });
ajustarCanvas(); actualizarCabecera(); conectar();
</script>
</body>
</html>
)HTML";

void setup(){
  Serial.begin(115200);
  for(auto pin:botones) pinMode(pin,INPUT_PULLUP);
  Wire.begin(21,22,100000);
  Wire.setTimeOut(30);
  delay(600);
  Serial.println("Direcciones I2C detectadas:");
  for(uint8_t d=8;d<120;d++) if(responde(d)) Serial.printf("0x%02X\n",d);
  Serial.printf("PT100 en 0x%02X A2. Segundo ADS en 0x%02X\n",U6,U8);
  if(!responde(U6)) Serial.println("Falta el ADS del PT100");
  if(!responde(U8)) Serial.println("Falta el ADS de pH y CE");

  Serial.println("Modelos nominales del informe; no calibrados.");
  Serial.printf("PT100: G=%.5f, carga=%.5f\n", PT_G, PT_CARGA);
  Serial.println("Turbidez y CE: voltajes ADC hasta calibracion.");
  
  initLog();

  if (conectarWiFi()) {
    configTime(0, 0, "pool.ntp.org", "time.google.com");
    ws.onEvent(onWsEvent);
    server.addHandler(&ws);
    server.on("/", HTTP_GET, [](AsyncWebServerRequest *req){ req->send_P(200, "text/html", PAGINA_HTML); });
    server.on("/status", HTTP_GET, [](AsyncWebServerRequest *req){ req->send(200, "application/json", armarJSON()); });
    server.on("/download", HTTP_GET, [](AsyncWebServerRequest *req){
      if (!LittleFS.exists(LOG_PATH)) { req->send(404, "text/plain", "Sin registro"); return; }
      AsyncWebServerResponse *res = req->beginResponse(LittleFS, LOG_PATH, "text/csv");
      res->addHeader("Content-Disposition", "attachment; filename=\"datos_agua.csv\"");
      req->send(res);
    });
    server.on("/clearlog", HTTP_POST, [](AsyncWebServerRequest *req){
      LittleFS.remove(LOG_PATH);
      File f = LittleFS.open(LOG_PATH, "w");
      if (f) {
        f.println(LOG_HEADER); f.close();
        File r = LittleFS.open(LOG_PATH, "r");
        logSize = r ? r.size() : strlen(LOG_HEADER) + 1;
        if (r) r.close();
        logLines = 1;
        req->send(200, "text/plain", "OK");
      } else req->send(500, "text/plain", "ERROR");
    });
    server.begin();
    Serial.println("Servidor web + WebSocket + graficas + log CSV iniciados en puerto 80");
  }
}

void revisarOLED(){
  static uint32_t intento=0; static bool primero=true;
  if(!primero && millis()-intento<1500) return;
  primero=false; intento=millis();
  if(oled && responde(oled)) return;
  oled=responde(0x3C)?0x3C:(responde(0x3D)?0x3D:0);
  if(oled && lcd.begin(SSD1306_SWITCHCAPVCC,oled,false,false)){
    Serial.printf("OLED en 0x%02X\n",oled); actualizar=true;
  } else { oled=0; Serial.println("OLED ausente. Reintentando..."); }
}

void loop(){
  revisarOLED();
  static uint32_t pantalla=0, reporte=0, ultimoWS=0;
  static uint8_t i=0;

  pulsadores();
  uint8_t ch = i;
  float x = leerADC(ch);
  volt[ch] = (util(x) && util(volt[ch])) ? 0.75f*volt[ch] + 0.25f*x : x;
  bruto[ch] = x;
  i = (ch + 1) % TOTAL;
  pulsadores();

  if(i==0 || actualizar) convertir();

  if(millis()-ultimoWS >= 500){
    ultimoWS = millis();
    enviarWebSocket();
    ws.cleanupClients();
  }

  if(millis() - ultimoLog >= INTERVALO_LOG_MS){
    ultimoLog = millis();
    escribirCSV();
  }

  if(actualizar || millis()-pantalla>=350){
    dibujar(); pantalla=millis(); actualizar=false;
  }

  if(i==0 && millis()-reporte>=1000){
    reporte=millis();
    for(int j=0;j<TOTAL;j++){
      Serial.printf("%s 0x%02X AIN%d %.4f V -> %.3f %s [%s]\n",
        corto[j],chip[j],canal[j],volt[j],valor[j],
        unidad[j],estadoCanal(j));
    }
    Serial.printf("Turbidez: Vs estimada (V) = %.4f\n",
                  estimarSensorTurb(volt[TURB]));
    Serial.println();
  }
  delay(2);
}
