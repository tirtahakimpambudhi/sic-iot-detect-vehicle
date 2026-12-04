
/* Parkir Liar - ESP32-CAM AI Thinker + OV5640 + Edge Impulse + Web Monitor
 * Dasar: contoh resmi Edge Impulse esp32_camera
 * Versi: FPS ditingkatkan (2 framebuffer, klasifikasi berkala, refresh browser cepat)
 */

/* Includes ---------------------------------------------------------------- */
#include <project_inferencing.h>
#include "edge-impulse-sdk/dsp/image/image.hpp"
#include "esp_camera.h"
#include <WiFi.h>
#include <WebServer.h>
#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <PubSubClient.h>

/* ===== PENGATURAN ANDA ===== */
const char* WIFI_SSID = "fatur";
const char* WIFI_PASS = "123454321";

/* ===== MQTT ===== */
const char* MQTT_HOST = "public.runmqtt.com";   // GANTI: IP laptop/server broker (lihat catatan)
const uint16_t MQTT_PORT = 1883;
const char* MQTT_USER = "ajbkvbp/device";
const char* MQTT_PASS = "kDrjvEmhsEyKvvJs";
const char* MQTT_CLIENT_ID = "esp32cam-parkir";
const char* TOPIK_HASIL  = "parkir/hasil";    // dikirim tiap klasifikasi
const char* TOPIK_ALARM  = "parkir/alarm";    // dikirim saat alarm berubah (retained)
const char* TOPIK_FOTO   = "parkir/foto";     // JPEG biner saat mobil/motor terdeteksi
const unsigned long INTERVAL_FOTO = 5000;     // jeda minimal antar foto (ms)
unsigned long terakhirFoto = 0;
/* ===== OLED 128x64 ===== */
#define OLED_SDA 14
#define OLED_SCL 15
#define OLED_ADDR 0x3C
Adafruit_SSD1306 oled(128, 64, &Wire, -1);
bool oledOk = false;

WiFiClient wifiClient;
PubSubClient mqtt(wifiClient);
unsigned long terakhirMqttCoba = 0;

const float         BATAS_SKOR         = 0.80;   // skor minimal dianggap kendaraan
const unsigned long BATAS_WAKTU        = 5000;  // 20 detik untuk testing (ganti 60000 untuk pemakaian nyata)
const unsigned long TOLERANSI_HILANG   = 5000;   // hilang sesaat dimaafkan 5 detik
const unsigned long INTERVAL_INFERENSI = 700;    // klasifikasi tiap 0,7 detik (naikkan = tampilan lebih mulus)
#define BUZZER_PIN 13                            // buzzer opsional (hindari GPIO 12 & 2)

// Kalau gambar terbalik di browser, ubah nilai ini
#define FLIP_VERTICAL     1
#define MIRROR_HORIZONTAL 0

/* ===== Kamera AI Thinker ===== */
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
#define FLASH_GPIO_NUM     4

/* Constant defines -------------------------------------------------------- */
#define EI_CAMERA_RAW_FRAME_BUFFER_COLS   320
#define EI_CAMERA_RAW_FRAME_BUFFER_ROWS   240
#define EI_CAMERA_FRAME_BYTE_SIZE         3
#define JPG_BUF_SIZE                      60000

/* Private variables ------------------------------------------------------- */
static bool debug_nn = false;
static bool is_initialised = false;
static uint8_t *snapshot_buf = nullptr;   // RGB888 untuk klasifikasi
static uint8_t *jpg_buf = nullptr;        // JPEG terakhir untuk ditampilkan di browser
static size_t   jpg_len = 0;
static unsigned long terakhirInferensi = 0;

WebServer server(80);

// Hasil terakhir
static float lastScores[EI_CLASSIFIER_LABEL_COUNT];
static String lastLabel = "-";
static float lastScore = 0;
static int lastDsp = 0, lastCls = 0;

// State parkir liar
bool kendaraanAda = false;
bool alarmAktif = false;
unsigned long mulaiTerdeteksi = 0;
unsigned long terakhirTerlihat = 0;

static camera_config_t camera_config = {
    .pin_pwdn = PWDN_GPIO_NUM,
    .pin_reset = RESET_GPIO_NUM,
    .pin_xclk = XCLK_GPIO_NUM,
#if ESP_ARDUINO_VERSION_MAJOR >= 3
    .pin_sccb_sda = SIOD_GPIO_NUM,
    .pin_sccb_scl = SIOC_GPIO_NUM,
#else
    .pin_sscb_sda = SIOD_GPIO_NUM,
    .pin_sscb_scl = SIOC_GPIO_NUM,
#endif
    .pin_d7 = Y9_GPIO_NUM,
    .pin_d6 = Y8_GPIO_NUM,
    .pin_d5 = Y7_GPIO_NUM,
    .pin_d4 = Y6_GPIO_NUM,
    .pin_d3 = Y5_GPIO_NUM,
    .pin_d2 = Y4_GPIO_NUM,
    .pin_d1 = Y3_GPIO_NUM,
    .pin_d0 = Y2_GPIO_NUM,
    .pin_vsync = VSYNC_GPIO_NUM,
    .pin_href = HREF_GPIO_NUM,
    .pin_pclk = PCLK_GPIO_NUM,

    .xclk_freq_hz = 10000000,        // 10 MHz agar tidak muncul garis hijau
    .ledc_timer = LEDC_TIMER_0,
    .ledc_channel = LEDC_CHANNEL_0,

    .pixel_format = PIXFORMAT_JPEG,
    .frame_size = FRAMESIZE_QVGA,
    .jpeg_quality = 12,
    .fb_count = 2,                               // 2 framebuffer (kalau error, kembalikan ke 1)
    .fb_location = CAMERA_FB_IN_PSRAM,
    .grab_mode = CAMERA_GRAB_LATEST,             // kalau error, kembalikan ke CAMERA_GRAB_WHEN_EMPTY
};

/* ===== Halaman web ===== */
const char INDEX_HTML[] PROGMEM = R"rawliteral(
<!DOCTYPE html><html><head>
<meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>Deteksi Parkir Liar</title>
<style>
body{font-family:Arial,sans-serif;background:#111;color:#eee;margin:0;padding:12px;text-align:center}
img{width:100%;max-width:480px;border-radius:8px;background:#000}
#banner{margin:10px auto;max-width:480px;padding:12px;border-radius:8px;font-size:18px;font-weight:bold;background:#2a2a2a}
.ok{background:#1b5e20!important}.warn{background:#e65100!important}.alarm{background:#b71c1c!important}
.row{max-width:480px;margin:6px auto;text-align:left}
.bar{background:#333;border-radius:4px;height:16px;overflow:hidden}
.fill{background:#2196f3;height:100%;width:0%}
small{color:#999}
</style></head><body>
<h2>Deteksi Parkir Liar</h2>
<img id="cam" src="/jpg">
<div id="banner">Memuat...</div>
<div id="scores"></div>
<small id="info"></small>
<script>
const cam=document.getElementById('cam');
function refreshImg(){cam.src='/jpg?t='+Date.now();}
cam.onload=()=>setTimeout(refreshImg,50);
cam.onerror=()=>setTimeout(refreshImg,1000);
async function poll(){
  try{
    const r=await fetch('/status');const d=await r.json();
    const b=document.getElementById('banner');
    if(d.alarm){b.className='alarm';b.textContent='PARKIR LIAR! ('+d.durasi+' dtk)';}
    else if(d.kendaraan){b.className='warn';b.textContent='Kendaraan terdeteksi: '+d.durasi+' / '+d.batas+' dtk';}
    else{b.className='ok';b.textContent='Area aman ('+d.label+')';}
    let h='';
    for(const k in d.scores){const p=Math.round(d.scores[k]*100);
      h+='<div class="row">'+k+': '+p+'%<div class="bar"><div class="fill" style="width:'+p+'%"></div></div></div>';}
    document.getElementById('scores').innerHTML=h;
    document.getElementById('info').textContent='DSP '+d.dsp+' ms | Klasifikasi '+d.cls+' ms | Ambang '+d.ambang;
  }catch(e){}
  setTimeout(poll,1000);
}
poll();
</script></body></html>
)rawliteral";

/* ===== Handler web ===== */
void handleRoot() { server.send_P(200, "text/html", INDEX_HTML); }

void handleJpg() {
  if (!jpg_buf || jpg_len == 0) { server.send(503, "text/plain", "Belum ada gambar"); return; }
  server.sendHeader("Cache-Control", "no-store");
  server.send_P(200, "image/jpeg", (const char*)jpg_buf, jpg_len);
}

void handleStatus() {
  unsigned long durasi = kendaraanAda ? (millis() - mulaiTerdeteksi) / 1000 : 0;
  String j = "{";
  j += "\"label\":\"" + lastLabel + "\",";
  j += "\"score\":" + String(lastScore, 2) + ",";
  j += "\"kendaraan\":" + String(kendaraanAda ? "true" : "false") + ",";
  j += "\"alarm\":" + String(alarmAktif ? "true" : "false") + ",";
  j += "\"durasi\":" + String(durasi) + ",";
  j += "\"batas\":" + String(BATAS_WAKTU / 1000) + ",";
  j += "\"ambang\":" + String(BATAS_SKOR, 2) + ",";
  j += "\"dsp\":" + String(lastDsp) + ",\"cls\":" + String(lastCls) + ",";
  j += "\"scores\":{";
  for (size_t i = 0; i < EI_CLASSIFIER_LABEL_COUNT; i++) {
    if (i) j += ",";
    j += "\"" + String(ei_classifier_inferencing_categories[i]) + "\":" + String(lastScores[i], 2);
  }
  j += "}}";
  server.sendHeader("Cache-Control", "no-store");
  server.send(200, "application/json", j);
}

/* ===== OLED ===== */
void oledInit() {
  Wire.begin(OLED_SDA, OLED_SCL);
  oledOk = oled.begin(SSD1306_SWITCHCAPVCC, OLED_ADDR);
  if (!oledOk) { Serial.println("OLED tidak ditemukan (cek kabel/alamat 0x3C)"); return; }
  oled.clearDisplay();
  oled.setTextColor(SSD1306_WHITE);
  oled.setTextSize(1);
  oled.setCursor(0, 0);
  oled.println("Deteksi Parkir Liar");
  oled.display();
}

// mode: 0 = aman, 1 = kendaraan terdeteksi (hitung waktu), 2 = alarm
void oledTampil(int mode, unsigned long durasiDtk) {
  static int modeLama = -1;
  static unsigned long durasiLama = 9999999;
  if (!oledOk) return;
  if (mode == modeLama && durasiDtk == durasiLama) return;   // hindari redraw tak perlu
  modeLama = mode; durasiLama = durasiDtk;

  oled.clearDisplay();
  oled.setTextColor(SSD1306_WHITE);
  if (mode == 2) {
    oled.setTextSize(2);
    oled.setCursor(0, 8);
    oled.println("Terdapat");
    oled.println("Parkir Liar");
    oled.setTextSize(1);
    oled.setCursor(0, 54);
    oled.printf("Durasi: %lu dtk", durasiDtk);
  } else if (mode == 1) {
    oled.setTextSize(1);
    oled.setCursor(0, 8);
    oled.println("Kendaraan terdeteksi");
    oled.setCursor(0, 28);
    oled.printf("%lu / %lu dtk", durasiDtk, BATAS_WAKTU / 1000);
  } else {
    oled.setTextSize(1);
    oled.setCursor(0, 24);
    oled.println("Area aman");
  }
  oled.display();
}

/* ===== MQTT ===== */
void mqttCoba() {
  if (mqtt.connected() || WiFi.status() != WL_CONNECTED) return;
  if (millis() - terakhirMqttCoba < 5000) return;   // non-blocking, coba tiap 5 dtk
  terakhirMqttCoba = millis();
  Serial.print("MQTT connect... ");
  if (mqtt.connect(MQTT_CLIENT_ID, MQTT_USER, MQTT_PASS)) Serial.println("OK");
  else Serial.printf("gagal rc=%d\n", mqtt.state());
}

void mqttPublishFoto() {
  if (!mqtt.connected() || !jpg_buf || jpg_len == 0) return;
  if (millis() - terakhirFoto < INTERVAL_FOTO) return;
  terakhirFoto = millis();

  size_t len = jpg_len;                       // salin ukuran agar konsisten selama kirim
  if (!mqtt.beginPublish(TOPIK_FOTO, len, false)) {
    Serial.println("Foto: beginPublish gagal");
    return;
  }
  const size_t CHUNK = 1024;
  size_t sent = 0;
  while (sent < len) {
    size_t n = (len - sent > CHUNK) ? CHUNK : (len - sent);
    if (mqtt.write(jpg_buf + sent, n) != n) { Serial.println("Foto: kirim terputus"); break; }
    sent += n;
  }
  bool ok = mqtt.endPublish() && (sent == len);
  Serial.printf("Foto dikirim ke %s: %u byte (%s)\n", TOPIK_FOTO, (unsigned)len, ok ? "OK" : "GAGAL");
}

void mqttPublishHasil(bool ada) {
  if (!mqtt.connected()) return;
  unsigned long durasi = kendaraanAda ? (millis() - mulaiTerdeteksi) / 1000 : 0;
  String j = "{";
  j += "\"label\":\"" + lastLabel + "\",";
  j += "\"score\":" + String(lastScore, 2) + ",";
  j += "\"kendaraan\":" + String(kendaraanAda ? "true" : "false") + ",";
  j += "\"terdeteksi\":" + String(ada ? "true" : "false") + ",";
  j += "\"alarm\":" + String(alarmAktif ? "true" : "false") + ",";
  j += "\"durasi\":" + String(durasi) + ",";
  j += "\"scores\":{";
  for (size_t i = 0; i < EI_CLASSIFIER_LABEL_COUNT; i++) {
    if (i) j += ",";
    j += "\"" + String(ei_classifier_inferencing_categories[i]) + "\":" + String(lastScores[i], 2);
  }
  j += "}}";
  mqtt.publish(TOPIK_HASIL, j.c_str());
}

/* ===== Logika parkir liar ===== */
void cekParkir(bool ada) {
  unsigned long now = millis();

  if (ada) {
    terakhirTerlihat = now;
    if (!kendaraanAda) {
      kendaraanAda = true;
      mulaiTerdeteksi = now;
      Serial.println(">> Kendaraan terdeteksi, mulai hitung waktu");
    }
  } else if (kendaraanAda && (now - terakhirTerlihat > TOLERANSI_HILANG)) {
    kendaraanAda = false;
    if (alarmAktif && mqtt.connected()) mqtt.publish(TOPIK_ALARM, "{\"alarm\":false}", true);
    alarmAktif = false;
    digitalWrite(BUZZER_PIN, LOW);
    Serial.println(">> Kendaraan pergi, reset");
  }

  if (kendaraanAda && !alarmAktif && (now - mulaiTerdeteksi > BATAS_WAKTU)) {
    alarmAktif = true;
    digitalWrite(BUZZER_PIN, HIGH);
    Serial.println("*** PARKIR LIAR TERDETEKSI! ***");
    if (mqtt.connected()) mqtt.publish(TOPIK_ALARM, "{\"alarm\":true,\"pesan\":\"Terdapat Parkir Liar\"}", true);
  }

  unsigned long durasi = kendaraanAda ? (now - mulaiTerdeteksi) / 1000 : 0;
  oledTampil(alarmAktif ? 2 : (kendaraanAda ? 1 : 0), durasi);
}

/* Function definitions ---------------------------------------------------- */
bool ei_camera_init(void);
bool ei_camera_capture(uint32_t img_width, uint32_t img_height, uint8_t *out_buf, bool klasifikasi);

static int ei_camera_get_data(size_t offset, size_t length, float *out_ptr) {
  size_t pixel_ix = offset * 3;
  size_t pixels_left = length;
  size_t out_ptr_ix = 0;
  while (pixels_left != 0) {
    // Swap BGR ke RGB
    out_ptr[out_ptr_ix] = (snapshot_buf[pixel_ix + 2] << 16) + (snapshot_buf[pixel_ix + 1] << 8) + snapshot_buf[pixel_ix];
    out_ptr_ix++;
    pixel_ix += 3;
    pixels_left--;
  }
  return 0;
}

void setup() {
  Serial.begin(115200);
  Serial.setDebugOutput(false);
  Serial.println("\nDeteksi Parkir Liar - mulai");
  oledInit();
  pinMode(FLASH_GPIO_NUM, OUTPUT);
  digitalWrite(FLASH_GPIO_NUM, LOW);
  pinMode(BUZZER_PIN, OUTPUT);
  digitalWrite(BUZZER_PIN, LOW);

  if (!psramFound()) {
    Serial.println("ERR: PSRAM tidak ditemukan. Aktifkan PSRAM di menu Tools.");
    return;
  }

  snapshot_buf = (uint8_t *)ps_malloc(EI_CAMERA_RAW_FRAME_BUFFER_COLS * EI_CAMERA_RAW_FRAME_BUFFER_ROWS * EI_CAMERA_FRAME_BYTE_SIZE);
  jpg_buf = (uint8_t *)ps_malloc(JPG_BUF_SIZE);
  if (!snapshot_buf || !jpg_buf) {
    Serial.println("ERR: Alokasi buffer gagal");
    return;
  }

  if (!ei_camera_init()) {
    Serial.println("ERR: Kamera gagal diinisialisasi (cek kabel flex dan daya 5V 2A)");
    return;
  }
  Serial.println("Kamera OK");

  WiFi.mode(WIFI_STA);
  WiFi.begin(WIFI_SSID, WIFI_PASS);
  WiFi.setSleep(false);
  WiFi.setAutoReconnect(true);
  Serial.print("Menghubungkan ke WiFi");
  while (WiFi.status() != WL_CONNECTED) {
    delay(500);
    Serial.print(".");
  }
  Serial.println("\nWiFi terhubung");

  server.on("/", handleRoot);
  server.on("/jpg", handleJpg);
  server.on("/status", handleStatus);
  server.begin();
  mqtt.setServer(MQTT_HOST, MQTT_PORT);
  mqtt.setBufferSize(512);

  Serial.print("Buka di browser: http://");
  Serial.println(WiFi.localIP());
}

void loop() {
  server.handleClient();
  mqttCoba();
  mqtt.loop();
  if (!is_initialised || !snapshot_buf) { delay(1000); return; }

  bool saatnyaKlasifikasi = (millis() - terakhirInferensi >= INTERVAL_INFERENSI);

  if (!ei_camera_capture((size_t)EI_CLASSIFIER_INPUT_WIDTH, (size_t)EI_CLASSIFIER_INPUT_HEIGHT, snapshot_buf, saatnyaKlasifikasi)) {
    Serial.println("Gagal mengambil gambar");
    delay(200);
    return;
  }

  // Di antara klasifikasi, cukup perbarui gambar untuk browser
  if (!saatnyaKlasifikasi) { delay(5); return; }
  terakhirInferensi = millis();

  ei::signal_t signal;
  signal.total_length = EI_CLASSIFIER_INPUT_WIDTH * EI_CLASSIFIER_INPUT_HEIGHT;
  signal.get_data = &ei_camera_get_data;

  ei_impulse_result_t result = { 0 };
  EI_IMPULSE_ERROR err = run_classifier(&signal, &result, debug_nn);
  if (err != EI_IMPULSE_OK) {
    Serial.printf("ERR: classifier gagal (%d)\n", err);
    return;
  }

  lastDsp = result.timing.dsp;
  lastCls = result.timing.classification;

  float best = 0;
  int bestIdx = 0;
  Serial.printf("Prediksi (DSP %d ms, Klasifikasi %d ms): ", lastDsp, lastCls);
  for (uint16_t i = 0; i < EI_CLASSIFIER_LABEL_COUNT; i++) {
    float v = result.classification[i].value;
    lastScores[i] = v;
    Serial.printf("%s=%.2f  ", ei_classifier_inferencing_categories[i], v);
    if (v > best) { best = v; bestIdx = i; }
  }
  Serial.println();

  const char* lbl = ei_classifier_inferencing_categories[bestIdx];
  lastLabel = String(lbl);
  lastScore = best;

  bool ada = (strcasecmp(lbl, "car") == 0 || strcasecmp(lbl, "motorcycle") == 0) && best >= BATAS_SKOR;
  cekParkir(ada);
  mqttPublishHasil(ada);
  if (ada) mqttPublishFoto();     // <- baru
}

bool ei_camera_init(void) {
  if (is_initialised) return true;

  esp_err_t err = esp_camera_init(&camera_config);
  if (err != ESP_OK) {
    Serial.printf("Camera init gagal, error 0x%x\n", err);
    return false;
  }

  sensor_t *s = esp_camera_sensor_get();
  Serial.printf("Sensor PID: 0x%x (OV5640 = 0x5640)\n", s->id.PID);
  s->set_vflip(s, FLIP_VERTICAL);
  s->set_hmirror(s, MIRROR_HORIZONTAL);
  s->set_whitebal(s, 1);
  s->set_awb_gain(s, 1);
  s->set_exposure_ctrl(s, 1);
  s->set_gain_ctrl(s, 1);

  is_initialised = true;
  return true;
}

bool ei_camera_capture(uint32_t img_width, uint32_t img_height, uint8_t *out_buf, bool klasifikasi) {
  if (!is_initialised) return false;

  camera_fb_t *fb = esp_camera_fb_get();
  if (!fb) {
    Serial.println("Camera capture gagal");
    return false;
  }

  // Simpan JPEG untuk ditampilkan di browser
  if (fb->len <= JPG_BUF_SIZE) {
    memcpy(jpg_buf, fb->buf, fb->len);
    jpg_len = fb->len;
  }

  // Kalau belum waktunya klasifikasi, selesai di sini (hemat waktu)
  if (!klasifikasi) {
    esp_camera_fb_return(fb);
    return true;
  }

  bool converted = fmt2rgb888(fb->buf, fb->len, PIXFORMAT_JPEG, snapshot_buf);
  esp_camera_fb_return(fb);

  if (!converted) {
    Serial.println("Konversi gagal");
    return false;
  }

  if ((img_width != EI_CAMERA_RAW_FRAME_BUFFER_COLS) || (img_height != EI_CAMERA_RAW_FRAME_BUFFER_ROWS)) {
    ei::image::processing::crop_and_interpolate_rgb888(
      out_buf,
      EI_CAMERA_RAW_FRAME_BUFFER_COLS,
      EI_CAMERA_RAW_FRAME_BUFFER_ROWS,
      out_buf,
      img_width,
      img_height);
  }
  return true;
}

#if !defined(EI_CLASSIFIER_SENSOR) || EI_CLASSIFIER_SENSOR != EI_CLASSIFIER_SENSOR_CAMERA
#error "Invalid model for current sensor"
#endif