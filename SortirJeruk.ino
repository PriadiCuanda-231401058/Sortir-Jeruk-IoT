#include "esp_camera.h"
#include "esp_http_server.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include <WiFi.h>
#include <WiFiClient.h>
#include <WiFiClientSecure.h>
#include <HTTPClient.h>
#include <ArduinoJson.h>
#include <ESP32Servo.h>

// ================= KONFIGURASI WIFI & API =================
const char* WIFI_SSID = "Patricia";
const char* WIFI_PASS = "20302653";
const char* DEVICE_ID = "esp32-s3-cam-01";

const char* API_URL   = "https://sublime-magic-production-49bcc3a3.up.railway.app/api/v1/classifications";

// ================= KONFIGURASI 2 SERVO (KIRI & KANAN) =================
#define SERVO_KIRI_PIN    1
#define SERVO_KANAN_PIN   2

#define KIRI_TUTUP       90
#define KANAN_TUTUP      90

#define KIRI_BUKA         0
#define KANAN_BUKA      180

#define KIRI_GESER      175
#define KANAN_GESER      5

#define DURASI_SORTIR  1250   // Lama menahan posisi (ms) sebelum kembali menutup

// >>> ATUR KECEPATAN PUTAR SERVO DI SINI <<<
// Makin BESAR angkanya = makin LAMBAT putarannya (ms per 1 derajat).
// Contoh: 0 = super cepat (maksimal), 5 = cepat halus, 15 = sedang, 30 = lambat.
#define JEDA_GERAK_MS    10
   

Servo servoKiri;
Servo servoKanan;

// Menyimpan posisi derajat terakhir kedua servo
int posKiri  = KIRI_TUTUP;
int posKanan = KANAN_TUTUP;

// Pinout standar ESP32-S3-CAM (Freenove / Goouuu / ESP32S3_EYE)
#define PWDN_GPIO_NUM  -1
#define RESET_GPIO_NUM -1
#define XCLK_GPIO_NUM  15
#define SIOD_GPIO_NUM   4
#define SIOC_GPIO_NUM   5
#define Y9_GPIO_NUM    16
#define Y8_GPIO_NUM    17
#define Y7_GPIO_NUM    18
#define Y6_GPIO_NUM    12
#define Y5_GPIO_NUM    10
#define Y4_GPIO_NUM     8
#define Y3_GPIO_NUM     9
#define Y2_GPIO_NUM    11
#define VSYNC_GPIO_NUM  6
#define HREF_GPIO_NUM   7
#define PCLK_GPIO_NUM  13

volatile bool triggerDetect = false;
volatile bool isBusy        = false;

SemaphoreHandle_t camMutex = NULL;
httpd_handle_t stream_httpd = NULL;
static const char* PART_BOUNDARY = "123456789000000000000987654321";

// ================= MJPEG STREAM & TRIGGER HTTP (PORT 81) =================
static esp_err_t stream_handler(httpd_req_t *req) {
  char part_buf[128];
  esp_err_t res = httpd_resp_set_type(
      req, "multipart/x-mixed-replace;boundary=123456789000000000000987654321");
  if (res != ESP_OK) return res;

  while (true) {
    if (isBusy) {
      vTaskDelay(pdMS_TO_TICKS(100));
      continue;
    }

    if (xSemaphoreTake(camMutex, pdMS_TO_TICKS(500)) == pdTRUE) {
      camera_fb_t* fb = esp_camera_fb_get();
      if (fb) {
        size_t hlen = snprintf(
            part_buf, sizeof(part_buf),
            "\r\n--%s\r\nContent-Type: image/jpeg\r\nContent-Length: %u\r\n\r\n",
            PART_BOUNDARY, fb->len);
        res = httpd_resp_send_chunk(req, part_buf, hlen);
        if (res == ESP_OK) {
          res = httpd_resp_send_chunk(req, (const char*)fb->buf, fb->len);
        }
        esp_camera_fb_return(fb);
      }
      xSemaphoreGive(camMutex);
    }

    if (res != ESP_OK) break;
    vTaskDelay(pdMS_TO_TICKS(40));
  }
  return res;
}

static esp_err_t detect_handler(httpd_req_t *req) {
  if (!isBusy) {
    triggerDetect = true;
    httpd_resp_sendstr(req, "{\"status\":\"triggered\"}");
  } else {
    httpd_resp_sendstr(req, "{\"status\":\"busy\"}");
  }
  return ESP_OK;
}

void startHttpServer() {
  httpd_config_t config = HTTPD_DEFAULT_CONFIG();
  config.server_port = 81;
  config.ctrl_port   = 32769;

  httpd_uri_t stream_uri = { .uri = "/stream", .method = HTTP_GET, .handler = stream_handler, .user_ctx = NULL };
  httpd_uri_t detect_uri = { .uri = "/detect", .method = HTTP_GET, .handler = detect_handler, .user_ctx = NULL };

  if (httpd_start(&stream_httpd, &config) == ESP_OK) {
    httpd_register_uri_handler(stream_httpd, &stream_uri);
    httpd_register_uri_handler(stream_httpd, &detect_uri);
    Serial.printf("Stream MJPEG : http://%s:81/stream\n", WiFi.localIP().toString().c_str());
    Serial.printf("Trigger HTTP : http://%s:81/detect\n", WiFi.localIP().toString().c_str());
  } else {
    Serial.println("Gagal menjalankan server HTTP lokal!");
  }
}

// ================= KONTROL 2 SERVO =================
// Menggerakkan kedua servo bertahap 1 derajat demi 1 derajat
void gerakkanServoHalus(int targetKiri, int targetKanan) {
  if (JEDA_GERAK_MS <= 0) {
    posKiri  = targetKiri;
    posKanan = targetKanan;
    servoKiri.write(posKiri);
    servoKanan.write(posKanan);
    return;
  }

  while (posKiri != targetKiri || posKanan != targetKanan) {
    if (posKiri < targetKiri)        posKiri++;
    else if (posKiri > targetKiri)   posKiri--;

    if (posKanan < targetKanan)      posKanan++;
    else if (posKanan > targetKanan) posKanan--;

    servoKiri.write(posKiri);
    servoKanan.write(posKanan);
    delay(JEDA_GERAK_MS);
  }
}

void posisiTutup() {
  gerakkanServoHalus(KIRI_TUTUP, KANAN_TUTUP);
}

void initServos() {
  ESP32PWM::allocateTimer(0);
  ESP32PWM::allocateTimer(1);

  servoKiri.setPeriodHertz(50);
  servoKanan.setPeriodHertz(50);

  servoKiri.attach(SERVO_KIRI_PIN, 500, 2400);
  servoKanan.attach(SERVO_KANAN_PIN, 500, 2400);

  // Set posisi awal langsung menutup saat alat pertama menyala
  posKiri  = KIRI_TUTUP;
  posKanan = KANAN_TUTUP;
  servoKiri.write(posKiri);
  servoKanan.write(posKanan);
  delay(400);
}

void sortirJeruk(const String& label) {
  if (label == "ripe_orange") {
    Serial.printf("[SERVO] MATANG -> Buka jalur (Kiri: %d, Kanan: %d)\n", KIRI_BUKA, KANAN_BUKA);
    gerakkanServoHalus(KIRI_BUKA, KANAN_BUKA);
    delay(DURASI_SORTIR);

  } else if (label == "unripe_orange") {
    Serial.printf("[SERVO] MENTAH -> Geser kiri (Kiri: %d, Kanan: %d)\n", KIRI_GESER, KANAN_TUTUP);
    gerakkanServoHalus(KIRI_GESER, KANAN_TUTUP);
    delay(DURASI_SORTIR);

  } else if (label == "rotten_orange") {
    Serial.printf("[SERVO] BUSUK -> Geser kanan (Kiri: %d, Kanan: %d)\n", KIRI_TUTUP, KANAN_GESER);
    gerakkanServoHalus(KIRI_TUTUP, KANAN_GESER);
    delay(DURASI_SORTIR);

  } else {
    Serial.println("[SERVO] Label tidak dikenali, jalur tetap tertutup.");
    return;
  }

  Serial.println("[SERVO] Kembali menutup jalur konveyor.");
  posisiTutup();
  delay(300);
}

// ================= KAMERA & KLASIFIKASI =================
bool initCamera() {
  camera_config_t config;
  config.ledc_channel = LEDC_CHANNEL_7;
  config.ledc_timer   = LEDC_TIMER_3;
  config.pin_d0       = Y2_GPIO_NUM;
  config.pin_d1       = Y3_GPIO_NUM;
  config.pin_d2       = Y4_GPIO_NUM;
  config.pin_d3       = Y5_GPIO_NUM;
  config.pin_d4       = Y6_GPIO_NUM;
  config.pin_d5       = Y7_GPIO_NUM;
  config.pin_d6       = Y8_GPIO_NUM;
  config.pin_d7       = Y9_GPIO_NUM;
  config.pin_xclk     = XCLK_GPIO_NUM;
  config.pin_pclk     = PCLK_GPIO_NUM;
  config.pin_vsync    = VSYNC_GPIO_NUM;
  config.pin_href     = HREF_GPIO_NUM;
  config.pin_sccb_sda = SIOD_GPIO_NUM;
  config.pin_sccb_scl = SIOC_GPIO_NUM;
  config.pin_pwdn     = PWDN_GPIO_NUM;
  config.pin_reset    = RESET_GPIO_NUM;

  config.xclk_freq_hz = 20000000;
  config.pixel_format = PIXFORMAT_JPEG;
  config.frame_size   = FRAMESIZE_240X240;
  config.jpeg_quality = 12;
  config.fb_count     = 1;
  config.fb_location  = psramFound() ? CAMERA_FB_IN_PSRAM : CAMERA_FB_IN_DRAM;
  config.grab_mode    = CAMERA_GRAB_LATEST;

  esp_err_t err = esp_camera_init(&config);
  if (err != ESP_OK) {
    Serial.printf("Gagal inisialisasi kamera! Kode: 0x%x\n", err);
    return false;
  }
  return true;
}

void captureAndClassify() {
  if (WiFi.status() != WL_CONNECTED) {
    Serial.println("Wi-Fi terputus!");
    return;
  }

  isBusy = true;

  if (xSemaphoreTake(camMutex, pdMS_TO_TICKS(2000)) != pdTRUE) {
    Serial.println("Kamera sedang sibuk!");
    isBusy = false;
    return;
  }

  camera_fb_t* stale = esp_camera_fb_get();
  if (stale) esp_camera_fb_return(stale);

  camera_fb_t* fb = esp_camera_fb_get();
  if (!fb) {
    xSemaphoreGive(camMutex);
    Serial.println("Gagal mengambil gambar dari kamera.");
    isBusy = false;
    return;
  }

  // Pastikan byte terakhir tepat 0xFF 0xD9 sesuai validators.py
  size_t jpegLen = fb->len;
  while (jpegLen >= 2 && !(fb->buf[jpegLen - 2] == 0xFF && fb->buf[jpegLen - 1] == 0xD9)) {
    jpegLen--;
  }
  if (jpegLen < 2) jpegLen = fb->len;

  Serial.printf("\n[CAPTURE] %u bytes -> mengirim ke %s...\n", jpegLen, API_URL);
  unsigned long t0 = millis();

  HTTPClient http;
  http.setTimeout(25000);

  bool isHttps = String(API_URL).startsWith("https://");
  bool connected = false;
  WiFiClient plainClient;
  WiFiClientSecure secureClient;

  if (isHttps) {
    secureClient.setInsecure();
    connected = http.begin(secureClient, API_URL);
  } else {
    connected = http.begin(plainClient, API_URL);
  }

  String labelTerdeteksi = "";

  if (connected) {
    http.addHeader("Content-Type", "image/jpeg");
    http.addHeader("X-Device-ID", DEVICE_ID);

    int httpCode = http.POST(fb->buf, jpegLen);
    unsigned long dt = millis() - t0;

    if (httpCode == HTTP_CODE_OK) {
      String payload = http.getString();
      Serial.printf("[OK] HTTP %d (%lu ms)\n", httpCode, dt);
      Serial.println("Raw JSON: " + payload);

      JsonDocument doc;
      if (!deserializeJson(doc, payload) && doc["success"] == true) {
        labelTerdeteksi = doc["data"]["label"] | "unknown";
        float conf      = doc["data"]["confidence"] | 0.0f;
        labelTerdeteksi.toLowerCase();
        Serial.printf("Hasil: %s (%.2f%%)\n", labelTerdeteksi.c_str(), conf * 100.0f);
      }
    } else {
      Serial.printf("[ERROR] HTTP %d (%lu ms): %s\n",
                    httpCode, dt, http.getString().c_str());
    }
    http.end();
  } else {
    Serial.println("[ERROR] Tidak bisa terhubung ke server API.");
  }

  esp_camera_fb_return(fb);
  xSemaphoreGive(camMutex);

  if (labelTerdeteksi.length() > 0) {
    sortirJeruk(labelTerdeteksi);
  }

  isBusy = false;
}

void setup() {
  Serial.begin(115200);
  delay(1500);
  Serial.println("\n=== ESP32-S3-CAM Orange Sorter (2 Servo Kiri & Kanan) ===");

  camMutex = xSemaphoreCreateMutex();
  if (!initCamera()) {
    while (true) delay(1000);
  }

  initServos();

  WiFi.begin(WIFI_SSID, WIFI_PASS);
  Serial.print("Menghubungkan ke Wi-Fi");
  while (WiFi.status() != WL_CONNECTED) {
    delay(500);
    Serial.print(".");
  }
  Serial.printf("\nTerhubung! IP ESP32: %s\n", WiFi.localIP().toString().c_str());

  startHttpServer();
  Serial.println("Perintah Serial: 'c'=Foto+API | '1'=Tes Mentah | '2'=Tes Matang | '3'=Tes Busuk | '0'=Tutup");
}

void loop() {
  if (triggerDetect) {
    triggerDetect = false;
    captureAndClassify();
  }

  if (Serial.available()) {
    char cmd = Serial.read();
    if (!isBusy) {
      if (cmd == 'c' || cmd == 'C')      captureAndClassify();
      else if (cmd == '1')               sortirJeruk("unripe_orange");
      else if (cmd == '2')               sortirJeruk("ripe_orange");
      else if (cmd == '3')               sortirJeruk("rotten_orange");
      else if (cmd == '0')               posisiTutup();
    }
  }
}
