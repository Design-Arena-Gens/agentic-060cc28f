/*
  ESP32-CAM (AI Thinker) ? Reconnaissance de visage hors ligne ? Relais
  Hypoth?ses:
  - Utilise cam?ra OV2640
  - Enr?lement au d?marrage si bouton BOOT (GPIO 0) maintenu bas
  - Relais sur GPIO 16 (actif ? l'?tat HAUT)
  - Aucune connexion Internet n?cessaire (Wi-Fi non requis). Peut fonctionner sans serveur web.

  Notes:
  - Ce firmware s'appuie sur les biblioth?ques de l'?cosyst?me ESP32 Camera + ESP-WHO pour la d?tection
    et la reconnaissance. Assurez-vous d'avoir install? le core ESP32 r?cent et les d?pendances ESP-WHO.
  - Le code simplifie la logique d'enr?lement et de reconnaissance pour ?tre autonome.
*/

#include <Arduino.h>
#include "esp_camera.h"
#include "img_converters.h"
#include "esp_timer.h"
#include "fb_gfx.h"
#include "fd_forward.h"   // face detection
#include "fr_forward.h"   // face recognition
#include "nvs_flash.h"
#include "nvs.h"

// ===== S?lection carte cam?ra (AI Thinker) =====
#define CAMERA_MODEL_AI_THINKER
#if defined(CAMERA_MODEL_AI_THINKER)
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
#else
  #error "S?lectionnez CAMERA_MODEL_AI_THINKER"
#endif

// ===== Broches =====
static const gpio_num_t RELAY_PIN = GPIO_NUM_16;   // Sortie vers relais
static const gpio_num_t ENROLL_BTN = GPIO_NUM_0;   // BOOT (tirer vers GND pour activer)

// ===== Param?tres visage =====
static const int ENROLL_SAMPLES = 5;         // nb d'images pour enr?lement
static const float RECOG_THRESHOLD = 0.60f;  // plus petit = plus strict (distance cos/sim)
static const uint32_t RELAY_ON_MS = 4000;    // temps activation relais

// ===== Stockage embedding =====
#define NVS_NAMESPACE "faceid"
#define NVS_KEY_EMB   "emb"

// Structure simple pour stocker l'empreinte du visage
typedef struct {
  int len;            // taille vecteur (ex: 128 ou 512 selon mod?le)
  float data[512];    // buffer max
} face_embedding_t;

static face_embedding_t g_enrolled = {0};
static bool g_has_enrolled = false;

// ===== D?tection visage (config MTCNN) =====
static mtmn_config_t mtmn_config = {0};

// Helpers de journalisation
static void logE(const char* msg) { Serial.println(msg); }

// ===== NVS =====
static bool load_embedding_from_nvs(face_embedding_t* out) {
  nvs_handle_t h;
  esp_err_t err = nvs_open(NVS_NAMESPACE, NVS_READONLY, &h);
  if (err != ESP_OK) return false;
  size_t size = sizeof(face_embedding_t);
  err = nvs_get_blob(h, NVS_KEY_EMB, out, &size);
  nvs_close(h);
  return err == ESP_OK && out->len > 0;
}

static void save_embedding_to_nvs(const face_embedding_t* emb) {
  nvs_handle_t h;
  if (nvs_open(NVS_NAMESPACE, NVS_READWRITE, &h) != ESP_OK) return;
  nvs_set_blob(h, NVS_KEY_EMB, emb, sizeof(face_embedding_t));
  nvs_commit(h);
  nvs_close(h);
}

// ===== Conversion & pipeline visage =====
static dl_matrix3du_t* convert_fb_to_rgb888(camera_fb_t* fb) {
  dl_matrix3du_t* image_matrix = dl_matrix3du_alloc(1, fb->width, fb->height, 3);
  if (!image_matrix) return nullptr;
  if (!fmt2rgb888(fb->buf, fb->len, fb->format, image_matrix->item)) {
    dl_matrix3du_free(image_matrix);
    return nullptr;
  }
  return image_matrix;
}

static box_array_t* detect_faces(dl_matrix3du_t* image) {
  return face_detect(image, &mtmn_config);
}

static bool get_face_embedding(dl_matrix3du_t* image_rgb, box_array_t* boxes, face_embedding_t* out) {
  if (!boxes || boxes->len == 0) return false;
  // Prendre la premi?re bo?te
  box_t box = boxes->box[0];
  // Crop & align (API simplifi?e via fr_forward.h)
  dl_matrix3du_t* aligned = NULL;
  aligned = fr_aligned_face(image_rgb, box);
  if (!aligned) return false;

  // Extraire l'empreinte
  l2_norm_aligned_face(aligned); // normalisation si dispo
  out->len = 512; // taille mod?le par d?faut (peut varier selon build)
  get_face_embedding_vector(aligned, out->data, out->len);

  dl_matrix3du_free(aligned);
  return true;
}

static float cosine_distance(const face_embedding_t* a, const face_embedding_t* b) {
  if (a->len <= 0 || b->len != a->len) return 1.0f;
  float dot = 0, na = 0, nb = 0;
  for (int i = 0; i < a->len; i++) {
    float va = a->data[i];
    float vb = b->data[i];
    dot += va * vb;
    na += va * va;
    nb += vb * vb;
  }
  float denom = sqrtf(na) * sqrtf(nb) + 1e-8f;
  float cos_sim = dot / denom; // 1.0 = identique
  // Distance (1 - sim)
  return 1.0f - cos_sim;
}

// ===== Cam?ra =====
static bool init_camera() {
  camera_config_t config;
  config.ledc_channel = LEDC_CHANNEL_0;
  config.ledc_timer = LEDC_TIMER_0;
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
  config.pin_sscb_sda = SIOD_GPIO_NUM;
  config.pin_sscb_scl = SIOC_GPIO_NUM;
  config.pin_pwdn = PWDN_GPIO_NUM;
  config.pin_reset = RESET_GPIO_NUM;
  config.xclk_freq_hz = 20000000;
  config.pixel_format = PIXFORMAT_JPEG; // initialement JPEG

  if(psramFound()){
    config.frame_size = FRAMESIZE_QVGA; // 320x240 ? rapide pour d?tection
    config.jpeg_quality = 12;
    config.fb_count = 2;
  } else {
    config.frame_size = FRAMESIZE_QVGA;
    config.jpeg_quality = 12;
    config.fb_count = 1;
  }

  esp_err_t err = esp_camera_init(&config);
  if (err != ESP_OK) {
    Serial.printf("Camera init fail: 0x%x\n", err);
    return false;
  }

  sensor_t * s = esp_camera_sensor_get();
  s->set_framesize(s, FRAMESIZE_QVGA);
  s->set_brightness(s, 0);
  s->set_saturation(s, 0);
  return true;
}

// ===== Enr?lement =====
static bool enroll_sequence() {
  Serial.println("Enr?lement: pr?sentez le visage...");
  face_embedding_t accum = {0};
  int count_ok = 0;

  while (count_ok < ENROLL_SAMPLES) {
    camera_fb_t* fb = esp_camera_fb_get();
    if (!fb) continue;

    // Convertir en RGB888 pour pipeline
    dl_matrix3du_t* rgb = convert_fb_to_rgb888(fb);
    esp_camera_fb_return(fb);
    if (!rgb) continue;

    box_array_t* boxes = detect_faces(rgb);
    if (boxes && boxes->len > 0) {
      face_embedding_t e = {0};
      if (get_face_embedding(rgb, boxes, &e)) {
        // Accumuler (moyenne) pour robustesse
        if (accum.len == 0) accum.len = e.len;
        for (int i = 0; i < e.len; i++) accum.data[i] += e.data[i];
        count_ok++;
        Serial.printf("  ?chantillon %d/%d captur?\n", count_ok, ENROLL_SAMPLES);
      }
    }
    if (boxes) {
      free(boxes->score);
      free(boxes->box);
      free(boxes->landmark);
      free(boxes);
    }
    dl_matrix3du_free(rgb);
    delay(150);
  }

  // Moyenne et normalisation simple
  for (int i = 0; i < accum.len; i++) {
    accum.data[i] /= (float)ENROLL_SAMPLES;
  }

  g_enrolled = accum;
  g_has_enrolled = true;
  save_embedding_to_nvs(&g_enrolled);
  Serial.println("Enr?lement termin?.");
  return true;
}

// ===== Reconnaissance en boucle =====
static void recognition_loop() {
  uint32_t relay_until = 0;

  while (true) {
    camera_fb_t* fb = esp_camera_fb_get();
    if (!fb) continue;

    dl_matrix3du_t* rgb = convert_fb_to_rgb888(fb);
    esp_camera_fb_return(fb);
    if (!rgb) continue;

    box_array_t* boxes = detect_faces(rgb);
    if (boxes && boxes->len > 0) {
      face_embedding_t e = {0};
      if (get_face_embedding(rgb, boxes, &e)) {
        float dist = cosine_distance(&g_enrolled, &e);
        if (dist <= (1.0f - RECOG_THRESHOLD)) {
          // Reconnu ? activer le relais
          relay_until = millis() + RELAY_ON_MS;
          Serial.printf("Visage reconnu (dist=%.3f) ? relais ON\n", dist);
        } else {
          // non reconnu
          Serial.printf("Visage inconnu (dist=%.3f)\n", dist);
        }
      }
    }

    if (boxes) {
      free(boxes->score);
      free(boxes->box);
      free(boxes->landmark);
      free(boxes);
    }
    dl_matrix3du_free(rgb);

    // G?rer relais
    if (relay_until > millis()) {
      digitalWrite(RELAY_PIN, HIGH);
    } else {
      digitalWrite(RELAY_PIN, LOW);
    }

    delay(60);
  }
}

void setup() {
  Serial.begin(115200);
  pinMode(RELAY_PIN, OUTPUT);
  digitalWrite(RELAY_PIN, LOW);
  pinMode((int)ENROLL_BTN, INPUT_PULLUP);

  // NVS
  nvs_flash_init();

  // Cam?ra
  if (!init_camera()) {
    logE("Camera init failed");
    while (true) { delay(1000); }
  }

  // Config MTCNN (valeurs inspir?es de d?fauts raisonnables)
  mtmn_config.type = FAST;
  mtmn_config.min_face = 80;
  mtmn_config.pyramid = 0.707f;
  mtmn_config.pyramid_times = 4;
  mtmn_config.score = 0.6f;
  mtmn_config.nms = 0.3f;
  mtmn_config.anchor = {10, 12, 14, 16};

  // Charger embedding si dispo
  g_has_enrolled = load_embedding_from_nvs(&g_enrolled);

  bool enroll_mode = (digitalRead((int)ENROLL_BTN) == LOW) || !g_has_enrolled;
  if (enroll_mode) {
    Serial.println("Mode ENROLEMENT: Maintenez BOOT ou pas d'empreinte en m?moire.");
    enroll_sequence();
  }

  if (!g_has_enrolled) {
    Serial.println("Aucune empreinte, red?marrage n?cessaire.");
    delay(3000);
  }
}

void loop() {
  if (!g_has_enrolled) {
    delay(1000);
    return;
  }
  recognition_loop();
}
