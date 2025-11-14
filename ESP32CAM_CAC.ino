/*
  ESP32-CAM: enviar JPG cada 1 minuto por MQTT (chunks binarios) y por UART (tramas)
  Requerimientos:
   - Placa AI-Thinker ESP32-CAM
   - Libraries: WiFi, PubSubClient, esp_camera (incluida en core)
*/

#include "esp_camera.h"
#include <WiFi.h>
#include <PubSubClient.h>

#include "img_converters.h"   // para fmt2jpg()
#include "esp32-hal.h"         // para drawString()


#define WIFI_SSID     "Acelerador720"
#define WIFI_PASS     "zqpm1234"
#define MQTT_SERVER   "192.168.1.100"
#define MQTT_PORT     1883
#define MQTT_CLIENTID "esp32cam-mqtt-01"

// 4 for flash led or 33 for normal led
#define LED_GPIO_NUM   4

// topics
const char* TOPIC_META  = "esp32cam/image/meta";
const char* TOPIC_CHUNK = "esp32cam/image/chunk";

// UART settings
#define SERIAL_BAUD 256000
// Usamos Serial (USB/TTL) — en producción podés usar Serial1/Serial2 y pines TX/RX físicos
#define UART_PORT Serial

WiFiClient espClient;
PubSubClient mqtt(espClient);

// --- camera configuration for AI-Thinker module (ESP32-CAM common) ---
camera_config_t camera_config = {
  .pin_pwdn = 32,
  .pin_reset = -1,
  .pin_xclk = 0,
  .pin_sccb_sda = 26,
  .pin_sccb_scl = 27,
  .pin_d7 = 35,
  .pin_d6 = 34,
  .pin_d5 = 39,
  .pin_d4 = 36,
  .pin_d3 = 21,
  .pin_d2 = 19,
  .pin_d1 = 18,
  .pin_d0 = 5,
  .pin_vsync = 25,
  .pin_href = 23,
  .pin_pclk = 22,
  .xclk_freq_hz = 20000000,
  .ledc_timer = LEDC_TIMER_0,
  .ledc_channel = LEDC_CHANNEL_0,
  .pixel_format = PIXFORMAT_RGB565,
  .frame_size = FRAMESIZE_SVGA, //FRAMESIZE_HD, // 800x600; cambiar si querés menor
  .jpeg_quality = 10, // 0-63 lower -> better quality
  .fb_count = 1
};

// ---- Utilities ----
uint32_t simpleChecksum(const uint8_t* buf, size_t len) {
  uint32_t s = 0;
  for (size_t i=0;i<len;i++) s = s + buf[i];
  return s;
}

void mqttReconnect() {
  while (!mqtt.connected()) {
    Serial.print("Intentando conectar MQTT...");
    if (mqtt.connect(MQTT_CLIENTID)) {
      Serial.println("conectado.");
    } else {
      Serial.print("falló, rc=");
      Serial.print(mqtt.state());
      Serial.println(" reintentando en 2s");
      delay(2000);
    }
  }
}

void setupCamera() {
  esp_err_t err = esp_camera_init(&camera_config);
  if (err != ESP_OK) {
    Serial.printf("Error inicializando camara: 0x%x\n", err);
    while (true) { delay(1000); } // bloqueo: revisar wiring
  }
}

void setup() {
  Serial.begin(115200);
  delay(1000);
  Serial.println();
  Serial.println("ESP32-CAM MQTT+UART image sender - arrancando");

  pinMode(LED_GPIO_NUM, OUTPUT);
digitalWrite(LED_GPIO_NUM, LOW);
  // WiFi
  WiFi.begin(WIFI_SSID, WIFI_PASS);
  Serial.print("Conectando WiFi");
  int tries=0;
  while (WiFi.status() != WL_CONNECTED && tries < 40) {
    delay(500);
    Serial.print(".");
    tries++;
  }
  Serial.println();
  if (WiFi.status() == WL_CONNECTED) {
    Serial.print("IP: ");
    Serial.println(WiFi.localIP());
  } else {
    Serial.println("No conectado a WiFi. Sigue tratando en background.");
  }

  //mqtt.setServer(MQTT_SERVER, MQTT_PORT);

  setupCamera();

  // UART
  UART_PORT.begin(SERIAL_BAUD);
  delay(200);
}

void sendImageViaMQTT(const uint8_t* data, size_t len) {
  // metadata: total_size, chunk_size, checksum
  const uint16_t CHUNK_SIZE = 1024; // bytes por chunk
  uint16_t totalChunks = (len + CHUNK_SIZE - 1) / CHUNK_SIZE;
  uint32_t checksum = simpleChecksum(data, len);

  // Publicar meta como JSON (pequeño)
  char meta[200];
  snprintf(meta, sizeof(meta), "{\"size\":%u,\"chunks\":%u,\"chunk_size\":%u,\"checksum\":%u}", (unsigned)len, (unsigned)totalChunks, (unsigned)CHUNK_SIZE, (unsigned)checksum);
  if (!mqtt.connected()) mqttReconnect();
  mqtt.publish(TOPIC_META, meta);

  // Enviar chunks binarios. Cada payload: 4 bytes seq (big endian) + bytes chunk
  for (uint16_t i = 0; i < totalChunks; ++i) {
    size_t offset = (size_t)i * CHUNK_SIZE;
    size_t thisSize = min((size_t)CHUNK_SIZE, len - offset);
    // build small buffer: 4 byte seq + payload
    uint8_t headerAndPayload[4 + CHUNK_SIZE]; // stack ok si CHUNK_SIZE=1024
    headerAndPayload[0] = (uint8_t)((i >> 24) & 0xFF);
    headerAndPayload[1] = (uint8_t)((i >> 16) & 0xFF);
    headerAndPayload[2] = (uint8_t)((i >> 8) & 0xFF);
    headerAndPayload[3] = (uint8_t)(i & 0xFF);
    memcpy(headerAndPayload + 4, data + offset, thisSize);
    // publish binary payload with length 4 + thisSize
    mqtt.publish(TOPIC_CHUNK, headerAndPayload, (uint32_t)(4 + thisSize));
    delay(10); // pequeño descanso para no saturar el broker
  }
  Serial.printf("Enviado por MQTT: %u bytes en %u chunks. checksum=%u\n", (unsigned)len, (unsigned)totalChunks, (unsigned)checksum);
}

void sendImageViaUART(const uint8_t* data, size_t len) {
  // Protocolo UART simple:
  // [0xAA][0x55] (start)
  // 4 bytes total length (big-endian)
  // 4 bytes checksum (simple sum mod 2^32)
  // then chunks: [4 bytes seq][payload bytes]
  // [0x55][0xAA] (end)
  uint32_t checksum = simpleChecksum(data, len);
  const uint16_t CHUNK_SIZE = 1024;
  uint16_t totalChunks = (len + CHUNK_SIZE - 1) / CHUNK_SIZE;

  // start marker
  UART_PORT.write((uint8_t)0xAA);
  UART_PORT.write((uint8_t)0x55);

  // length big endian
  UART_PORT.write((uint8_t)((len >> 24) & 0xFF));
  UART_PORT.write((uint8_t)((len >> 16) & 0xFF));
  UART_PORT.write((uint8_t)((len >> 8) & 0xFF));
  UART_PORT.write((uint8_t)(len & 0xFF));

  // checksum
  UART_PORT.write((uint8_t)((checksum >> 24) & 0xFF));
  UART_PORT.write((uint8_t)((checksum >> 16) & 0xFF));
  UART_PORT.write((uint8_t)((checksum >> 8) & 0xFF));
  UART_PORT.write((uint8_t)(checksum & 0xFF));

  // enviar chunks
  for (uint16_t i = 0; i < totalChunks; ++i) {
    size_t offset = (size_t)i * CHUNK_SIZE;
    size_t thisSize = min((size_t)CHUNK_SIZE, len - offset);
    // seq big endian
    UART_PORT.write((uint8_t)((i >> 24) & 0xFF));
    UART_PORT.write((uint8_t)((i >> 16) & 0xFF));
    UART_PORT.write((uint8_t)((i >> 8) & 0xFF));
    UART_PORT.write((uint8_t)(i & 0xFF));
    // payload
    UART_PORT.write(data + offset, thisSize);
    delay(2);
  }

  // end marker
  UART_PORT.write((uint8_t)0x55);
  UART_PORT.write((uint8_t)0xAA);

  Serial.printf("Enviado por UART: %u bytes en %u chunks. checksum=%u\n", (unsigned)len, (unsigned)totalChunks, (unsigned)checksum);
}

void drawTextRGB565(camera_fb_t *fb, int x, int y, const char *text, uint16_t color, int scale = 1) {
  // Mapeo más claro y extensible
  struct FontChar {
    char character;
    uint8_t data[5];
  };
  
  const FontChar customFont[] = {
    {'V', {0x01,0x06,0x38,0x06,0x01}},  // V alternativa{'V', {0x00,0x01,0x06,0x38,0x06}},
    {' ', {0x00,0x00,0x00,0x00,0x00}},
    {':', {0x00,0x00,0x14,0x00,0x00}}, // más centrado
    {'0', {0x00,0x3E,0x41,0x41,0x3E}},
    {'1', {0x00,0x00,0x42,0x7F,0x40}},
    {'2', {0x00,0x62,0x51,0x49,0x46}},
    {'3', {0x00,0x22,0x49,0x49,0x36}},
    {'4', {0x00,0x0F,0x08,0x7F,0x08}},
    {'5', {0x00,0x4F,0x49,0x49,0x31}},
    {'6', {0x00,0x3E,0x49,0x49,0x30}},
    {'7', {0x00,0x01,0x01,0x79,0x07}},
    {'8', {0x00,0x36,0x49,0x49,0x36}},
    {'9', {0x00,0x06,0x49,0x49,0x3E}},
    {'.', {0x00,0x00,0x30,0x30,0x00}},
    {'-', {0x00,0x08,0x08,0x08,0x08}} // añadido para negativos
  };

  auto pixel = [&](int px, int py, uint16_t col) {
    if (px < 0 || py < 0 || px >= fb->width || py >= fb->height) return;
    uint16_t *pix = (uint16_t*)fb->buf;
    pix[py * fb->width + px] = col;
  };

  for (int i = 0; text[i]; i++) {
    char c = text[i];
    const uint8_t *charData = nullptr;
    
    // Buscar el carácter en la fuente
    for (const auto &fontChar : customFont) {
      if (fontChar.character == c) {
        charData = fontChar.data;
        break;
      }
    }
    
    if (charData) {
      for (int col = 0; col < 5; col++) {
        uint8_t bits = charData[col];
        for (int row = 0; row < 7; row++) {
          if (bits & (1 << row)) {
            for (int dx = 0; dx < scale; dx++)
              for (int dy = 0; dy < scale; dy++)
                pixel(x + col * scale + dx, y + row * scale + dy, color);
          }
        }
      }
    }
    x += 6 * scale;
  }
}

void loop(){
  digitalWrite(LED_GPIO_NUM, HIGH);
delay(300);
camera_fb_t * fb = esp_camera_fb_get();
digitalWrite(LED_GPIO_NUM, LOW);

if (!fb) {
  Serial.println("Error tomando foto");
  delay(1000);
  return;
}

// Generar valor aleatorio tipo xxx.x
float val = random(1000) / 10.0;
char text[16];
snprintf(text, sizeof(text), "V: %.1f", val);

// Dibujar texto en esquina superior izquierda
drawTextRGB565(fb, 10, 10, text, 0xFFFF, 4); // texto blanco


// Reconvertir a JPEG
uint8_t *jpg_buf = NULL;
size_t jpg_len = 0;
bool converted = fmt2jpg(fb->buf, fb->len, fb->width, fb->height, fb->format, 80, &jpg_buf, &jpg_len);
esp_camera_fb_return(fb);

if (!converted) {
  Serial.println("Error al convertir a JPG");
  return;
}

// Enviar por UART la imagen modificada
sendImageViaUART(jpg_buf, jpg_len);

free(jpg_buf);

Serial.println("Foto enviada con valor random");
delay(10000);

}
// void loop() {
//   // reconectar mqtt si necesario
//   //if (!mqtt.connected()) mqttReconnect();
//   //mqtt.loop();

//   // tomar foto
//     digitalWrite(LED_GPIO_NUM, HIGH);
// delay(500);
//   camera_fb_t * fb = esp_camera_fb_get();
//   delay(500);
//       digitalWrite(LED_GPIO_NUM, LOW);
//   if (!fb) {
//     Serial.println("Error tomando foto");
//     delay(1000);
//     return;
//   }
//   const uint8_t* data = fb->buf;
//   size_t len = fb->len;
//   Serial.printf("Foto tomada: %u bytes\n", (unsigned)len);

//   // enviar por MQTT
//   //sendImageViaMQTT(data, len);

//   // enviar por UART
//   sendImageViaUART(data, len);

//   // liberar framebuf
//   esp_camera_fb_return(fb);

//   // esperar 1 minuto
//   const unsigned long intervalMs = 10UL * 1000UL;
//   unsigned long start = millis();
//   while (millis() - start < intervalMs) {
//     mqtt.loop();
//     delay(100);
//   }
// }
