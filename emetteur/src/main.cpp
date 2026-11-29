// Source: https://randomnerdtutorials.com/esp-now-esp32-arduino-ide/
// MAC = 88:13:bf:24:87:20 (telecommande)
// 58:8c:81:9e:aa:48 (supermini)
// 58:8c:81:9e:c0:20 (ecureuil)
// 08:a6:f7:6b:2f:90 (bandeau led)

#include <esp_now.h>
#include <WiFi.h>
#include "esp_wifi.h"

#define LED_BUILTIN 2

// REPLACE WITH YOUR RECEIVER MAC Address
uint8_t broadcastAddress[] = {0x58, 0x8c, 0x81, 0x9e, 0xaa, 0x48};

esp_now_peer_info_t peerInfo;

uint32_t led_off_time = 0;

// Même trame que base_roulante (ESP-NOW broadcast du BNO055).
struct __attribute__((packed)) GyroWifi {
  uint16_t magic;
  uint8_t version;
  uint8_t flags;
  uint32_t t_ms;
  uint16_t fails;
  uint16_t seq;
  float heading, roll, pitch;
  float gx, gy, gz;
  float ax, ay, az;
  float mx, my, mz;
  float qw, qx, qy, qz;
  float lax, lay, laz;
  float gvx, gvy, gvz;
  float temp;
  float consigne, cible, vitesse, yaw, rot;
  uint8_t calib;
  uint8_t pad[3];
};

static GyroWifi gyroSlots[2];
static volatile uint8_t gyroPublish = 0;
static volatile bool gyroNew = false;
static portMUX_TYPE gyroMux = portMUX_INITIALIZER_UNLOCKED;
static uint32_t gyroSeen = 0;

// callback when data is sent
void OnDataSent(const uint8_t *mac_addr, esp_now_send_status_t status) {
  (void)mac_addr;
  if (status == ESP_NOW_SEND_SUCCESS) {
    digitalWrite(LED_BUILTIN, HIGH);
    led_off_time = millis() + 50;
  }
}

void OnDataRecv(const uint8_t *mac, const uint8_t *data, int len) {
  (void)mac;
  if (len != (int)sizeof(GyroWifi)) return;
  GyroWifi pkt;
  memcpy(&pkt, data, sizeof(pkt));
  if (pkt.magic != 0xB055 || pkt.version != 1) return;
  portENTER_CRITICAL(&gyroMux);
  uint8_t slot = gyroPublish ^ 1;
  memcpy(&gyroSlots[slot], &pkt, sizeof(pkt));
  gyroPublish = slot;
  gyroNew = true;
  portEXIT_CRITICAL(&gyroMux);
}
 
#define TX_PIN     21 // default UART0 is pin 1 (shared by USB)
#define RX_PIN     19 // default UART0 is pin 3 (shared by USB)
#define BAUD_RATE  115200
#define SER_PARAMS SERIAL_8N1

void setup() {
  pinMode(LED_BUILTIN, OUTPUT);
  digitalWrite(LED_BUILTIN, LOW);

  Serial2.begin(BAUD_RATE, SER_PARAMS, RX_PIN, TX_PIN);
  // Init Serial Monitor
  Serial.begin(115200);
 
  WiFi.mode(WIFI_STA);

  // Init ESP-NOW
  if (esp_now_init() != ESP_OK) {
    Serial.println("Error initializing ESP-NOW");
    return;
  }

  esp_wifi_set_channel(1, WIFI_SECOND_CHAN_NONE);
  esp_wifi_set_ps(WIFI_PS_NONE);

  // Once ESPNow is successfully Init, we will register for Send CB to
  // get the status of Trasnmitted packet
  esp_now_register_send_cb(esp_now_send_cb_t(OnDataSent));
  esp_now_register_recv_cb(esp_now_recv_cb_t(OnDataRecv));
  Serial.println("ESP-NOW : commandes vers le robot, ecoute du gyroscope");
  
  // Register peer
  memcpy(peerInfo.peer_addr, broadcastAddress, 6);
  peerInfo.channel = 0;  
  peerInfo.encrypt = false;
  
  // Add peer        
  if (esp_now_add_peer(&peerInfo) != ESP_OK){
    Serial.println("Failed to add peer");
    return;
  }

}
 
#define BUFFER_SIZE 250 // max of 250 bytes
const uint32_t timeout_micros = (int)(1.0 / BAUD_RATE * 1E6) * 20;
uint8_t buf_send[BUFFER_SIZE];
uint8_t buf_size = 0;
uint32_t last_byte_time = 0;

static void printGyro() {
  if (!gyroNew) return;
  uint32_t now = millis();
  static uint32_t lastPrint = 0;
  if (now - lastPrint < 100) return;
  if (Serial.availableForWrite() < 180) return;
  lastPrint = now;
  GyroWifi g;
  portENTER_CRITICAL(&gyroMux);
  gyroNew = false;
  memcpy(&g, &gyroSlots[gyroPublish], sizeof(g));
  portEXIT_CRITICAL(&gyroMux);
  gyroSeen++;
  Serial.printf(">cap:%.2f\n>roulis:%.2f\n>tangage:%.2f\n>gx:%.2f\n>gy:%.2f\n>gz:%.2f\n>consigne:%.2f\n>cible:%.2f\n>vitesse:%.2f\n>yaw:%.2f\n>rot:%.0f\n>fails:%u\n",
                g.heading, g.roll, g.pitch, g.gx, g.gy, g.gz,
                g.consigne, g.cible, g.vitesse, g.yaw, g.rot, g.fails);
  static uint8_t div = 0;
  if ((++div % 5) == 0 && Serial.availableForWrite() > 220) {
    Serial.printf(">ax:%.2f\n>ay:%.2f\n>az:%.2f\n>mx:%.1f\n>my:%.1f\n>mz:%.1f\n>qw:%.4f\n>qx:%.4f\n>qy:%.4f\n>qz:%.4f\n>linx:%.2f\n>liny:%.2f\n>linz:%.2f\n>gvx:%.2f\n>gvy:%.2f\n>gvz:%.2f\n>temp:%.0f\n>calib:%u\n",
                  g.ax, g.ay, g.az, g.mx, g.my, g.mz,
                  g.qw, g.qx, g.qy, g.qz,
                  g.lax, g.lay, g.laz, g.gvx, g.gvy, g.gvz,
                  g.temp, g.calib);
  }
}

void loop() {
  if (Serial2.available()) {
    while (Serial2.available() && buf_size < BUFFER_SIZE) {
      buf_send[buf_size] = Serial2.read();
      last_byte_time = micros();
      buf_size++;
    }
  }
  if (buf_size == BUFFER_SIZE || (buf_size > 0 && (micros() - last_byte_time) >= timeout_micros)) {
    esp_err_t result = esp_now_send(broadcastAddress, (uint8_t *) &buf_send, buf_size);
    buf_size = 0;
  }
  printGyro();
  if (led_off_time && millis() >= led_off_time) {
    digitalWrite(LED_BUILTIN, LOW);
    led_off_time = 0;
  }
}
