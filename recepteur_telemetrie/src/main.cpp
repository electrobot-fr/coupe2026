#include <Arduino.h>
#include <esp_now.h>
#include <WiFi.h>
#include "esp_wifi.h"

// Identique à base_roulante (sendGyroWifi)
struct __attribute__((packed)) GyroWifi {
  uint16_t magic;
  uint16_t seq;
  float cap;      // cap mesuré (°)
  float cible;    // cap visé (°)
  float vitesse;  // vitesse de rotation demandée (°/s)
  float gyro;     // vitesse de rotation mesurée (°/s)
  float rot;      // commande moteurs (steps/s)
  uint32_t paquets; // paquets télécommande reçus par la base
  int16_t x, y;     // commande de translation (steps/s)
  uint8_t etat;     // bit0 : lien télécommande OK, bit1 : BNO OK
  uint8_t pad;
};

// Réglage envoyé à la base (identique à base_roulante)
struct __attribute__((packed)) Reglage {
  uint16_t magic; // 0xC0DE
  float kp, kr, ki;
  uint8_t on;     // 0 : asservissement en cap coupé
};
// Mêmes valeurs par défaut que base_roulante
static Reglage reglage = {0xC0DE, 5.0f, 35.0f, 20.0f, 1};
static uint8_t broadcast[] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};

static void envoyerReglage() {
  esp_now_send(broadcast, (uint8_t *)&reglage, sizeof(reglage));
}

static void envoyerCible(float c) {
  struct __attribute__((packed)) { uint16_t magic; float cible; } m = {0xC1B1, c};
  esp_now_send(broadcast, (uint8_t *)&m, sizeof(m));
  Serial.printf("cible=%.1f\n", c);
}

static void afficherReglage() {
  Serial.printf("kp=%.2f kr=%.2f ki=%.2f asserv=%s\n",
                reglage.kp, reglage.kr, reglage.ki, reglage.on ? "on" : "off");
}

// Commandes tapées dans le moniteur série : "kp 3", "kr 20", "ki 10", "on", "off",
// "cible 45" (fait tourner le robot vers ce cap, pour les essais)
static void lireCommande() {
  static String ligne;
  while (Serial.available()) {
    char c = Serial.read();
    if (c != '\n' && c != '\r') { ligne += c; continue; }
    ligne.trim();
    if (ligne.length() == 0) continue;
    float v = ligne.substring(2).toFloat();
    if (ligne.startsWith("kp")) reglage.kp = v;
    else if (ligne.startsWith("kr")) reglage.kr = v;
    else if (ligne.startsWith("ki")) reglage.ki = v;
    else if (ligne.startsWith("cible")) { envoyerCible(ligne.substring(5).toFloat()); ligne = ""; continue; }
    else if (ligne == "on") reglage.on = 1;
    else if (ligne == "off") reglage.on = 0;
    else Serial.println("commandes : kp <v>, kr <v>, ki <v>, on, off, cible <deg>");
    ligne = "";
    envoyerReglage();
    afficherReglage();
  }
}

static GyroWifi pkt;
static volatile bool nouveau = false;

void OnDataRecv(const uint8_t *mac, const uint8_t *data, int len) {
  if (len != sizeof(GyroWifi) || ((GyroWifi *)data)->magic != 0xB055) return;
  memcpy(&pkt, data, sizeof(pkt));
  nouveau = true;
}

void setup() {
  Serial.begin(115200);
  WiFi.mode(WIFI_STA);
  esp_now_init();
  esp_wifi_set_channel(1, WIFI_SECOND_CHAN_NONE);
  esp_now_register_recv_cb(OnDataRecv);
  esp_now_peer_info_t peer = {};
  memcpy(peer.peer_addr, broadcast, 6);
  esp_now_add_peer(&peer);
  afficherReglage();
}

void loop() {
  lireCommande();
  // Renvoi périodique : la base reprend les bons gains si elle redémarre
  static uint32_t dernierEnvoi = 0;
  if (millis() - dernierEnvoi > 1000) {
    dernierEnvoi = millis();
    envoyerReglage();
  }
  if (!nouveau) return;
  GyroWifi g = pkt;
  nouveau = false;
  // Format Teleplot
  Serial.printf(">cap:%.1f\n>cible:%.1f\n>vitesse:%.1f\n>gyro:%.1f\n>rot:%.0f\n",
                g.cap, g.cible, g.vitesse, g.gyro, g.rot);
  Serial.printf(">paquets:%lu\n>lien:%d\n>bno:%d\n>x:%d\n>y:%d\n",
                (unsigned long)g.paquets, g.etat & 1, (g.etat >> 1) & 1, g.x, g.y);
}
