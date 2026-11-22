#include <Arduino.h>
#include <esp_now.h>
#include <WiFi.h>
#include "esp_wifi.h"

// PAMI variant selection — set via Makefile build flag (-DPAMI_VARIANT=N)
#define NINJA 0
#define PAMI1 1
#define PAMI2 2
#define PAMI3 3
#define PAMI4 4

#ifndef PAMI_VARIANT
#define PAMI_VARIANT NINJA
#endif

// Servo
#include <ESP32Servo.h>

// Steppers
#include <AccelStepper.h>

// I2C & OLED
#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>

// ESP-NOW (réception du signal de départ envoyé par le maître)
#include <WiFi.h>
#include <esp_now.h>

#define SCREEN_WIDTH 128
#define SCREEN_HEIGHT 32
#define OLED_ADDR 0x3C

Adafruit_SSD1306 display(SCREEN_WIDTH, SCREEN_HEIGHT, &Wire, -1);

// Servos
#define PIN_SERVO1 6      // Servo sur GPIO6
Servo servo1;

// stepper motors : Droite stepperD, gauche stepperG
AccelStepper stepperG(1, 1, 2);  // DRIVER mode (step, dir)
AccelStepper stepperD(1, 3, 4);  // DRIVER mode (step, dir)
#define SPEED 6000
#define ACCELERATION 2000

// Variables globales
bool started = false;
bool decompte_termine = false;
bool mouvement_termine = false;


// Valeur decompte initiale (en secondes) — peut être surchargée via le Makefile
#ifndef DECOMPTE_INITIAL
#define DECOMPTE_INITIAL 5
#endif

// Paramètres du robot
const float WHEEL_DIAMETER = 60.0;  // Diamètre des roues en mm
const int STEPS_PER_REV = 200;      // Nombre de pas par tour du moteur (200 pour 1.8°)
const int MICROSTEPS = 1;
const float STEPS_PER_MM = (STEPS_PER_REV * MICROSTEPS) / (PI * WHEEL_DIAMETER);

// --- ESP-NOW : réception du signal de départ ---
uint8_t broadcastAddress[] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};

#define CLE_CONFIDENTIELLE 0xE1EC7B07

typedef struct struct_message {
    uint32_t cle;
    char text[32];
} struct_message;

struct_message incomingData;
volatile bool demarrageRecu = false;

void OnDataRecv(const uint8_t *mac_addr, const uint8_t *data, int len) {
    if (len != sizeof(struct_message)) return;   // taille non correspondante, ignorer
    memcpy(&incomingData, data, sizeof(incomingData));
    if (incomingData.cle != CLE_CONFIDENTIELLE) return;    // mauvaise clé, ignorer
    Serial.print("ESP-NOW reçu : ");
    Serial.println(incomingData.text);

    if (strcmp(incomingData.text, "START") == 0) {
        demarrageRecu = true;
    }
}

// Attendre que les deux moteurs atteignent leur position
void attendre_moteurs() {
    while (stepperD.distanceToGo() != 0 || stepperG.distanceToGo() != 0) {
        stepperD.run();
        stepperG.run();
    }
}

// Déplacer les deux moteurs d'un nombre de steps chacun
void deplacer(long stepsD, long stepsG) {
    stepperD.move(stepsD);
    stepperG.move(stepsG);
    attendre_moteurs();
}

void avancer(float distance_mm) {
    long steps = (long)(distance_mm * STEPS_PER_MM);
    deplacer(steps, -steps);
}

void tourner_droite(float distance_mm) {
    long steps = (long)(distance_mm * STEPS_PER_MM);
    deplacer(-steps, -steps);
}

void tourner_gauche(float distance_mm) {
    long steps = (long)(distance_mm * STEPS_PER_MM);
    deplacer(steps, steps);
}

// Direction fixe utilisée dans les séquences de mouvement (plus de distinction d'équipe)
void (*tourner_ext)(float) = tourner_gauche;
void (*tourner_int)(float) = tourner_droite;

// Afficher l'écran d'attente du signal de départ
void afficher_attente() {
    display.clearDisplay();
    display.setTextColor(SSD1306_WHITE);


    display.setTextSize(1);
    display.setCursor(0, 24);
    display.print("Attente du maitre...");

    display.display();
}

// Fonction de décompte avec affichage OLED
void decompte(int decompte_initial = DECOMPTE_INITIAL) {
    for (int i = decompte_initial; i >= 0; i--) {
        display.clearDisplay();

        // Taille du texte du compteur selon nombre de chiffres
        int textSize = (i >= 100) ? 3 : (i >= 10) ? 4 : 5;
        display.setTextSize(textSize);

        int nbChiffres = (i < 10 ? 1 : (i < 100 ? 2 : 3));
        int largeurTexte = 6 * textSize * nbChiffres;
        int hauteurTexte = 8 * textSize;

        int16_t espaceLettre = 20;
        int16_t compteurX = (SCREEN_WIDTH - largeurTexte + espaceLettre)/2 + espaceLettre;
        int16_t compteurY = (SCREEN_HEIGHT - hauteurTexte)/2;

        display.setCursor(compteurX, compteurY);
        display.print(i);
        display.display();

        Serial.print("Décompte : ");
        Serial.println(i);
        delay(2000);
    }

    display.clearDisplay();
    display.setTextSize(2);
    display.setCursor(10, 10);
    display.print("GO !");
    display.display();

    Serial.println("Décompte terminé ! Début des mouvements.");
    decompte_termine = true;
}

void setup() {
    Serial.begin(115200);
    
    // Servo
    servo1.attach(PIN_SERVO1);
    servo1.write(0);

   // Steppers
   pinMode(0, OUTPUT);
   digitalWrite(0, LOW);
   stepperD.setMaxSpeed(SPEED);
   stepperD.setSpeed(SPEED);
   stepperD.setAcceleration(ACCELERATION);
   stepperG.setMaxSpeed(SPEED);
   stepperG.setSpeed(SPEED);
   stepperG.setAcceleration(ACCELERATION);

   // Display OLED
   Wire.begin(8, 9); // SDA=8, SCL=9
   if (!display.begin(SSD1306_SWITCHCAPVCC, OLED_ADDR)) {
     Serial.println(F("Erreur : OLED non détecté"));
     for (;;);
   }

   // ESP-NOW : attente du signal de départ envoyé par le maître
  // Set device as a Wi-Fi Station
  WiFi.mode(WIFI_STA);
  esp_wifi_set_max_tx_power(35); 
   if (esp_now_init() != ESP_OK) {
     Serial.println("Erreur : init ESP-NOW échouée");
   }

   esp_now_peer_info_t peerInfo = {};
   memcpy(peerInfo.peer_addr, broadcastAddress, 6);
   peerInfo.channel = 0;
   peerInfo.encrypt = false;
   if (esp_now_add_peer(&peerInfo) != ESP_OK) {
     Serial.println("Erreur : ajout du peer échoué");
   }

   esp_now_register_recv_cb(OnDataRecv);

   afficher_attente();
}

void loop() {

    if (!started) {
      
        if (demarrageRecu) {
            started = true;
        } else {
            afficher_attente();
            Serial.println("En attente du signal de départ du maître...");
            delay(300);
            return;
        }
    }

    // Décompte après réception du signal de départ
    if (!decompte_termine) {
        decompte(DECOMPTE_INITIAL);
        return;
    }

    // Séquence de mouvements (exécutée une seule fois)
    if (!mouvement_termine) {

#if PAMI_VARIANT == NINJA
        // 10 000 = 123cm
        avancer(520);
        tourner_ext(515);
        stepperG.setMaxSpeed(1.5 * SPEED);
        stepperD.setMaxSpeed(1.5 * SPEED);
        avancer(2800);
        stepperG.setMaxSpeed(SPEED / 10);
        stepperD.setMaxSpeed(SPEED / 10);
        avancer(-3200);
        stepperG.setMaxSpeed(1.5 * SPEED);
        stepperD.setMaxSpeed(1.5 * SPEED);
        avancer(2800);
        stepperG.setMaxSpeed(SPEED / 10);
        stepperD.setMaxSpeed(SPEED / 10);
        avancer(-3200);
        stepperG.setMaxSpeed(1.5 * SPEED);
        stepperD.setMaxSpeed(1.5 * SPEED);
        avancer(2800);
        stepperG.setMaxSpeed(SPEED / 10);
        stepperD.setMaxSpeed(SPEED / 10);
        avancer(-3500);
        avancer(175);
        tourner_int(515);
        avancer(-1700);
        avancer(3200);
        tourner_ext(515);
        avancer(2550);
        avancer(-3000);
        avancer(2550);
        avancer(-3000);
        avancer(1200);
        tourner_int(515);
        avancer(2300);
        avancer(-1200);
        tourner_ext(515);
        avancer(1600);
#endif
#if PAMI_VARIANT == PAMI1
        // PAMI 1: 6097. Premier virage asymétrique : 175 (BLEU) vs 155 (JAUNE).
        avancer(2400);
        delay(10);
        avancer(8000);
        delay(10);
        tourner_ext(240);
        avancer(6470);
#endif
#if PAMI_VARIANT == PAMI2
        // PAMI 2: 13089. Attention : inversion dans le câblage Bleu/Jaune (sens des virages inversé)
        delay(6000);
        avancer(5000);
        delay(10);
        tourner_ext(330);
        avancer(4700);
#endif
#if PAMI_VARIANT == PAMI3
        // PAMI 3: 9593
        delay(3000);
        avancer(1500);
        delay(10);
        tourner_ext(150);
        avancer(11500);
#endif
#if PAMI_VARIANT == PAMI4
        // PAMI 4 : ligne droite, identique BLEU/JAUNE
        delay(8500);
        avancer(6900);
#endif

        mouvement_termine = true;
    }

    // Oscillation servo en continu
    servo1.write(180);
    delay(500);
    servo1.write(0);
    delay(500);
}
// // code maitre
// #include <Arduino.h>
// #include <esp_now.h>
// #include <WiFi.h>
// #include "esp_wifi.h"
// // Servo
// #include <ESP32Servo.h>

// // Steppers
// #include <AccelStepper.h>

// // I2C & OLED
// #include <Wire.h>
// #include <Adafruit_GFX.h>
// #include <Adafruit_SSD1306.h>

// // ESP-NOW (envoi du signal de départ aux esclaves)
// #include <WiFi.h>
// #include <esp_now.h>

// #define SCREEN_WIDTH 128
// #define SCREEN_HEIGHT 32
// #define OLED_ADDR 0x3C

// Adafruit_SSD1306 display(SCREEN_WIDTH, SCREEN_HEIGHT, &Wire, -1);

// // Tirette
// #define PIN_START 10      // GPIO 10 utilisé pour la tirette

// // Servos
// #define PIN_SERVO1 6      // Servo sur GPIO6
// Servo servo1;

// // stepper motors : Droite stepperD, gauche stepperG
// AccelStepper stepperG(1, 1, 2);  // DRIVER mode (step, dir)
// AccelStepper stepperD(1, 3, 4);  // DRIVER mode (step, dir)
// #define SPEED 6000
// #define ACCELERATION 2000

// // Variables globales
// bool started = false;
// bool decompte_termine = false;
// bool mouvement_termine = false;


// // Valeur decompte initiale (en secondes) — peut être surchargée via le Makefile
// #ifndef DECOMPTE_INITIAL
// #define DECOMPTE_INITIAL 5
// #endif

// // Paramètres du robot
// const float WHEEL_DIAMETER = 60.0;  // Diamètre des roues en mm
// const int STEPS_PER_REV = 200;      // Nombre de pas par tour du moteur (200 pour 1.8°)
// const int MICROSTEPS = 1;
// const float STEPS_PER_MM = (STEPS_PER_REV * MICROSTEPS) / (PI * WHEEL_DIAMETER);

// // --- ESP-NOW : envoi du signal de départ ---
// uint8_t broadcastAddress[] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};

// #define CLE_CONFIDENTIELLE 0xE1EC7B07

// typedef struct struct_message {
//     uint32_t cle; // Clé confidentielle 
//     char text[32];
// } struct_message;

// struct_message outgoingData;

// void OnDataSent(const uint8_t *mac_addr, esp_now_send_status_t status) {
//     Serial.print("Envoi ESP-NOW : ");
//     Serial.println(status == ESP_NOW_SEND_SUCCESS ? "OK" : "Échec");
// }

// // Attendre que les deux moteurs atteignent leur position
// void attendre_moteurs() {
//     while (stepperD.distanceToGo() != 0 || stepperG.distanceToGo() != 0) {
//         stepperD.run();
//         stepperG.run();
//     }
// }

// // Déplacer les deux moteurs d'un nombre de steps chacun
// void deplacer(long stepsD, long stepsG) {
//     stepperD.move(stepsD);
//     stepperG.move(stepsG);
//     attendre_moteurs();
// }

// void avancer(float distance_mm) {
//     long steps = (long)(distance_mm * STEPS_PER_MM);
//     deplacer(steps, -steps);
// }

// void tourner_droite(float distance_mm) {
//     long steps = (long)(distance_mm * STEPS_PER_MM);
//     deplacer(-steps, -steps);
// }

// void tourner_gauche(float distance_mm) {
//     long steps = (long)(distance_mm * STEPS_PER_MM);
//     deplacer(steps, steps);
// }

// // Afficher l'écran d'attente tirette
// void afficher_attente() {
//     display.clearDisplay();
//     display.setTextColor(SSD1306_WHITE);


//     display.setTextSize(1);
//     display.setCursor(0, 24);
//     display.print("Tirette en place !");

//     display.display();
// }

// // Fonction de décompte avec affichage OLED
// void decompte(int decompte_initial = DECOMPTE_INITIAL) {
//     for (int i = decompte_initial; i >= 0; i--) {
//         display.clearDisplay();


//         // Taille du texte du compteur selon nombre de chiffres
//         int textSize = (i >= 100) ? 3 : (i >= 10) ? 4 : 5;
//         display.setTextSize(textSize);

//         int nbChiffres = (i < 10 ? 1 : (i < 100 ? 2 : 3));
//         int largeurTexte = 6 * textSize * nbChiffres;
//         int hauteurTexte = 8 * textSize;

//         int16_t espaceLettre = 20;
//         int16_t compteurX = (SCREEN_WIDTH - largeurTexte + espaceLettre)/2 + espaceLettre;
//         int16_t compteurY = (SCREEN_HEIGHT - hauteurTexte)/2;

//         display.setCursor(compteurX, compteurY);
//         display.print(i);
//         display.display();

//         Serial.print("Décompte : ");
//         Serial.println(i);
//         delay(2000);
//     }

//     display.clearDisplay();
//     display.setTextSize(2);
//     display.setCursor(10, 10);
//     display.print("GO !");
//     display.display();

//     Serial.println("Décompte terminé ! Début des mouvements.");
//     decompte_termine = true;
// }

// void setup() {
//     Serial.begin(115200);

//     // Tirette
//     pinMode(PIN_START, INPUT_PULLUP);


//     // Servo
//     servo1.attach(PIN_SERVO1);
//     servo1.write(0);

//    // Steppers
//    pinMode(0, OUTPUT);
//    digitalWrite(0, LOW);
//    stepperD.setMaxSpeed(SPEED);
//    stepperD.setSpeed(SPEED);
//    stepperD.setAcceleration(ACCELERATION);
//    stepperG.setMaxSpeed(SPEED);
//    stepperG.setSpeed(SPEED);
//    stepperG.setAcceleration(ACCELERATION);

//    // Display OLED
//    Wire.begin(8, 9); // SDA=8, SCL=9
//    if (!display.begin(SSD1306_SWITCHCAPVCC, OLED_ADDR)) {
//      Serial.println(F("Erreur : OLED non détecté"));
//      for (;;);
//    }

//    // ESP-NOW : envoi du signal de départ aux esclaves
//    WiFi.mode(WIFI_STA);
// esp_wifi_set_max_tx_power(35); 
//    if (esp_now_init() != ESP_OK) {
//      Serial.println("Erreur : init ESP-NOW échouée");
//    }

//    esp_now_peer_info_t peerInfo = {};
//    memcpy(peerInfo.peer_addr, broadcastAddress, 6);
//    peerInfo.channel = 0;
//    peerInfo.encrypt = false;
//    if (esp_now_add_peer(&peerInfo) != ESP_OK) {
//      Serial.println("Erreur : ajout du peer échoué");
//    }

//    esp_now_register_send_cb(OnDataSent);

//    afficher_attente();
// }

// void loop() {

//     if (!started) {
       
//         if (digitalRead(PIN_START) == LOW) {
//             started = true;

//             // Tirette tirée : on prévient les esclaves
//             outgoingData.cle = CLE_CONFIDENTIELLE;
//             strcpy(outgoingData.text, "START");
//             esp_now_send(broadcastAddress, (uint8_t *)&outgoingData, sizeof(outgoingData));
//             Serial.println("Tirette tirée : signal START envoyé aux esclaves.");
//         } else {
//             afficher_attente();
//             Serial.println("En attente de la tirette...");
//             delay(300);
//             return;
//         }
//     }

//     // Décompte après retrait de la tirette
//     if (!decompte_termine) {
//         decompte(DECOMPTE_INITIAL);
//         return;
//     }

//     // Séquence de mouvements (exécutée une seule fois) — ligne droite, fixe
//     if (!mouvement_termine) {
//         delay(8500);
//         avancer(6900);

//         mouvement_termine = true;
//     }
// }