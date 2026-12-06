#include <FastAccelStepper.h>
#include <SerialTransfer.h>
#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include <stddef.h>

// #define DEBUG_SERIAL // Activer uniquement pour diagnostiquer en série.

#define LED_BUILTIN 2
#define MAX_SPEED 3000
#define DEAD_ZONE (MAX_SPEED / 10)
#define ACCELERATION 30000

SerialTransfer transfer;
unsigned long lastPacketTime = 0;
#define WATCHDOG_TIMEOUT 200 // ms sans réception → arrêt moteurs

// FastAccelStepper engine and steppers
FastAccelStepperEngine engine = FastAccelStepperEngine();
FastAccelStepper *stepper = NULL;
FastAccelStepper *stepper2 = NULL;
FastAccelStepper *stepper3 = NULL;
FastAccelStepper *stepper4 = NULL;

// helper to set continuous speed for a FastAccelStepper (signed steps/s)
static void setStepperTarget(FastAccelStepper *s, int speed)
{
  if (!s)
    return;
  if (speed == 0)
  {
    s->stopMove();
    return;
  }
  uint32_t sp = (uint32_t)abs(speed);
  s->setSpeedInHz(sp);
  if (speed > 0)
    s->runForward();
  else
    s->runBackward();
  s->applySpeedAcceleration();
}

// BNO055 en UART sur le connecteur J1 de carte_moteurs (GPIO18 / GPIO21).
// TX/RX sont détectés au démarrage : si le BNO ne répond pas, on inverse.
#define BNO_PIN_A 18 // J1.3 (OLED_SCK)
#define BNO_PIN_B 21 // J1.4 (OLED_SDA)

#define REG_OPR_MODE 0x3D
#define REG_MOTION   0x08 // accel + magnéto + gyro + euler (24 octets)
#define REG_EXTRA    0x20 // quaternion + accel linéaire + gravité + temp + calib (22 octets)
#define LEN_MOTION   24
#define LEN_EXTRA    22
#define MODE_IMU     0x08 // gyro + accéléro, sans magnéto : cap 0 = orientation au démarrage

// Asservissement en cap.
// Le joystick commande une vitesse de rotation, fermée sur le gyro.
// On ne rattrape plus l'angle intégré par la télécommande : c'est lui qui
// continuait de tourner ~2 s après le relâchement.
#define CTRL_PERIOD    20      // ms (50 Hz)
// Gains par défaut, réglables en direct depuis recepteur_telemetrie
#define KR             35.0f   // (steps/s) par (°/s) d'erreur de vitesse
#define KI             20.0f   // (steps/s) par (°/s)·s, annule l'erreur de vitesse
#define KP_DEG         5.0f    // (°/s) demandés par degré d'erreur (boutons et maintien)
#define YAW_FILTRE     0.3f    // filtre passe-bas de la vitesse mesurée (1 = pas de filtre)
#define MAX_RATE_DPS   90.0f   // vitesse maximale du joystick de rotation
#define ROT_DEAD_ZONE  50
#define ANGLE_DEADBAND 1.0f
#define JUMP_DEG       30.0f   // un changement supérieur correspond à un bouton
#define MAX_ROT        MAX_SPEED
#define ROT_SIGN       -1      // inverser (-1) si le robot s'éloigne de la consigne

unsigned long lastCtrlTime = 0;
bool bnoOk = false;
static bool wifiOk = false;
int cmdX = 0, cmdY = 0;

bool writeReg(uint8_t reg, uint8_t val, uint32_t timeoutMs)
{
  while (Serial1.available()) Serial1.read();
  uint8_t cmd[] = {0xAA, 0x00, reg, 0x01, val};
  Serial1.write(cmd, 5);

  uint32_t t0 = millis();
  while (Serial1.available() < 2)
  {
    if (millis() - t0 > timeoutMs) return false;
  }
  uint8_t hdr = Serial1.read();
  uint8_t status = Serial1.read();
  return (hdr == 0xEE && status == 0x01);
}

struct ImuData {
  float heading, roll, pitch;
  float gx, gy, gz;
  float ax, ay, az;
  float mx, my, mz;
  float qw, qx, qy, qz;
  float lax, lay, laz;
  float gvx, gvy, gvz;
  float temp;
  uint8_t calib;
  uint32_t tMotion;
  bool motionOk;
  bool extOk;
} imu;

static void orientTranslation(int &x, int &y)
{
  if (!bnoOk || !imu.motionOk || millis() - imu.tMotion > 80)
    return;

  // Le cap est positif quand le robot tourne vers la droite.
  float angle = imu.heading * 0.01745329252f;
  float c = cosf(angle);
  float s = sinf(angle);
  int fieldX = x, fieldY = y;
  x = lroundf(fieldX * c - fieldY * s);
  y = lroundf(fieldX * s + fieldY * c);
}

static bool bnoWaiting = false;
static uint8_t bnoExpect = 0;
static uint8_t bnoGot = 0;
static uint8_t bnoBuf[LEN_MOTION + 2];
static uint8_t bnoReqReg = REG_MOTION;
static uint32_t bnoReqMs = 0;
static uint8_t bnoCycle = 0;
static uint16_t bnoFails = 0;
static uint32_t bnoReinitMs = 0;

static int16_t s16le(const uint8_t *p)
{
  return (int16_t)(p[0] | ((uint16_t)p[1] << 8));
}

static void decodeMotion(const uint8_t *p)
{
  imu.ax = s16le(p + 0) / 100.0f;
  imu.ay = s16le(p + 2) / 100.0f;
  imu.az = s16le(p + 4) / 100.0f;
  imu.mx = s16le(p + 6) / 16.0f;
  imu.my = s16le(p + 8) / 16.0f;
  imu.mz = s16le(p + 10) / 16.0f;
  imu.gx = s16le(p + 12) / 16.0f;
  imu.gy = s16le(p + 14) / 16.0f;
  imu.gz = s16le(p + 16) / 16.0f;
  imu.heading = s16le(p + 18) / 16.0f;
  imu.roll = s16le(p + 20) / 16.0f;
  imu.pitch = s16le(p + 22) / 16.0f;
  imu.tMotion = millis();
  imu.motionOk = true;
  digitalWrite(LED_BUILTIN, !digitalRead(LED_BUILTIN));
}

static void decodeExtra(const uint8_t *p)
{
  imu.qw = s16le(p + 0) / 16384.0f;
  imu.qx = s16le(p + 2) / 16384.0f;
  imu.qy = s16le(p + 4) / 16384.0f;
  imu.qz = s16le(p + 6) / 16384.0f;
  imu.lax = s16le(p + 8) / 100.0f;
  imu.lay = s16le(p + 10) / 100.0f;
  imu.laz = s16le(p + 12) / 100.0f;
  imu.gvx = s16le(p + 14) / 100.0f;
  imu.gvy = s16le(p + 16) / 100.0f;
  imu.gvz = s16le(p + 18) / 100.0f;
  imu.temp = (int8_t)p[20];
  imu.calib = p[21];
  imu.extOk = true;
}

static void bnoRequest()
{
  if (bnoWaiting || !bnoOk) return;
  while (Serial1.available()) Serial1.read();
  bool extra = (bnoCycle % 10) == 9;
  bnoCycle++;
  bnoReqReg = extra ? REG_EXTRA : REG_MOTION;
  uint8_t len = extra ? LEN_EXTRA : LEN_MOTION;
  uint8_t cmd[] = {0xAA, 0x01, bnoReqReg, len};
  Serial1.write(cmd, 4);
  bnoWaiting = true;
  bnoGot = 0;
  bnoExpect = 0;
  bnoReqMs = millis();
}

// La lecture UART ne bloque plus la boucle : une trame ratée ne fige plus les moteurs.
static void bnoPoll()
{
  if (!bnoWaiting) return;
  while (Serial1.available())
  {
    uint8_t b = Serial1.read();
    if (bnoGot == 0)
    {
      if (b == 0xBB || b == 0xEE) bnoBuf[bnoGot++] = b;
      continue;
    }
    if (bnoGot == 1)
    {
      bnoBuf[bnoGot++] = b;
      if (bnoBuf[0] == 0xEE)
      {
        bnoWaiting = false;
        bnoFails++;
        return;
      }
      bnoExpect = b;
      if (bnoExpect == 0 || bnoExpect > LEN_MOTION)
      {
        bnoWaiting = false;
        bnoFails++;
        return;
      }
      continue;
    }
    if (bnoGot < sizeof(bnoBuf)) bnoBuf[bnoGot++] = b;
    if (bnoGot >= 2 + bnoExpect)
    {
      bnoWaiting = false;
      if (bnoReqReg == REG_MOTION && bnoExpect == LEN_MOTION) decodeMotion(bnoBuf + 2);
      else if (bnoReqReg == REG_EXTRA && bnoExpect == LEN_EXTRA) decodeExtra(bnoBuf + 2);
      else bnoFails++;
      return;
    }
  }
  if (millis() - bnoReqMs > 12)
  {
    bnoWaiting = false;
    bnoFails++;
  }
}

struct __attribute__((packed)) STRUCT
{
  int16_t x;
  int16_t y;
  int16_t z; // consigne d'angle absolue (degrés), envoyée par la télécommande
  int16_t rotation;
  uint16_t compteur[32]; 
} message;
static_assert(sizeof(message) == 72, "STRUCT doit correspondre au paquet de la telecommande");

void move(int A, int B, int R)
{
    // A = X (gauche / droite)
    // B = Y (avant / arrière)
    // R = rotation

    int v1 =  A - B - R;   // avant gauche
    int v2 =  A + B - R;   // arrière gauche
    int v3 =  A + B + R;   // avant droit
    int v4 =  A - B + R;   // arrière droit

    // Normalisation si nécessaire
    int max = abs(v1);
    if (abs(v2) > max) max = abs(v2);
    if (abs(v3) > max) max = abs(v3);
    if (abs(v4) > max) max = abs(v4);

    if (max > MAX_SPEED)
    {
        v1 = v1 * MAX_SPEED / max;
        v2 = v2 * MAX_SPEED / max;
        v3 = v3 * MAX_SPEED / max;
        v4 = v4 * MAX_SPEED / max;
    }

    setStepperTarget(stepper,  v1);
    setStepperTarget(stepper3, -v2);
    setStepperTarget(stepper2,  -v3);
    setStepperTarget(stepper4,  v4);
}

static void onReglage(const uint8_t *mac, const uint8_t *data, int len);

void setup()
{
  pinMode(LED_BUILTIN, OUTPUT);
  digitalWrite(LED_BUILTIN, LOW);

  pinMode(13, OUTPUT);
  digitalWrite(13, LOW); // Enable motors

  // Initialize FastAccelStepper engine and allocate steppers
  engine.init();
  stepper = engine.stepperConnectToPin(14);
  stepper2 = engine.stepperConnectToPin(27);
  stepper3 = engine.stepperConnectToPin(25);
  stepper4 = engine.stepperConnectToPin(15);
  if (stepper)
  {
    stepper->setDirectionPin(12);
    stepper->setAutoEnable(true);
    stepper->setAcceleration(ACCELERATION);
    stepper->setSpeedInHz(0);
  }
  if (stepper2)
  {
    stepper2->setDirectionPin(26);
    stepper2->setAutoEnable(true);
    stepper2->setAcceleration(ACCELERATION);
    stepper2->setSpeedInHz(0);
  }
  if (stepper3)
  {
    stepper3->setDirectionPin(33);
    stepper3->setAutoEnable(true);
    stepper3->setAcceleration(ACCELERATION);
    stepper3->setSpeedInHz(0);
  }
  if (stepper4)
  {
    stepper4->setDirectionPin(32);
    stepper4->setAutoEnable(true);
    stepper4->setAcceleration(ACCELERATION);
    stepper4->setSpeedInHz(0);
  }

  Serial2.begin(115200, SERIAL_8N1, 16, 17);
  transfer.begin(Serial2);
  Serial.begin(115200);

  delay(700); // temps de démarrage du BNO055
#ifdef DEBUG_SERIAL
  Serial.println("\nbase_roulante : init");
#endif

  // Essai RX=18/TX=21, puis inversé si pas de réponse
  Serial1.begin(115200, SERIAL_8N1, BNO_PIN_A, BNO_PIN_B);
  bool ok = writeReg(REG_OPR_MODE, MODE_IMU, 100);
  int rxPin = BNO_PIN_A, txPin = BNO_PIN_B;
  if (!ok)
  {
    Serial1.end();
    Serial1.begin(115200, SERIAL_8N1, BNO_PIN_B, BNO_PIN_A);
    ok = writeReg(REG_OPR_MODE, MODE_IMU, 100);
    rxPin = BNO_PIN_B;
    txPin = BNO_PIN_A;
  }
  bnoOk = ok; // sinon pas d'asservissement en cap (LED éteinte)
#ifdef DEBUG_SERIAL
  if (ok)
    Serial.printf("BNO055 OK (mode IMU, RX=GPIO%d TX=GPIO%d)\n", rxPin, txPin);
  else
    Serial.println("BNO055 ne repond pas : pas d'asservissement en cap");
  Serial.println("En attente des paquets de la telecommande...");
#endif
  delay(30);

  WiFi.mode(WIFI_STA);
  esp_wifi_set_ps(WIFI_PS_NONE);
  if (esp_now_init() == ESP_OK)
  {
    esp_wifi_set_channel(1, WIFI_SECOND_CHAN_NONE);
    esp_now_peer_info_t peer = {};
    uint8_t broadcast[] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};
    memcpy(peer.peer_addr, broadcast, 6);
    peer.channel = 0;
    peer.encrypt = false;
    wifiOk = (esp_now_add_peer(&peer) == ESP_OK);
    esp_now_register_recv_cb(onReglage);
  }
#ifdef DEBUG_SERIAL
  Serial.println(wifiOk ? "ESP-NOW gyro : broadcast canal 1" : "ESP-NOW gyro : init KO");
#endif
}

// Télémétrie de l'asservissement en cap, envoyée en ESP-NOW broadcast
// vers recepteur_telemetrie (structure identique des deux côtés).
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

static float wrap180(float a)
{
  while (a >= 180.0f) a -= 360.0f;
  while (a < -180.0f) a += 360.0f;
  return a;
}

static uint16_t wifiSeq = 0;
static uint32_t packetCount = 0;
static float targetAngle = 0;
static float cmdRate = 0;
static float rateI = 0;
static float lastYaw = 0;
static float lastDesired = 0;
static float lastRot = 0;
static bool absoluteMove = false;
static bool holding = false;
static bool manualRotationActive = false;
static bool linkDown = true;
static float lastCmdAngle = 0;
static bool hasCommand = false;
static float kp = KP_DEG, kr = KR, ki = KI;
static bool asservOn = true;

// Trame de réglage envoyée par recepteur_telemetrie (identique des deux côtés)
struct __attribute__((packed)) Reglage {
  uint16_t magic; // 0xC0DE
  float kp, kr, ki;
  uint8_t on;     // 0 : asservissement en cap coupé
};

// Consigne de cap envoyée par recepteur_telemetrie (essais de réglage)
struct __attribute__((packed)) CibleWifi {
  uint16_t magic; // 0xC1B1
  float cible;
};
static volatile bool cibleRecue = false;
static volatile float cibleWifi = 0;

static void onReglage(const uint8_t *mac, const uint8_t *data, int len)
{
  if (len == sizeof(CibleWifi))
  {
    CibleWifi c;
    memcpy(&c, data, sizeof(c));
    if (c.magic != 0xC1B1) return;
    cibleWifi = c.cible;
    cibleRecue = true;
    return;
  }
  if (len != sizeof(Reglage)) return;
  Reglage r;
  memcpy(&r, data, sizeof(r));
  if (r.magic != 0xC0DE) return;
  kp = r.kp;
  kr = r.kr;
  ki = r.ki;
  asservOn = r.on;
}

static int8_t gyroSign = 0; // +1 ou -1 une fois le sens du gyro calé sur le cap

static void sendGyroWifi()
{
  if (!wifiOk) return;
  static uint32_t lastSend = 0;
  uint32_t now = millis();
  if (now - lastSend < 50) return;
  lastSend = now;

  GyroWifi g;
  g.magic = 0xB055;
  g.seq = wifiSeq++;
  g.cap = wrap180(imu.heading);
  g.cible = targetAngle;
  g.vitesse = lastDesired;
  g.gyro = lastYaw;
  g.rot = lastRot;
  g.paquets = packetCount;
  g.x = cmdX;
  g.y = cmdY;
  g.etat = (linkDown ? 0 : 1) | (bnoOk ? 2 : 0);
  g.pad = 0;
  uint8_t broadcast[] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};
  esp_now_send(broadcast, (uint8_t *)&g, sizeof(g));
}

// Vitesse de lacet (°/s) dans le même sens que le cap Euler.
// Le signe du gyro BNO est appris au premier vrai mouvement, puis le gyro
// remplace la dérivée du cap (propre, sans les pics des marches de consigne).
static float yawRate(float dt)
{
  float fromHeading = 0;
  static float lastHeading = 0;
  static bool headingInit = false;
  if (headingInit && dt > 0.001f)
    fromHeading = wrap180(imu.heading - lastHeading) / dt;
  lastHeading = imu.heading;
  headingInit = true;

  if (gyroSign == 0 && fabsf(fromHeading) > 12.0f && fabsf(imu.gz) > 12.0f)
    gyroSign = (fromHeading * imu.gz >= 0.0f) ? 1 : -1;
  if (gyroSign == 0) return fromHeading;
  return gyroSign * imu.gz;
}

static int headingCorrection(float dt)
{
  if (!asservOn || !imu.motionOk || millis() - imu.tMotion > 80)
  {
    lastDesired = 0;
    lastYaw = 0;
    lastRot = 0;
    rateI = 0;
    return 0;
  }

  static float yawF = 0;
  yawF += YAW_FILTRE * (yawRate(dt) - yawF);
  float yaw = yawF;
  float desired = 0;

  if (manualRotationActive)
  {
    desired = constrain(cmdRate, -MAX_RATE_DPS, MAX_RATE_DPS);
  }
  else if (absoluteMove || holding)
  {
    float err = wrap180(targetAngle - imu.heading);
    if (fabsf(err) <= ANGLE_DEADBAND) err = 0;
    desired = constrain(kp * err, -MAX_RATE_DPS, MAX_RATE_DPS);
    if (absoluteMove && fabsf(err) < ANGLE_DEADBAND && fabsf(yaw) < 4.0f)
    {
      absoluteMove = false;
      holding = true;
    }
  }
  else if (fabsf(yaw) < 8.0f)
  {
    holding = true;
    targetAngle = wrap180(imu.heading);
    desired = 0;
  }

  if (fabsf(desired) < 1.0f) rateI = 0;
  float rateErr = desired - yaw;
  float r = kr * rateErr + ki * rateI;
  if (fabsf(desired) >= 1.0f && fabsf(r) < MAX_ROT)
    rateI = constrain(rateI + rateErr * dt, -40.0f, 40.0f);
  r = constrain(kr * rateErr + ki * rateI, -(float)MAX_ROT, (float)MAX_ROT);

  // Cap tenu dans la zone morte : on ne corrige pas le bruit du gyro
  if (!manualRotationActive && !absoluteMove && desired == 0 && fabsf(yaw) < 5.0f)
  {
    r = 0;
    rateI = 0;
  }

  lastDesired = desired;
  lastYaw = yaw;
  lastRot = ROT_SIGN * r;

#ifdef DEBUG_SERIAL
  static uint32_t lastDbg = 0;
  if (millis() - lastDbg >= 50)
  {
    lastDbg = millis();
    Serial.printf(">t:%lu\n>consigne:%.2f\n>mesure:%.2f\n>reponse:%.0f\n>gyro:%.2f\n>vitesse:%.2f\n",
                  millis(), (float)message.z, wrap180(imu.heading), lastRot, yaw, desired);
  }
#endif
  return (int)lastRot;
}

static void onCommandPacket()
{
  float zBefore = lastCmdAngle;
  bool first = !hasCommand;
  // loop() a déjà appelé transfer.available() : le premier paquet est prêt.
  do
  {
    lastPacketTime = millis();
    packetCount++;
    uint16_t recSize = 0;
    transfer.rxObj(message, recSize);
    cmdX = map(message.x, 0, 1023, -MAX_SPEED, MAX_SPEED);
    cmdY = map(message.y, 0, 1023, -MAX_SPEED, MAX_SPEED);
    if (abs(cmdX) <= DEAD_ZONE) cmdX = 0;
    if (abs(cmdY) <= DEAD_ZONE) cmdY = 0;
  } while (transfer.available());

  bool rotationActive = abs(message.rotation) > ROT_DEAD_ZONE;
  if (rotationActive)
  {
    if (!manualRotationActive)
    {
      absoluteMove = false;
      holding = false;
      rateI = 0;
    }
    float magnitude = (float)(abs(message.rotation) - ROT_DEAD_ZONE) *
                      MAX_RATE_DPS / (512 - ROT_DEAD_ZONE);
    cmdRate = message.rotation > 0 ? magnitude : -magnitude;
    manualRotationActive = true;
  }
  else
  {
    cmdRate = 0;
    if (manualRotationActive)
    {
      if (!absoluteMove && imu.motionOk && millis() - imu.tMotion <= 80)
      {
        targetAngle = wrap180(imu.heading);
        holding = true;
      }
      rateI = 0;
      manualRotationActive = false;
    }
  }

  float dz = wrap180((float)message.z - zBefore);
  if (!first && !rotationActive && fabsf(dz) > JUMP_DEG)
  {
    absoluteMove = true;
    holding = false;
    targetAngle = wrap180((float)message.z);
    cmdRate = 0;
    rateI = 0;
  }
  lastCmdAngle = (float)message.z;
  hasCommand = true;
}

void loop()
{
  bnoPoll();
  if (!bnoWaiting && bnoOk) bnoRequest();

  if (!bnoOk && millis() - bnoReinitMs > 500)
  {
    bnoReinitMs = millis();
    if (!bnoWaiting && writeReg(REG_OPR_MODE, MODE_IMU, 15))
    {
      bnoOk = true;
      bnoFails = 0;
    }
  }

  if (transfer.available()) onCommandPacket();

  if (cibleRecue)
  {
    cibleRecue = false;
    targetAngle = wrap180(cibleWifi);
    absoluteMove = true;
    holding = false;
    cmdRate = 0;
    rateI = 0;
  }

  if (millis() - lastPacketTime > WATCHDOG_TIMEOUT)
  {
    if (!linkDown)
    {
      linkDown = true;
      cmdRate = 0;
      rateI = 0;
      absoluteMove = false;
      holding = false;
      manualRotationActive = false;
      lastRot = 0;
    }
    move(0, 0, 0);
    digitalWrite(LED_BUILTIN, LOW);
  }
  else
  {
    if (linkDown)
    {
      linkDown = false;
      absoluteMove = false;
      holding = false;
      manualRotationActive = false;
      cmdRate = 0;
      rateI = 0;
      lastCmdAngle = (float)message.z;
      hasCommand = true;
    }
    if (millis() - lastCtrlTime >= CTRL_PERIOD)
    {
      float dt = (lastCtrlTime == 0) ? (CTRL_PERIOD / 1000.0f) : (millis() - lastCtrlTime) / 1000.0f;
      if (dt > 0.05f) dt = 0.02f;
      lastCtrlTime = millis();
      int driveX = -cmdX, driveY = -cmdY;
      orientTranslation(driveX, driveY);
      move(driveX, driveY, headingCorrection(dt));
    }
  }

  sendGyroWifi();
}
