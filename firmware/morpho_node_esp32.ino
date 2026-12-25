/*
 * MORPHO-LOOP v2.0 — Decentralized Kuramoto CPG Node Firmware
 * Target: ESP32-S3-Zero (12 nodes in a closed ring, NO central master)
 * Protocol: ESP-NOW Broadcast Mesh (peer-to-peer phase sync + dead-node skip)
 *
 * Each node:
 *   1. Reads its local FSR 402 tactile pressure pad (ADC).
 *   2. Advances its local Kuramoto oscillator theta_i using the phase-gauge
 *      transform (phi_i = theta_i - i * 2*pi/N) with a weak antipodal chord
 *      to eliminate metastable twisted states on the 1D ring.
 *   3. Broadcasts (node_id, theta_i, contact_i, seq) over ESP-NOW every 20 ms.
 *   4. Automatically ignores any peer silent for >250 ms and hops across it
 *      to the next surviving CW / CCW neighbor (live self-healing!).
 *   5. Drives its perimeter tendon servo/SMA actuator via LEDC PWM.
 */

#include <Arduino.h>
#include <WiFi.h>
#include <esp_now.h>

// ===================== NODE CONFIG (set unique ID 0..11 per pod) =====================
static constexpr uint8_t NODE_ID       = 0;        // 0..11
static constexpr uint8_t N_NODES       = 12;
static constexpr float   TWO_PI_F      = 6.2831853f;
static constexpr float   TARGET_LAG    = TWO_PI_F / float(N_NODES);

// Pins (adjust for your PCB / ESP32-S3-Zero breakout)
static constexpr int PIN_FSR_ADC       = 1;        // ADC1_CH0 tactile pad
static constexpr int PIN_ACTUATOR_PWM  = 4;        // Servo / MOSFET gate for SMA
static constexpr int PIN_LED_STATUS    = 21;       // Optional status NeoPixel / LED

// CPG & Timing parameters
static constexpr float   OMEGA_BASE    = 4.2f;     // rad/s traveling wave speed
static constexpr float   COUPLING_K    = 5.5f;     // neighbor coupling gain
static constexpr float   CHORD_WEIGHT  = 0.45f;    // antipodal chord anti-twist gain
static constexpr float   TACTILE_ALPHA = 0.16f;    // slowdown under heavy contact
static constexpr float   ACT_GAIN      = 0.28f;    // muscle stroke ratio
static constexpr uint32_t TX_PERIOD_MS = 20;       // 50 Hz broadcast
static constexpr uint32_t PEER_TTL_MS  = 250;      // dead-node timeout

// Broadcast packet (compact, packed)
struct __attribute__((packed)) CpgPacket {
  uint8_t  node_id;
  float    theta;
  float    contact;
  uint32_t seq;
};

struct PeerState {
  float    theta;
  float    contact;
  uint32_t last_seen_ms;
  bool     alive;
};

static PeerState g_peers[N_NODES];
static float     g_theta      = NODE_ID * TARGET_LAG;
static float     g_contact    = 0.0f;
static uint32_t  g_seq        = 0;
static uint32_t  g_last_tx_ms = 0;
static uint32_t  g_last_dt_us = 0;

static const uint8_t BROADCAST_MAC[6] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};

// ===================== ESP-NOW RECEIVE CALLBACK =====================
void onDataRecv(const esp_now_recv_info_t* /*info*/, const uint8_t* data, int len) {
  if (len != sizeof(CpgPacket)) return;
  CpgPacket pkt;
  memcpy(&pkt, data, sizeof(pkt));
  if (pkt.node_id >= N_NODES || pkt.node_id == NODE_ID) return;

  g_peers[pkt.node_id].theta        = pkt.theta;
  g_peers[pkt.node_id].contact      = pkt.contact;
  g_peers[pkt.node_id].last_seen_ms = millis();
  g_peers[pkt.node_id].alive        = true;
}

static inline float wrapTwoPi(float a) {
  a = fmodf(a, TWO_PI_F);
  return (a < 0.0f) ? (a + TWO_PI_F) : a;
}

static float readTactileContact() {
  int raw = analogRead(PIN_FSR_ADC); // 0..4095
  float c = float(raw) / 4095.0f;
  return constrain(c, 0.0f, 1.0f);
}

// Writes normalized actuator command [-1, +1] to 50 Hz servo PWM (1000..2000 us)
static void writeActuator(float cmd) {
  cmd = constrain(cmd, -1.0f, 1.0f);
  // 16-bit LEDC at 50 Hz -> 65535 counts = 20000 us
  float pulse_us = 1500.0f + cmd * 450.0f;
  uint32_t duty  = uint32_t((pulse_us / 20000.0f) * 65535.0f);
  ledcWrite(PIN_ACTUATOR_PWM, duty);
}

void setup() {
  Serial.begin(115200);
  pinMode(PIN_LED_STATUS, OUTPUT);

  // Initialize peer table
  for (uint8_t i = 0; i < N_NODES; ++i) {
    g_peers[i] = {i * TARGET_LAG, 0.0f, 0, false};
  }

  // Configure 50 Hz PWM for servo/SMA driver
  ledcAttach(PIN_ACTUATOR_PWM, 50, 16);
  writeActuator(0.0f);

  // Init ESP-NOW in station mode (no AP needed)
  WiFi.mode(WIFI_STA);
  if (esp_now_init() != ESP_OK) {
    Serial.println("[ERR] ESP-NOW init failed");
    return;
  }
  esp_now_register_recv_cb(onDataRecv);

  esp_now_peer_info_t peer = {};
  memcpy(peer.peer_addr, BROADCAST_MAC, 6);
  peer.channel = 0;
  peer.encrypt = false;
  esp_now_add_peer(&peer);

  g_last_dt_us = micros();
  Serial.printf("[OK] MORPHO-LOOP node %u/%u online\n", NODE_ID, N_NODES);
}

void loop() {
  const uint32_t now_us = micros();
  const uint32_t now_ms = millis();
  float dt = float(now_us - g_last_dt_us) * 1e-6f;
  if (dt <= 0.0f || dt > 0.1f) dt = 0.01f;
  g_last_dt_us = now_us;

  // 1) Expire silent peers (live fault detection)
  for (uint8_t i = 0; i < N_NODES; ++i) {
    if (g_peers[i].alive && (now_ms - g_peers[i].last_seen_ms) > PEER_TTL_MS) {
      g_peers[i].alive = false;
    }
  }

  // 2) Read local tactile pressure
  g_contact = readTactileContact();

  // 3) Neighbor-hopping Kuramoto CPG in traveling-wave gauge frame
  const float phi_i = g_theta - float(NODE_ID) * TARGET_LAG;
  float couple = 0.0f;

  for (int dir : {-1, 1}) {
    for (int hop = 1; hop <= 4; ++hop) {
      int j = (int(NODE_ID) + dir * hop + N_NODES) % N_NODES;
      if (j != NODE_ID && g_peers[j].alive) {
        float phi_j = g_peers[j].theta - float(j) * TARGET_LAG;
        couple += sinf(phi_j - phi_i);
        break;
      }
    }
  }

  // Antipodal chord prevents metastable twisted states on the 1D ring
  int opp = (int(NODE_ID) + N_NODES / 2) % N_NODES;
  if (g_peers[opp].alive) {
    float phi_opp = g_peers[opp].theta - float(opp) * TARGET_LAG;
    couple += CHORD_WEIGHT * sinf(phi_opp - phi_i);
  }

  float omega_local = OMEGA_BASE * (1.0f - TACTILE_ALPHA * g_contact) + COUPLING_K * couple;
  g_theta = wrapTwoPi(g_theta + omega_local * dt);

  // 4) Drive local perimeter muscle actuator
  float act_cmd = sinf(g_theta * 2.0f) * ACT_GAIN * 3.0f;
  writeActuator(act_cmd);

  // Visual heartbeat on status LED
  digitalWrite(PIN_LED_STATUS, (g_theta < 1.2f) ? HIGH : LOW);

  // 5) Broadcast phase & tactile state at 50 Hz
  if ((now_ms - g_last_tx_ms) >= TX_PERIOD_MS) {
    g_last_tx_ms = now_ms;
    CpgPacket pkt{NODE_ID, g_theta, g_contact, ++g_seq};
    esp_now_send(BROADCAST_MAC, reinterpret_cast<const uint8_t*>(&pkt), sizeof(pkt));
  }

  delay(2);
}
