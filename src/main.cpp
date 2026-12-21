/**
 * EKF-SLAM 2D Simplificado (Feature-based) para ESP32-C3
 * 
 * Autor: Eng. Breno Augusto Matias Pimenta
 * Mestrando em Robótica - UFMG | Professor Técnico - SENAI
 * Belo Horizonte, MG - Brasil
 * 
 * LinkedIn: https://www.linkedin.com/in/brenomatiaspimenta/
 * GitHub:   https://github.com/engbpimenta
 * 
 * Descrição:
 * Demonstração educacional de SLAM baseado em Extended Kalman Filter.
 * O robô se move em um plano e observa landmarks fixos (simulados).
 * O filtro estima simultaneamente a pose do robô e a posição dos landmarks.
 * 
 * Saída serial em CSV para visualização e análise.
 * 
 * Nota: Versão leve para sistemas embarcados. Para SLAM real com sensores,
 * adapte as funções de observação e odometria.
 */

#include <Arduino.h>
#include <math.h>

// ==================== Configuração ====================
#define MAX_LANDMARKS 5
#define STATE_SIZE (3 + 2 * MAX_LANDMARKS)  // [x, y, theta, lx1, ly1, ...]

// Estado: [x, y, theta, landmarks...]
float mu[STATE_SIZE] = {0};
float Sigma[STATE_SIZE][STATE_SIZE] = {{0}};

int num_landmarks = 0;
int landmark_ids[MAX_LANDMARKS];

// Landmarks verdadeiros (simulação)
float true_landmarks[MAX_LANDMARKS][2] = {
  {2.0f, 1.0f},
  {3.0f, -1.5f},
  {1.0f, 2.5f},
  {4.0f, 0.5f},
  {-1.0f, 1.0f}
};

// Pose verdadeira do robô
float true_x = 0.0f, true_y = 0.0f, true_theta = 0.0f;

unsigned long last_time = 0;

// ==================== Utilitários ====================
float normalize_angle(float angle) {
  while (angle > M_PI) angle -= 2 * M_PI;
  while (angle < -M_PI) angle += 2 * M_PI;
  return angle;
}

// ==================== Movimento (Odometria) ====================
void motion_update(float v, float omega, float dt) {
  // Atualiza pose verdadeira (simulação)
  true_x += v * cos(true_theta) * dt;
  true_y += v * sin(true_theta) * dt;
  true_theta = normalize_angle(true_theta + omega * dt);

  // Predição do estado (apenas pose do robô)
  float theta = mu[2];
  mu[0] += v * cos(theta) * dt;
  mu[1] += v * sin(theta) * dt;
  mu[2] = normalize_angle(mu[2] + omega * dt);

  // Simplificação: adiciona ruído de processo apenas na pose
  // (para demonstração educacional; em produção use Jacobianos completos)
  Sigma[0][0] += 0.01f;
  Sigma[1][1] += 0.01f;
  Sigma[2][2] += 0.005f;
}

// ==================== Observação de Landmark ====================
int find_or_add_landmark(int id) {
  for (int i = 0; i < num_landmarks; i++) {
    if (landmark_ids[i] == id) return i;
  }
  if (num_landmarks >= MAX_LANDMARKS) return -1;

  int idx = num_landmarks++;
  landmark_ids[idx] = id;

  // Inicializa landmark com medição (aproximação)
  int base = 3 + 2 * idx;
  mu[base]     = true_landmarks[id][0] + (random(-20, 21) / 100.0f);
  mu[base + 1] = true_landmarks[id][1] + (random(-20, 21) / 100.0f);

  Sigma[base][base]         = 1.0f;
  Sigma[base + 1][base + 1] = 1.0f;

  return idx;
}

void observation_update(int landmark_id, float range, float bearing) {
  int idx = find_or_add_landmark(landmark_id);
  if (idx < 0) return;

  int base = 3 + 2 * idx;
  float lx = mu[base];
  float ly = mu[base + 1];

  float dx = lx - mu[0];
  float dy = ly - mu[1];
  float q = dx * dx + dy * dy;
  float expected_range = sqrt(q);
  float expected_bearing = normalize_angle(atan2(dy, dx) - mu[2]);

  float z_range = range;
  float z_bearing = bearing;

  // Inovação
  float innov_range = z_range - expected_range;
  float innov_bearing = normalize_angle(z_bearing - expected_bearing);

  // Ganho simplificado (versão educacional)
  float K_range = 0.3f;
  float K_bearing = 0.2f;

  // Atualiza pose do robô
  mu[0] += K_range * innov_range * cos(mu[2] + expected_bearing);
  mu[1] += K_range * innov_range * sin(mu[2] + expected_bearing);
  mu[2] = normalize_angle(mu[2] + K_bearing * innov_bearing);

  // Atualiza landmark
  mu[base]     += K_range * innov_range * cos(expected_bearing);
  mu[base + 1] += K_range * innov_range * sin(expected_bearing);
}

// ==================== Setup e Loop ====================
void setup() {
  Serial.begin(115200);
  delay(1500);

  Serial.println("# EKF-SLAM 2D Educacional - ESP32-C3");
  Serial.println("# Autor: Eng. Breno Pimenta | UFMG / SENAI");
  Serial.println("# tempo,true_x,true_y,est_x,est_y,est_theta,num_landmarks");

  // Inicializa covariância da pose
  Sigma[0][0] = Sigma[1][1] = 0.1f;
  Sigma[2][2] = 0.05f;

  last_time = millis();
  randomSeed(analogRead(0));
}

void loop() {
  unsigned long now = millis();
  float dt = (now - last_time) / 1000.0f;
  last_time = now;
  if (dt <= 0 || dt > 0.5f) return;

  // Movimento circular suave (demonstração)
  float v = 0.3f;
  float omega = 0.2f;
  motion_update(v, omega, dt);

  // Observa landmarks visíveis (simulado)
  for (int i = 0; i < MAX_LANDMARKS; i++) {
    float dx = true_landmarks[i][0] - true_x;
    float dy = true_landmarks[i][1] - true_y;
    float range = sqrt(dx * dx + dy * dy);

    if (range < 4.0f && random(100) < 70) {  // 70% de chance de observar
      float bearing = normalize_angle(atan2(dy, dx) - true_theta);
      // Adiciona ruído
      range += (random(-15, 16) / 100.0f);
      bearing += (random(-10, 11) / 100.0f);

      observation_update(i, range, bearing);
    }
  }

  // Saída CSV
  Serial.printf("%.2f,%.3f,%.3f,%.3f,%.3f,%.3f,%d\n",
                now / 1000.0f,
                true_x, true_y,
                mu[0], mu[1], mu[2],
                num_landmarks);

  delay(200);
}
