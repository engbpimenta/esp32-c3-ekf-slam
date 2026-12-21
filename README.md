# EKF-SLAM 2D Educacional no ESP32-C3

**Demonstração de Simultaneous Localization and Mapping (SLAM)**  
Versão leve e didática de **Extended Kalman Filter SLAM** (feature-based) para sistemas embarcados.

## Autor

**Eng. Breno Augusto Matias Pimenta**  
Engenheiro Civil | Mestrando em Robótica (UFMG) | Professor Técnico (SENAI)  
Belo Horizonte, MG — Brasil

- LinkedIn: [linkedin.com/in/brenomatiaspimenta](https://www.linkedin.com/in/brenomatiaspimenta/)
- GitHub: [github.com/engbpimenta](https://github.com/engbpimenta)
- E-mail: eng.bpimenta@gmail.com

---

## O que este projeto faz

- Estima **simultaneamente** a pose do robô (x, y, θ) e a posição de landmarks
- Movimento simulado (velocidade linear + angular)
- Observações de range + bearing com ruído
- Saída serial em **CSV** para plotagem e análise
- Ideal para ensino de robótica probabilística e prototipagem em ESP32

> **Nota:** Esta é uma implementação educacional simplificada (ganhos fixos, covariância parcial).  
> Serve como base para você evoluir para Jacobianos completos, sensores reais (ultrassom, LiDAR 2D, câmera) ou Particle Filter SLAM.

## Como usar

```bash
git clone https://github.com/engbpimenta/esp32-c3-ekf-slam.git
cd esp32-c3-ekf-slam
pio run -t upload
pio device monitor
```

### Saída CSV

```
# tempo,true_x,true_y,est_x,est_y,est_theta,num_landmarks
1.20,0.312,0.048,0.298,0.051,0.241,3
```

## Próximos passos sugeridos

- Substituir a simulação por odometria real + sensor ultrassônico ou ToF
- Implementar os Jacobianos completos do EKF
- Adicionar mapa de ocupação (occupancy grid)
- Integrar com LoRaWAN para SLAM colaborativo

---

*Desenvolvido para ensino e pesquisa em robótica probabilística e sistemas embarcados de baixo custo.*
