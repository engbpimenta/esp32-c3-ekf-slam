# EKF-SLAM 2D Educacional no ESP32-C3

**Ferramenta didática para ensino de Simultaneous Localization and Mapping (SLAM)**  
Versão leve e acessível de **Extended Kalman Filter SLAM** (feature-based) projetada para cursos técnicos, graduação e workshops de robótica probabilística.

## Impacto Educacional

Este projeto foi criado para:
- Tornar conceitos avançados de SLAM e filtros probabilísticos **tangíveis** em hardware de baixo custo
- Permitir que estudantes visualizem em tempo real a diferença entre medições ruidosas e a estimativa do filtro
- Servir como base para aulas práticas de localização, mapeamento e fusão de sensores
- Reduzir a barreira de entrada para experimentação em robótica probabilística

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
- Ideal para ensino e prototipagem em ESP32

> **Nota:** Implementação educacional simplificada (ganhos fixos). Serve como ponto de partida para Jacobianos completos, sensores reais ou Particle Filter.

## Como usar

```bash
git clone https://github.com/engbpimenta/esp32-c3-ekf-slam.git
cd esp32-c3-ekf-slam
pio run -t upload
pio device monitor
```

Veja o [ROADMAP.md](ROADMAP.md) e o [CONTRIBUTING.md](CONTRIBUTING.md).

---

*Desenvolvido para democratizar o ensino de robótica probabilística em plataformas acessíveis.*
