# Drone Autônomo - Webots

Repositório: [https://github.com/vitor-souza-ime/drone](https://github.com/vitor-souza-ime/drone)

## Descrição do Projeto

Este projeto implementa um **drone autônomo** no simulador **Webots** que executa uma sequência simples de voo:

1. **Subir** até a altura alvo (1,5 metros)  
2. **Pairar** por 3 segundos  
3. **Descer** suavemente até o chão  
4. **Finalizar** a missão  

O controle é feito utilizando uma **máquina de estados finitos** combinada com **controladores PID** para cada grau de liberdade (roll, pitch e altitude). O sistema também inclui funcionalidades de **pouso de emergência**, limitação de taxa de descida e monitoramento em tempo real dos sensores.

---

## Arquitetura

- **Máquina de estados finitos**: gerencia os estados do voo (`STATE_TAKEOFF`, `STATE_HOVER`, `STATE_LANDING`, `STATE_LANDED`).  
- **Controladores PID**:  
  - Controle de altitude com ganho proporcional ajustado para subida e descida suave.  
  - Controle de roll e pitch utilizando feedback de velocidade angular.  
- **Sistema de mistura de motores**: combina sinais de roll, pitch, yaw e controle vertical para gerar comandos para os quatro motores.  
- **Gimbal de 3 eixos**: estabiliza a câmera virtual para simular a Hasselblad L1D-20c.

---

## Requisitos

- **Webots R2023a**  
- **Linux Ubuntu 20.04 LTS** (ou outro sistema compatível com Webots)  
- Biblioteca padrão do Webots (não são necessárias bibliotecas externas além do simulador)

---

## Como Executar

1. Clone o repositório:
   ```bash
   git clone https://github.com/vitor-souza-ime/drone.git
````

2. Abra o **Webots** e carregue o mundo de simulação configurado para o DJI Mavic 2 Pro.
3. Compile e execute o código `main.c` no ambiente do Webots:

   ```bash
   gcc main.c -o drone -I/usr/local/webots/include -L/usr/local/webots/lib -lwebots
   ./drone
   ```
4. O drone realizará automaticamente a sequência de subida, pairo e descida.
5. Para pouso de emergência, pressione a tecla **Q**.

---

## Funcionalidades

* Subida automática até altura alvo
* Pairo estável por tempo determinado
* Descida suave com limitação de velocidade
* LEDs indicativos de voo
* Pouso de emergência acionável pelo usuário
* Estabilização da câmera simulada

---

## Métricas de Avaliação

O desempenho do drone é avaliado considerando:

* Precisão de altitude
* Tempo de resposta e transições de estado
* Overshoot durante subida
* Taxa de descida durante pouso
* Estabilidade de roll e pitch durante o voo

---

---

## Licença

Este projeto é licenciado sob a **Apache License 2.0**. Consulte o arquivo `LICENSE` para mais detalhes.

