/*
 * Copyright 1996-2023 Cyberbotics Ltd.
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *     https://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 */

/*
 * Description: Drone autônomo que executa sequência única:
 * 1. SUBIR até altura alvo
 * 2. PAIRAR por alguns segundos
 * 3. DESCER até o chão
 * 4. FINALIZAR
 * 
 * Movimento autônomo usando máquina de estados
 */

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <webots/robot.h>
#include <webots/camera.h>
#include <webots/compass.h>
#include <webots/gps.h>
#include <webots/gyro.h>
#include <webots/inertial_unit.h>
#include <webots/keyboard.h>
#include <webots/led.h>
#include <webots/motor.h>

#define SIGN(x) ((x) > 0) - ((x) < 0)
#define CLAMP(value, low, high) ((value) < (low) ? (low) : ((value) > (high) ? (high) : (value)))

// Estados da máquina de estados
typedef enum {
  STATE_TAKEOFF,     // Decolando
  STATE_HOVER,       // Pairando na altura
  STATE_LANDING,     // Pousando
  STATE_LANDED       // Pousado - missão completa
} DroneState;

int main(int argc, char **argv) {
  wb_robot_init();
  int timestep = (int)wb_robot_get_basic_time_step();

  // Get and enable devices.
  WbDeviceTag camera = wb_robot_get_device("camera");
  wb_camera_enable(camera, timestep);
  WbDeviceTag front_left_led = wb_robot_get_device("front left led");
  WbDeviceTag front_right_led = wb_robot_get_device("front right led");
  WbDeviceTag imu = wb_robot_get_device("inertial unit");
  wb_inertial_unit_enable(imu, timestep);
  WbDeviceTag gps = wb_robot_get_device("gps");
  wb_gps_enable(gps, timestep);
  WbDeviceTag compass = wb_robot_get_device("compass");
  wb_compass_enable(compass, timestep);
  WbDeviceTag gyro = wb_robot_get_device("gyro");
  wb_gyro_enable(gyro, timestep);
  wb_keyboard_enable(timestep);
  WbDeviceTag camera_roll_motor = wb_robot_get_device("camera roll");
  WbDeviceTag camera_pitch_motor = wb_robot_get_device("camera pitch");

  // Get propeller motors and set them to velocity mode.
  WbDeviceTag front_left_motor = wb_robot_get_device("front left propeller");
  WbDeviceTag front_right_motor = wb_robot_get_device("front right propeller");
  WbDeviceTag rear_left_motor = wb_robot_get_device("rear left propeller");
  WbDeviceTag rear_right_motor = wb_robot_get_device("rear right propeller");
  WbDeviceTag motors[4] = {front_left_motor, front_right_motor, rear_left_motor, rear_right_motor};
  
  int m;
  for (m = 0; m < 4; ++m) {
    wb_motor_set_position(motors[m], INFINITY);
    wb_motor_set_velocity(motors[m], 1.0);
  }

  // Display the welcome message.
  printf("🚁 DRONE AUTÔNOMO - SUBIR E DESCER\n");
  printf("===================================\n");
  printf("1. SUBIR até 1.5m\n");
  printf("2. PAIRAR por 3 segundos\n");
  printf("3. DESCER até o chão\n");
  printf("4. FINALIZAR\n");
  printf("===================================\n");
  printf("Pressione 'Q' para pouso de emergência\n");

  // Wait one second.
  while (wb_robot_step(timestep) != -1) {
    if (wb_robot_get_time() > 1.0)
      break;
  }

  // Constants, empirically found.
  const double k_vertical_thrust = 68.5;    // Base thrust for hovering
  const double k_vertical_offset = 0.6;     // Vertical offset
  const double k_vertical_p = 3.0;          // P constant of the vertical PID
  const double k_vertical_p_descent = 1.5;  // P constant REDUZIDO para descida suave
  const double k_roll_p = 50.0;             // P constant of the roll PID
  const double k_pitch_p = 30.0;            // P constant of the pitch PID

  // 🎯 PARÂMETROS DA MISSÃO
  const double target_flight_altitude = 1.5;     // Altura para subir (metros)
  const double landing_altitude = 0.3;           // Altura para considerar pousado
  const double altitude_tolerance = 0.1;         // Tolerância de altitude
  const double hover_duration = 3.0;             // Tempo de pairo (segundos)
  
  // 📊 VARIÁVEIS DE ESTADO
  DroneState current_state = STATE_TAKEOFF;
  double target_altitude = target_flight_altitude;
  double state_start_time = 0.0;
  bool emergency_landing = false;
  bool mission_complete = false;
  
  printf("🚀 INICIANDO MISSÃO...\n");
  state_start_time = wb_robot_get_time();

  // Main loop
  while (wb_robot_step(timestep) != -1) {
    const double time = wb_robot_get_time();

    // Retrieve robot position using the sensors.
    const double roll = wb_inertial_unit_get_roll_pitch_yaw(imu)[0];
    const double pitch = wb_inertial_unit_get_roll_pitch_yaw(imu)[1];
    const double altitude = wb_gps_get_values(gps)[2];
    const double roll_velocity = wb_gyro_get_values(gyro)[0];
    const double pitch_velocity = wb_gyro_get_values(gyro)[1];

    // Blink LEDs to show drone is active
    if (current_state != STATE_LANDED) {
      const bool led_state = ((int)time) % 2;
      wb_led_set(front_left_led, led_state);
      wb_led_set(front_right_led, !led_state);
    } else {
      // LEDs fixos quando pousado
      wb_led_set(front_left_led, 1);
      wb_led_set(front_right_led, 1);
    }

    // Stabilize the Camera
    wb_motor_set_position(camera_roll_motor, -0.115 * roll_velocity);
    wb_motor_set_position(camera_pitch_motor, -0.1 * pitch_velocity);

    // 🎮 VERIFICAR COMANDO DE EMERGÊNCIA
    int key = wb_keyboard_get_key();
    while (key > 0) {
      switch (key) {
        case 'Q':
        case 'q':
          if (current_state != STATE_LANDED) {
            emergency_landing = true;
            printf("🚨 POUSO DE EMERGÊNCIA ATIVADO!\n");
            current_state = STATE_LANDING;
          }
          break;
      }
      key = wb_keyboard_get_key();
    }

    // 🤖 MÁQUINA DE ESTADOS
    double state_elapsed = time - state_start_time;
    
    switch (current_state) {
      case STATE_TAKEOFF:
        target_altitude = target_flight_altitude;
        
        // Verificar se chegou na altura alvo
        if (altitude >= (target_flight_altitude - altitude_tolerance)) {
          current_state = STATE_HOVER;
          state_start_time = time;
          printf("✅ ALTURA ATINGIDA: %.2f m - Pairando por %.0fs...\n", altitude, hover_duration);
        }
        break;
        
      case STATE_HOVER:
        target_altitude = target_flight_altitude;
        
        // Pairar por um tempo antes de descer
        if (state_elapsed >= hover_duration) {
          current_state = STATE_LANDING;
          state_start_time = time;
          printf("⬇️  INICIANDO DESCIDA SUAVE...\n");
        }
        break;
        
      case STATE_LANDING:
        target_altitude = landing_altitude;
        
        // 🐌 DESCIDA SUAVE: Limitar velocidade de descida
        double current_descent_rate = (target_altitude - altitude) / 0.032; // velocidade atual
        double max_descent_rate = -0.1; // máximo 0.1 m/s de descida (bem devagar)
        
        if (current_descent_rate < max_descent_rate) {
          // Se descendo muito rápido, ajustar altitude alvo temporariamente
          target_altitude = altitude + (max_descent_rate * 0.032);
        }
        
        // Verificar se pousou
        if (altitude <= (landing_altitude + altitude_tolerance)) {
          current_state = STATE_LANDED;
          target_altitude = 0.0;
          mission_complete = true;
          
          if (emergency_landing) {
            printf("🛬 POUSO DE EMERGÊNCIA CONCLUÍDO!\n");
          } else {
            printf("🛬 POUSO SUAVE CONCLUÍDO!\n");
            printf("🛬 PROCESSO CONCLUÍDO !\n");
            break;
          }
          printf("🎯 MISSÃO FINALIZADA COM SUCESSO!\n");
          printf("\n📊 RELATÓRIO:\n");
          printf("   ⏱️  Tempo total: %.1f segundos\n", time);
          printf("   📏 Altura máxima: %.2f metros\n", target_flight_altitude);
          printf("   🎯 Status: %s\n", emergency_landing ? "EMERGÊNCIA" : "SUCESSO");
        }
        break;
        
      case STATE_LANDED:
        target_altitude = 0.0;  // Motores em baixa
        
        // Missão completa - drone permanece pousado
        // Não há mais nada a fazer
        break;
    }

    // 🎛️ COMPUTE CONTROL INPUTS
    const double roll_input = k_roll_p * CLAMP(roll, -1.0, 1.0) + roll_velocity;
    const double pitch_input = k_pitch_p * CLAMP(pitch, -1.0, 1.0) + pitch_velocity;
    const double yaw_input = 0.0;  // Sem rotação
    const double clamped_difference_altitude = CLAMP(target_altitude - altitude + k_vertical_offset, -1.0, 1.0);
    
    // 🐌 Usar ganho diferente para descida suave
    double vertical_gain = (current_state == STATE_LANDING) ? k_vertical_p_descent : k_vertical_p;
    const double vertical_input = vertical_gain * pow(clamped_difference_altitude, 3.0);

    // 🚁 ACTUATE MOTORS
    const double front_left_motor_input = k_vertical_thrust + vertical_input - roll_input + pitch_input - yaw_input;
    const double front_right_motor_input = k_vertical_thrust + vertical_input + roll_input + pitch_input + yaw_input;
    const double rear_left_motor_input = k_vertical_thrust + vertical_input - roll_input - pitch_input + yaw_input;
    const double rear_right_motor_input = k_vertical_thrust + vertical_input + roll_input - pitch_input - yaw_input;

    wb_motor_set_velocity(front_left_motor, front_left_motor_input);
    wb_motor_set_velocity(front_right_motor, -front_right_motor_input);
    wb_motor_set_velocity(rear_left_motor, -rear_left_motor_input);
    wb_motor_set_velocity(rear_right_motor, rear_right_motor_input);
  }

  //wb_robot_cleanup();
  return EXIT_SUCCESS;
}
