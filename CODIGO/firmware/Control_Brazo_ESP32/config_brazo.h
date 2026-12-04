// config_brazo.h - generado por panel_rastrojero.py el 2026-11-24 19:37:45
// Reemplazar este archivo en la carpeta del sketch y volver a flashear.
// Formato: X(nombre, valor)   -  NO cambiar nombres ni orden a mano.
#pragma once

#define PARAMS_BRAZO(X) \
  /* ---- Brazo · geometría (mm) ---- */ \
  X(br_h_suelo, 115) /* Cero de Z → base del NEMA [mm] */ \
  X(br_h_nema, 0) /* Base NEMA → cara de apoyo del brazo [mm] */ \
  X(br_dx_hombro, 13) /* Eje NEMA → eje hombro (horizontal, X) [mm] */ \
  X(br_dz_hombro, 45) /* Cara de apoyo → eje hombro (vertical, Z) [mm] */ \
  X(br_eslabon1, 120) /* Eslabón 1: eje hombro → eje codo [mm] */ \
  X(br_eslabon2, 190) /* Eslabón 2: eje codo → punto de agarre [mm] */ \
  X(br_dy_pinza, 12) /* Corrimiento lateral de la pinza [mm] */ \
  X(br_codo_arriba, 1) /* Solución de la cinemática */ \
  X(br_alcance, 0) /* Cómo llega al punto */ \
  /* ---- Brazo · NEMA y encoder ---- */ \
  X(br_pasos_vuelta, 200) /* Pasos por vuelta del NEMA */ \
  X(br_micro, 8) /* Microstepping (MS1/MS2/MS3) */ \
  X(br_rel_x100, 100) /* Relación de transmisión ×100 */ \
  X(br_mot_inv, 1) /* Invertir sentido del NEMA */ \
  X(br_vel_base, 45) /* Velocidad de la base [°/s] */ \
  X(br_acc_base, 90) /* Aceleración de la base [°/s²] */ \
  X(br_base_min, -180) /* Base mínimo [°] */ \
  X(br_base_max, 180) /* Base máximo [°] */ \
  X(br_enc_cero, 2495) /* Cero del encoder (raw 0-4095) */ \
  X(br_enc_inv, 1) /* Invertir sentido del encoder */ \
  X(br_lazo, 1) /* Corregir con el encoder al llegar (lazo cerrado) */ \
  X(br_tol_x10, 5) /* Tolerancia del lazo (décimas de grado) */ \
  X(br_apagar_reposo, 0) /* Apagar bobinas al terminar cada movimiento */ \
  /* ---- Brazo · servos ---- */ \
  X(br_hom_cero, 167) /* Hombro: servo con eslabón 1 HORIZONTAL [°] */ \
  X(br_hom_inv, 1) /* Hombro: invertir */ \
  X(br_codo_cero, 148) /* Codo: servo con eslabón 2 ALINEADO al 1 [°] */ \
  X(br_codo_inv, 0) /* Codo: invertir */ \
  X(br_hom_r90, 83) /* Hombro: grados de servo para 90° reales [°] */ \
  X(br_codo_r90, 84) /* Codo: grados de servo para 90° reales [°] */ \
  X(br_hom_min, 0) /* Hombro mínimo [°] */ \
  X(br_hom_max, 180) /* Hombro máximo [°] */ \
  X(br_codo_min, 0) /* Codo mínimo [°] */ \
  X(br_codo_max, 180) /* Codo máximo [°] */ \
  X(br_home_hom, 84) /* Home · hombro [°] */ \
  X(br_home_codo, 148) /* Home · codo [°] */ \
  X(br_grip_abierto, 126) /* Gripper abierto [°] */ \
  X(br_grip_cerrado, 180) /* Gripper cerrado [°] */ \
  X(br_us_min, 500) /* Pulso a 0° [µs] */ \
  X(br_us_max, 2500) /* Pulso a 180° [µs] */ \
  X(br_vel, 25) /* Suavizado servos (ms por grado) [ms] */ \
  /* ---- Brazo · tareas y posiciones de caja ---- */ \
  X(br_aprox_dz, 50) /* Altura de aproximación para agarrar [mm] */ \
  X(br_grip_espera, 400) /* Espera al abrir/cerrar la pinza [ms] */ \
  X(br_caja_n, 1) /* Posiciones de caja en uso */ \
  X(br_caja1_ax, -112) /* Caja 1 · aproximación X [mm] */ \
  X(br_caja1_ay, -12) /* Caja 1 · aproximación Y [mm] */ \
  X(br_caja1_az, 99) /* Caja 1 · aproximación Z [mm] */ \
  X(br_caja1_x, -112) /* Caja 1 · dejar X [mm] */ \
  X(br_caja1_y, -12) /* Caja 1 · dejar Y [mm] */ \
  X(br_caja1_z, 49) /* Caja 1 · dejar Z [mm] */ \
  X(br_caja2_ax, -143) /* Caja 2 · aproximación X [mm] */ \
  X(br_caja2_ay, -2) /* Caja 2 · aproximación Y [mm] */ \
  X(br_caja2_az, 83) /* Caja 2 · aproximación Z [mm] */ \
  X(br_caja2_x, -111) /* Caja 2 · dejar X [mm] */ \
  X(br_caja2_y, -2) /* Caja 2 · dejar Y [mm] */ \
  X(br_caja2_z, 70) /* Caja 2 · dejar Z [mm] */ \
  X(br_caja3_ax, -143) /* Caja 3 · aproximación X [mm] */ \
  X(br_caja3_ay, -2) /* Caja 3 · aproximación Y [mm] */ \
  X(br_caja3_az, 83) /* Caja 3 · aproximación Z [mm] */ \
  X(br_caja3_x, -111) /* Caja 3 · dejar X [mm] */ \
  X(br_caja3_y, -2) /* Caja 3 · dejar Y [mm] */ \
  X(br_caja3_z, 70) /* Caja 3 · dejar Z [mm] */ \
  /* fin */
