// config_rastrojero.h - sincronizado con params_rastrojero.json del panel (06/12/2026)
// Reemplazar este archivo en la carpeta del sketch y volver a flashear.
// Formato: X(nombre, valor)   -  NO cambiar nombres ni orden a mano.
#pragma once

#define PARAMS(X) \
  /* ---- Mapeo e inversión de ruedas ---- */ \
  X(ch_DI, 2) /* Canal · Delantera izq */ \
  X(ch_TI, 1) /* Canal · Trasera izq */ \
  X(ch_DD, 3) /* Canal · Delantera der */ \
  X(ch_TD, 4) /* Canal · Trasera der */ \
  X(inv_DI, 1) /* Invertir · Delantera izq */ \
  X(inv_TI, 0) /* Invertir · Trasera izq */ \
  X(inv_DD, 0) /* Invertir · Delantera der */ \
  X(inv_TD, 1) /* Invertir · Trasera der */ \
  /* ---- PWM avance / retroceso ---- */ \
  X(av_DI, 255) /* Avance · DI [PWM] */ \
  X(av_TI, 255) /* Avance · TI [PWM] */ \
  X(av_DD, 255) /* Avance · DD [PWM] */ \
  X(av_TD, 255) /* Avance · TD [PWM] */ \
  /* ---- PWM giro en el lugar ---- */ \
  X(gi_DI, 230) /* Giro · DI [PWM] */ \
  X(gi_TI, 230) /* Giro · TI [PWM] */ \
  X(gi_DD, 230) /* Giro · DD [PWM] */ \
  X(gi_TD, 210) /* Giro · TD [PWM] */ \
  /* ---- PWM movimiento lateral ---- */ \
  X(la_DI, 255) /* Lateral · DI [PWM] */ \
  X(la_TI, 255) /* Lateral · TI [PWM] */ \
  X(la_DD, 255) /* Lateral · DD [PWM] */ \
  X(la_TD, 255) /* Lateral · TD [PWM] */ \
  X(lat_inv, 0) /* Invertir sentido lateral */ \
  /* ---- Arranque y seguridad ---- */ \
  X(kick_duty, 255) /* Impulso de arranque [PWM] */ \
  X(kick_ms, 100) /* Duración del impulso [ms] */ \
  X(kick_paso, 40) /* Escalonado entre ruedas [ms] */ \
  X(failsafe_ms, 1000) /* Failsafe manual [ms] */ \
  /* ---- Seguimiento de línea ---- */ \
  X(lin_escala, 46) /* Velocidad avance (% de PWM avance) [%] */ \
  X(lin_giro_escala, 100) /* Velocidad corrección (% de PWM giro/lateral) [%] */ \
  X(lin_corr, 0) /* Tipo de corrección */ \
  X(lin_t_avance, 60) /* Pulso de avance (sin uso: avance continuo) [ms] */ \
  X(lin_t_suave, 40) /* Pulso de giro (sin uso: corrección continua) [ms] */ \
  X(lin_t_media, 80) /* Corrección media (sin uso con 3 IR) [ms] */ \
  X(lin_t_fuerte, 140) /* Corrección fuerte (sin uso con 3 IR) [ms] */ \
  X(lin_pausa, 30) /* Pausa entre pulsos [ms] */ \
  X(lin_kick_ms, 40) /* Impulso de arranque en pulsos de avance [ms] */ \
  X(lin_kick_paso, 15) /* Escalonado en cada pulso [ms] */ \
  X(lin_kick_duty, 200) /* Fuerza del impulso en pulsos de avance [PWM] */ \
  X(lin_t_busqueda, 150) /* Búsqueda: giro base (cada giro crece) [ms] */ \
  X(lin_t_atras, 80) /* Retroceso al perder la línea (un toque) [ms] */ \
  X(bus_prior, 1) /* Prioridad al buscar la línea */ \
  X(lin_t_perdida, 60) /* Línea perdida: 3 en blanco sostenido [ms] */ \
  X(lin_timeout, 20000) /* Timeout línea perdida (busca hasta este tiempo) [ms] */ \
  X(lin_marca, 1) /* Detenerse en marca (los 3 en negro) */ \
  X(marca_t_conf, 40) /* Marca: 3 en negro sostenido [ms] */ \
  /* ---- Sensores IR ---- */ \
  X(ir_negro, 0) /* Nivel que significa negro */ \
  X(ir_espejo, 0) /* Espejar sensores (izq <-> der) */ \
  /* ---- Obstáculos y marcas ---- */ \
  X(dist_obs, 20) /* Distancia de obstáculo [cm] */ \
  X(obs_accion, 1) /* Al detectar obstáculo */ \
  X(obs_confirma, 2) /* Lecturas seguidas para confirmar obstáculo */ \
  X(obs_activo, 1) /* Detectar obstáculos (0 = ignora el HC: lo usa la misión rumbo al tótem de carga) */ \
  X(obs_t_libre, 1000) /* Tiempo despejado para reanudar (modo esperar) [ms] */ \
  X(qr_timeout, 8000) /* Espera de QR en marca (0 = sin límite) [ms] */ \
  X(marca_espera, 0) /* Espera tras QR (0 = botón Continuar) [ms] */ \
  X(marca_t_salida, 300) /* Avance para salir de la marca [ms] */ \
  /* ---- Esquive (por la izquierda, 5 fases) ---- */ \
  X(esq_t_giro, 700) /* 1 · Giro 45° izq al empezar [ms] */ \
  X(esq_t_giro_d, 700) /* 3 · Giro 45° der para quedar paralelo [ms] */ \
  X(esq_t_avance, 500) /* 2 · Avance en diagonal (se aleja de la línea) [ms] */ \
  X(esq_vel_lenta, 70) /* 4 · Velocidad del tramo paralelo [%] */ \
  X(esq_margen, 10) /* 4 · Margen para 'ver' el objeto a la derecha [cm] */ \
  X(esq_t_libre, 1000) /* 4 · Avance extra tras dejar de ver el objeto [ms] */ \
  X(esq_t_min_par, 800) /* 4 · Tramo paralelo mínimo [ms] */ \
  X(esq_t_max_par, 10000) /* 4 · Tramo paralelo máximo (si no termina, frena) [ms] */ \
  X(esq_t_vuelta, 700) /* 5 · Giro der hacia la línea [ms] */ \
  X(esq_vel_vuelta, 45) /* 5 · Velocidad al buscar y cruzar la línea [%] */ \
  X(esq_t_buscar, 6000) /* 5 · Avance máximo buscando la línea [ms] */ \
  X(esq_t_cruce, 3000) /* 5 · Tope para cruzar la línea antes de alinear [ms] */ \
  X(esq_ignora_marca, 3000) /* 5 · Ignorar marcas (3 en negro) tras esquivar [ms] */ \
  X(esq_pausa, 150) /* Pausa entre fases [ms] */ \
  /* ---- Servo y ultrasonido ---- */ \
  X(sv_centro, 90) /* Servo centro [°] */ \
  X(sv_der, 20) /* Servo límite derecho [°] */ \
  X(sv_izq, 150) /* Servo límite izquierdo [°] */ \
  X(sv_paso, 5) /* Paso del barrido [°] */ \
  X(sv_t_paso, 150) /* Espera por paso [ms] */ \
  X(sv_t_mover, 400) /* Tiempo para llegar (movimiento largo) [ms] */ \
  X(us_periodo, 100) /* Período de medición [ms] */ \
  X(us_muestras, 2) /* Muestras por medición (mínimo) */ \
  /* fin */
