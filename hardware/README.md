# Hardware

| Carpeta | Contenido |
|---|---|
| `modelos/` | Piezas impresas en 3D del diseño final (STL / STEP) |
| `electronica/` | Esquemático KiCad, esquema de conexiones (PDF y `Esquema_conexiones_2026-12-02.html`, el más actual) y planilla de conexiones |
| `notas/` | Notas de diseño (acople de la base del NEMA, gripper) |

> GitHub rechaza archivos de más de 100 MB. Si algún ensamble los supera, subir solo las piezas o exportar a STEP.

## Alimentación
Pack Li-ion 21 V (5S) con BMS → fusible 10 A → tecla ON/OFF →
- XL4015 #1 → **12 V**: VMS de los dos L298N y VMOT del A4988
  - XL4016 → **6 V**: servos del brazo (hombro, codo, gripper)
  - XL4015 #2 → **5 V**: VIN de los dos ESP32, lógica de los L298N, HC-SR04, SG90, LCD
    - AMS1117 → **3,3 V**: VDD del A4988, módulo IR, AS5600

El esquemático KiCad es de enero de 2026; el esquema actualizado es `electronica/Esquema_conexiones_2026-12-02.html`.
