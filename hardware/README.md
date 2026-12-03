# Hardware

| Carpeta | Contenido |
|---|---|
| `modelos/` | Piezas impresas en 3D del diseño final (STL / STEP) |
| `electronica/` | Esquemático KiCad completo (`rastrobot.kicad_pro` / `rastrobot.kicad_sch`, rev 2.0 del 02/12/2026), su PDF (`Esquematico_Rastrobot_2026-12-02.pdf`) y el diagrama de rieles y señales en HTML |
| `notas/` | Notas de diseño (acople de la base del NEMA, gripper) |

> GitHub rechaza archivos de más de 100 MB. Si algún ensamble los supera, subir solo las piezas o exportar a STEP.

## Alimentación
Pack Li-ion 21 V (5S) con BMS → fusible 10 A → tecla ON/OFF →
- XL4015 #1 → **12 V**: VMS de los dos L298N y VMOT del A4988
  - XL4016 → **6 V**: servos del brazo (hombro, codo, gripper)
  - XL4015 #2 → **5 V**: VIN de los dos ESP32, lógica de los L298N, HC-SR04, SG90, LCD
    - AMS1117 → **3,3 V**: VDD del A4988, módulo IR, AS5600

