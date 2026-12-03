# Modelos 3D finales — Rastrobot

Última versión de cada pieza impresa del carro. Cada carpeta (`carroceria/`, `chasis_h/`, `soportes/`, `cajas/`, `brazo/`) tiene el `.stl` para imprimir, el `.step` y el script de CadQuery que lo genera.

**Impresión:** Bambu Studio, **escala 100,23 %** en todas las piezas para que encastren entre sí.

## Piezas

| Grupo | Archivo | Cant. | Tiempo real |
|---|---|---|---|
| Carrocería | `P0_piso0_potencia` | 1 | 5 h |
| Carrocería | `P1_piso1_logica` | 1 | 5 h |
| Carrocería | `P2_carroceria` (cabina + caja) | 1 | 7 h 30 m |
| Carrocería | `D1_puerta_lateral_x2` | 2 | 20 m (las dos) |
| Carrocería | `D2_puerta_trasera` | 1 | — (no se usa si va la caja trasera E1) |
| Soportes | `A2_frente_ir_hc` (frente IR + SG90) | 1 | 40 m (con A1) |
| Soportes | `A1_soporte_hcsr04` | 1 | (incluido arriba) |
| Soportes | `C1g_soporte_g31` (soporte del teléfono Moto G31) | 1 | 1 h |
| Soportes | `C1v_base_vertical` (base del soporte del teléfono) | 1 | (incluido arriba) |
| Chasis | `soporte_H_motores_v2` (H de los motores, va bajo el piso 0) | 1 | 1 h |
| Brazo | `acople_base_nema_h015` (acople de la base sobre el piñón del NEMA, holgura 0,15) | 1 | — |
| Brazo | `Eslabon_1_FIUNLZ` (15 cm, logo FIUNLZ) | 1 | 30 m |
| Brazo | `Eslabon_2_UNLZ_Robotito` (19 cm, UNLZ / Robotito) | 1 | 30 m |
| Brazo | `Gripper_Soporte_A` o `Gripper_Soporte_B` (imprimir uno solo) | 1 | 30 m (gripper completo) |
| Brazo | `Gripper_Dedo_Motriz` + `Gripper_Dedo_Loco` | 1 c/u | (incluido arriba) |
| Cajas | `E1_caja_trasera` (12 cm, marca Rastrobot / Robotito) | 1 | ~4 h 15 m |

## Notas de armado
- **Caja trasera E1:** reemplaza a la puerta trasera D2. Va con 3 tornillos M3×14 a los anclajes de expansión del P2 (tuerca cautiva). Se imprime apoyada sobre el fondo, con soportes solo bajo la pestaña delantera.
- **Soporte en H:** va contra la cara inferior del piso 0, fijado con autoperforantes desde arriba (usar los agujeros de la H como plantilla). Se imprime con la cara lisa abajo.
- **Soporte del teléfono:** se atornilla en los 2 tornillos del costado de la caja (lado acompañante); la cama queda inclinada 12°.
- **Gripper:** ver `brazo/gripper/README_gripper.md` (variante A/B del soporte, acople con el horn del servo, tornillería).
- `carroceria/ENSAMBLE_completo.step` es el ensamble de la carrocería v6.

## Scripts
- `carroceria/rastrojero_chasis.py` (+ `ime_logo.py`): genera pisos, carrocería, puertas, A1 y A2.
- `cajas/caja_trasera.py` (+ `letras_rastrojero.py`): caja trasera E1. Necesita `carroceria/rastrojero_chasis.py` en el path de Python.
- `chasis_h/soporte_H_motores.py`: soporte en H (lee el STL del piso 0; cambiar `PISO_STL` a la ruta local).
- `brazo/eslabones/eslabones.py`: eslabones 1 y 2 (usa `logo/fiunlz_polys.json`).

## Pendiente de sumar
Base del brazo (torreta + caja del hombro).
