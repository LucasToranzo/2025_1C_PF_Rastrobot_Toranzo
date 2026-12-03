# Gripper – Rastrobot (Robotito)

Pinza de dos dedos con engranajes, montada en el extremo del eslabón 2 del brazo. La mueve un servo S3003 (~3 kg·cm).

![Vista del gripper](vista_gripper.png)

## Contenido

| Pieza | STL (listo para imprimir) | STEP (editable) |
|---|---|---|
| Soporte del servo, variante A | `STL/Gripper_Soporte_A.stl` | `STEP/Gripper_Soporte_A.step` |
| Soporte del servo, variante B | `STL/Gripper_Soporte_B.stl` | `STEP/Gripper_Soporte_B.step` |
| Dedo motriz (va al eje del servo) | `STL/Gripper_Dedo_Motriz.stl` | `STEP/Gripper_Dedo_Motriz.step` |
| Dedo loco (gira libre sobre el buje del soporte) | `STL/Gripper_Dedo_Loco.stl` | `STEP/Gripper_Dedo_Loco.step` |

- Los **STL** ya están orientados para imprimir. Los **STEP** están en la posición de armado.
- Se imprime **una sola** variante del soporte, A o B, según hacia qué lado del eslabón tienen que quedar los engranajes (ver más abajo).

## ⚠️ Acople del dedo motriz al eje del servo

**El modelo no tiene el estriado del eje del servo.** Un estriado impreso en 3D queda con mucho juego y la pinza pierde pasos: el servo gira y el dedo no lo acompaña. Por eso el dedo motriz se acopla al eje **con el horn (acople) que viene con el servo**, de una de estas dos formas:

1. **Atornillando el horn completo** sobre la zona de acople del dedo motriz. El horn va de la cara de la que sobresale la mandíbula. Se marcan sus agujeros, se perfora y se fija con los tornillitos que trae el servo. El tornillo central entra por el rebaje del otro lado y sujeta el conjunto al eje.
2. **Cortando las aletas del horn** y dejando solo el cubo central con el estriado. Se agranda el agujero central del dedo motriz al diámetro de ese cubo y se lo suelda con calor (soldador o pistola de calor), centrado y a escuadra con el engranaje.

Con cualquiera de las dos opciones, el estriado que engancha en el eje es el original del servo, inyectado y sin juego.

## Variante del soporte (A o B)

Los engranajes tienen que quedar del lado del suelo. Mirando el logo del eslabón 2 en posición de lectura:

- **Soporte_A:** los engranajes quedan hacia el borde de arriba de las letras.
- **Soporte_B:** los engranajes quedan hacia el borde de abajo de las letras.

## Armado

1. **Soporte al eslabón 2:** 2 bulones M3x30, con arandela y tuerca del lado del logo. Usan los 2 agujeros del eslabón, a 11 mm de la punta y a ±13,5 mm del eje.
2. **Servo:** entra deslizando de frente, por debajo del brazo del engranaje loco. Se sujeta por las pestañas con 4 tornillos M3x16 y tuercas.
3. **Dedo loco:** va sobre el buje de Ø6 del soporte, con un tornillo M3x12 autorroscante y una arandela grande arriba. La arandela tiene que apoyar en el buje, no en el engranaje, para que el dedo gire libre.
4. **Dedo motriz:** se acopla con el horn, como se explica arriba. Se monta con los dos dedos cerrados y tocándose.
5. **Recorrido del servo:** el cerrado es el ángulo del montaje y abre hasta unos 45° desde ahí. No llevar el servo a sus topes mecánicos.

## Impresión

PLA o PETG, capa de 0,2 mm, 4 paredes y 30–40 % de relleno gyroid.

- **Soporte:** con la boca de la copa contra la cama. Lleva soporte solo en el buje de Ø6 del engranaje loco y brim de 5 mm.
- **Dedos:** con la cara superior del engranaje contra la cama. No necesitan soportes.

Engranajes: módulo 1,5, 20 dientes, ángulo de presión 20°, distancia entre centros 30,3 mm.
