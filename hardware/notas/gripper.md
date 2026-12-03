# Gripper Eslabón 2

## v3 (2026-11-19), soporte girado 90°: la propuesta actual
- Problema de la v2: el eje del servo era perpendicular a la cara ancha del eslabón, así que las pinzas cerraban dentro del plano del brazo (de arriba abajo). Con el eslabón 2 casi horizontal (piezas lejanas), la pinza de abajo choca con la camilla.
- Opciones evaluadas (inclinación de la línea de cierre respecto de la horizontal):
  - Actual (0°): 90° con el eslabón horizontal y 45° con el eslabón a 45°.
  - 45°: 45° y 30° en esos mismos casos.
  - 90°: siempre 0°, sin importar el alcance. **Elegida.**
- Eje del servo paralelo al ancho del eslabón (40 mm). Las pinzas abren y cierran perpendicular al plano del brazo, o sea de costado.
- Pinzas: las mismas de la v2, sin cambios.
- Copa de 18 mm en 3 caras. La cara del logo queda abierta desde 5,5 mm (la "Z" empieza a 6,6 mm de la punta). Usa los mismos agujeros del eslabón (x = 11 mm, ±13,5): un M3x30 entra por la cara cerrada y lleva arandela y tuerca sobre la cara del logo, al costado de la letra.
- Dos variantes según hacia qué borde del eslabón apunta el eje (los engranajes deben quedar del lado del suelo):
  - Soporte_A: engranajes hacia el borde de arriba de las letras de UNLZ (leyendo el logo derecho).
  - Soporte_B: engranajes hacia el borde de abajo de las letras.
- Sin interferencias verificadas en 3D (0–45°), también contra el logo.

## v2 (2026-11-13)
Servo acostado contra el extremo, eje perpendicular a la cara ancha del eslabón. Dedos con panza de 8 mm por lado y almohadillas estriadas. Los dedos se imprimen dados vuelta: la cara de la que sobresale la mandíbula va contra el horn. El rebaje de Ø6,8 es para la cabeza del tornillo central y va arriba.

## v1 (descartada)
Placa con el servo colgando y dedos rectos.
