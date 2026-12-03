# Proyecto UR15 — entrega de frutas por voz (RoboDK + MATLAB/Simulink + Python)

El robot toma una fruta de la mesa (plátano, manzana o naranja) y la entrega en la mano de una persona
que está en el extremo del escritorio.

| Voz (ruso) | Qué hace |
|---|---|
| банан / яблоко / апельсин | Toma esa fruta de la mesa y la deja en la mano |
| мусор (basura) | Toma lo que tiene la persona en la mano (fruta o botella) y lo tira al bote, sin cruzar el escritorio (7.9 s) |
| водка | "Robot borracho": toma la botella de vodka y se la lleva a la mano tambaleándose y con una espiral antes de entregarla (16.2 s) |

## Qué cubre cada archivo
| Punto del proyecto | Archivo |
|---|---|
| 1. Cinemática directa | `cd_UR15.m`, bloque *Cinemática directa UR15* del Simulink |
| 2. Control cinemático | `Cntr_Cin_UR15_RoboDk.slx` (posición + orientación, entrega por voz) |
| 3. CI geométrica, 2 orientaciones | `ci_UR15.m`, `ci_dos_orientaciones_UR15.m`, `entrega_CI_UR15.m` (R1 hacia abajo para tomar, R2 inclinada 45° para entregar). En Simulink, el bloque **Cinemática inversa UR15** contiene el código de la CI geométrica y su Display muestra: fila 1 = CI geométrica con R1, fila 2 = CI geométrica con R2, fila 3 = CI diferencial (integrador del control) y su diferencia con la geométrica |
| Trayectorias: quíntico + trapezoidal | `quintico.m`, `trapezoidal.m` (script) y bloque de trayectorias (Simulink) |
| Escenario | `crear_escenario_UR15.m` + `mesa.stl`, `pedestal.stl`, carpeta `modelos/` |
| Escena en RoboDK (pinza, frutas, entrega) | `RoboDK_escena_UR15.m` |
| Voz + HMI | `hmi_voz.py` → `comando_voz.txt` → `leer_comando_voz.m` |
| Reset | `reset_ambiente_UR15.m` |

## Modelos 3D (`modelos/`)
- Modelos de Sketchfab que bajaste (créditos y licencias en `modelos/CREDITOS.txt`), convertidos a mm y Z arriba:
  escritorio, persona (brazo derecho reposado con la palma hacia arriba), bote, plátano, manzana (reducida a 3k triángulos), naranja y botella de vodka.
- RoboDK no muestra las texturas de los `.glb`, así que cada modelo viene **dividido en piezas por color**
  (colores tomados de su textura) en `<modelo>_N.stl`. La lista de piezas y colores está en `partes.json`.
- `pinza_cuerpo.stl` y `pinza_dedo.stl`: generados por código.

## Una sola vez
1. RoboDK abierto con el UR15 → `crear_escenario_UR15` → guarda la estación.
2. `actualizar_modelo_UR15` (tiempo real; el bloque ya es discreto por el Digital Clock).
3. `pip install vosk sounddevice` y copia `vosk-model-small-ru-0.22` a esta carpeta.

## Demo A — Simulink (control cinemático): entrega 10.1 s, basura 11.9 s, vodka 20.4 s
1. `python hmi_voz.py` → elige micrófono → **Проверить вход** → **Начать распознавание**.
2. MATLAB: `reset_ambiente_UR15` y Run. Espera "MATLAB / Simulink" en verde en la HMI.
3. Di банан / яблоко / апельсин / мусор / водка (o usa los botones).
- `metodo = 1` quíntico o `2` trapezoidal dentro del bloque de trayectorias.

## Demo B — Cinemática inversa + trayectorias (los mismos 5 comandos)
1. Detén el Simulink. `entrega_CI_UR15` (`metodo = 1` o `2`).
2. Pide la fruta desde la HMI. Imprime la tabla de CI (error de CD) y grafica q, dq, ddq y la trayectoria 3D.

## Reset del ambiente
Corre `reset_ambiente_UR15` antes de cada demo, al cambiar entre Simulink y el script,
o después de un Stop, Ctrl+C o error. Detiene el Simulink, borra estados guardados,
regresa las frutas a la mesa, abre la pinza, borra el comando pendiente y manda el robot a HOME.
Si falta algo en RoboDK, corre `crear_escenario_UR15` primero.
