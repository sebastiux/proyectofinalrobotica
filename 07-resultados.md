---
layout: default
title: Ejecución y resultados
nav_order: 8
math: true
---

# Ejecución, resultados y conclusiones

---

## 1. Procedimiento de ejecución

**Requisitos:**

- MATLAB/Simulink (validado en R2026a);
- RoboDK con su API para MATLAB y el modelo UR15 de su biblioteca;
- Python 3 con `vosk` y `sounddevice`;
- el modelo acústico `vosk-model-small-ru-0.22`.

1. Descargar el repositorio y extraer `UR15_proyecto/` en un directorio local, preferentemente fuera de carpetas sincronizadas. Si se ejecuta desde el archivo comprimido, MATLAB opera sobre un directorio temporal de solo lectura y no localiza los modelos.
2. Iniciar RoboDK y cargar el UR15 desde la biblioteca.
3. En MATLAB, cambiar al directorio del proyecto, ejecutar `clear all` y después `crear_escenario_UR15`.
4. Desde el mismo directorio, ejecutar `python hmi_voz.py`, seleccionar el micrófono e iniciar el reconocimiento.
5. Abrir `Cntr_Cin_UR15_RoboDk.slx` e iniciar la simulación. El indicador de MATLAB en la interfaz pasa a estado activo.
6. Emitir los comandos банан, яблоко, апельсин, мусор o водка.

**Restablecimiento:** detener la simulación y ejecutar `reset_ambiente_UR15`. El modelo de Simulink también restablece la escena al iniciar.

**Demostración de cinemática inversa:** con la simulación detenida, ejecutar:

- `entrega_CI_UR15`: los mismos ciclos, resueltos con cinemática inversa geométrica, orientaciones R1 y R2, y perfil quíntico o LSPB según `metodo`;
- `ci_dos_orientaciones_UR15`: un punto resuelto con dos orientaciones.

## 2. Resultados

**Tabla 1.** Resumen de desempeño por tipo de ciclo.

| Ciclo | Duración | Error máximo de seguimiento | Pico de velocidad articular | Distancia mínima eslabones–operador* |
|:--|--:|--:|--:|--:|
| Entrega | 10.1 s | 4.0 mm | 36 % del límite | 10.9 cm |
| Retirada | 11.9 s | 6.5 mm | 61 % del límite | 11.6 cm |
| Trayectoria perturbada | 20.4 s | 3.0 mm | 29 % del límite | 13.9 cm |

\* Medida sobre el eje del eslabón (radio ≈ 6 cm). El desglose por objeto se presenta en la [Tabla 4 de Trayectorias]({{ '/04-trayectorias-ia/' | relative_url }}#6-resultados).

- **Tareas completadas.** El sistema completa las tres tareas: entrega de cada fruta en la palma, retirada de cualquier objeto sostenido (incluida la botella) con depósito en el contenedor, y entrega de la botella con trayectoria perturbada y aproximación en espiral.
- **Orientación y singularidades.** El eje de aproximación permanece vertical durante todo el ciclo, y la manipulabilidad satisface $$\lvert\det J_a\rvert\ge0.12$$.
- **Desempeño temporal.** La simulación se ejecuta en tiempo real con la escena completa (≈ 43 400 triángulos).
- **Cinemática inversa.** La solución geométrica reproduce cada punto de paso con error de cinemática directa del orden de $$10^{-15}$$, para ambas orientaciones. En Simulink, el bloque *Cinemática inversa UR15* resuelve la CI geométrica con R1 y R2 y la compara con la CI diferencial del control: 0° en HOME y alrededor de 1° durante el movimiento.
- **Reposo.** En reposo en HOME, los Scopes de Simulink registran errores de posición del orden de $$10^{-15}$$ m (véase [Simulink]({{ '/05-simulink/' | relative_url }}#8-gráficas-de-simulink)).

[![Escena final]({{ '/assets/img/robodk/escena-final.png' | relative_url }})]({{ '/assets/img/robodk/escena-final.png' | relative_url }})

**Figura 1.** Estación final en RoboDK.

<video controls preload="metadata" playsinline poster="{{ '/assets/video/demo-ur15-hri-poster.jpg' | relative_url }}" style="display:block;margin:0 auto;max-width:360px;width:100%;border-radius:8px;">
  <source src="{{ '/assets/video/demo-ur15-hri.mp4' | relative_url }}" type="video/mp4">
  Tu navegador no reproduce video HTML5. <a href="{{ '/assets/video/demo-ur15-hri.mp4' | relative_url }}">Descargar el video</a>.
</video>

**Video 1.** Demostración del sistema en ejecución (46 s), grabada durante una prueba en RoboDK.

## 3. Incidencias de integración

Además de las iteraciones de diseño de trayectorias ([sección 4 de Trayectorias]({{ '/04-trayectorias-ia/' | relative_url }}#4-iteración-guiada-por-pruebas-en-robodk)), se registraron las siguientes incidencias de integración de software.

**Tabla 2.** Incidencias de integración, causas y soluciones.

| Síntoma | Causa | Solución |
|:--|:--|:--|
| *Error sending data to the remote server* | Pérdida de la conexión con RoboDK (diálogo modal abierto o reinicio del simulador) | Reintento con reconexión en `RoboDK_moveRobot_UR15`; en su defecto, `clear all` y reinicio de RoboDK |
| Error de tiempo de muestreo en bloques MATLAB Function | Bloques con variables `persistent` y llamadas `coder.extrinsic` con tiempo de muestreo continuo heredado | Reloj discreto (`DigitalClock`, 8 ms) |
| `udpport` no definido | Dependencia del Instrument Control Toolbox | Comunicación por archivo |
| *Undefined function RoboDK_escena_UR15* | Directorio de trabajo distinto al del modelo, o una copia obsoleta con precedencia en el path | Inclusión automática del directorio del modelo en el path al iniciar; diagnóstico con `which -all` |
| *File doesn't exist …\Temp\…zip…* | Ejecución desde el archivo comprimido | Extracción previa; `crear_escenario_UR15` detecta la condición y la notifica |
| Modelos sin color; botella y contenedor invisibles | RoboDK no representa texturas glTF y descarta materiales con transparencia | Segmentación cromática ([Ambiente virtual]({{ '/02-ambiente-virtual/' | relative_url }}#23-segmentación-cromática)) |
| Colapso volumétrico de la manga | Torsión de 180° en un solo hueso con LBS | Torsión distribuida y DQS ([Ambiente virtual]({{ '/02-ambiente-virtual/' | relative_url }}#corrección-del-colapso-volumétrico-del-antebrazo)) |
| Ausencia de señal de audio | Micrófono silenciado por hardware | Diagnóstico de la interfaz (*НЕТ СИГНАЛА*) |

[![Antebrazo antes de la corrección]({{ '/assets/img/robodk/problema-antebrazo.png' | relative_url }})]({{ '/assets/img/robodk/problema-antebrazo.png' | relative_url }})

**Figura 2.** Estado previo a la corrección del antebrazo: estrechamiento de la malla entre la manga y el puño.

## 4. Conclusiones

1. **Interfaz de voz.** Una gramática cerrada de cinco palabras permite un reconocimiento local robusto en ruso sin conexión a la red. La retroalimentación del estado del sistema (micrófono, modelo de control, cola de comandos) resultó determinante para el diagnóstico en operación.
2. **Control cinemático.** El control de velocidad resuelto con jacobiano aumentado satisface simultáneamente la referencia de posición y la restricción de orientación. Con prealimentación de velocidad, el error de seguimiento se mantiene en el orden de milímetros con ganancias unitarias.
3. **Seguridad en HRI.** Las interferencias con el operador y el mobiliario se resolvieron mediante decisiones geométricas (rama de la muñeca, ubicación del contenedor, punto de sujeción), no mediante la sintonía de ganancias o duraciones.
4. **Planeación de trayectorias.** El perfil quíntico produce movimientos con aceleración continua, adecuados en proximidad de personas; el perfil LSPB se conserva como alternativa seleccionable.
5. **Metodología.** La verificación numérica previa, realizada con asistencia de un modelo de lenguaje [Anthropic, 2026], contra las mallas reales y los límites del fabricante redujo el número de iteraciones en el simulador. No obstante, algunos defectos solo se manifestaron en la validación gráfica, lo que confirma la complementariedad de ambos enfoques.

## 5. Trabajo futuro

- Detección de colisiones en línea mediante la API de RoboDK, como respaldo de la verificación previa.
- Modulación de la velocidad en función de la distancia al operador, conforme a ISO/TS 15066 (*speed and separation monitoring*).
- Confirmación verbal mediante síntesis de voz y un comando de paro (*стоп*) con prioridad.
- Ejecución sobre un UR15 físico mediante `setRunMode` y `MoveJ`, ya contemplada en `RoboDK_moveRobot_UR15.m`.

## Referencias

1. B. Siciliano, L. Sciavicco, L. Villani y G. Oriolo, *Robotics: Modelling, Planning and Control*. Londres: Springer, 2009.
2. M. W. Spong, S. Hutchinson y M. Vidyasagar, *Robot Modeling and Control*. Hoboken, NJ: Wiley, 2006.
3. J. J. Craig, *Introduction to Robotics: Mechanics and Control*, 3.ª ed. Upper Saddle River, NJ: Pearson, 2005.
4. D. E. Whitney, "Resolved motion rate control of manipulators and human prostheses," *IEEE Transactions on Man-Machine Systems*, vol. 10, n.º 2, pp. 47–53, 1969.
5. L. Kavan, S. Collins, J. Žára y C. O'Sullivan, "Skinning with dual quaternions," en *Proc. ACM SIGGRAPH Symposium on Interactive 3D Graphics and Games (I3D)*, 2007, pp. 39–46.
6. M. Garland y P. S. Heckbert, "Surface simplification using quadric error metrics," en *Proc. ACM SIGGRAPH*, 1997, pp. 209–216.
7. ISO/TS 15066:2016, *Robots and robotic devices — Collaborative robots*. Ginebra: ISO, 2016.
8. Universal Robots, "DH parameters for calculations of kinematics and dynamics," Universal Robots Support.
9. Alpha Cephei, *Vosk Speech Recognition Toolkit*. [En línea]. Disponible: https://alphacephei.com/vosk/
10. RoboDK, *RoboDK API for MATLAB*. [En línea]. Disponible: https://robodk.com/doc/en/RoboDK-API.html
11. Anthropic, *Claude Opus 5.5* [Modelo de lenguaje de gran escala], 2026. Empleado como asistente en el diseño y la verificación numérica de trayectorias, la depuración del sistema, el procesamiento de los modelos 3D y la redacción de esta documentación, nov.–dic. 2026. [En línea]. Disponible: https://www.anthropic.com/claude
