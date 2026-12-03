---
layout: default
title: Ejecución y resultados
nav_order: 8
---

# Ejecución, resultados y conclusiones

---

## 1) Cómo correr el proyecto

**Requisitos:** MATLAB/Simulink (probado en R2026a), RoboDK con la API de MATLAB, el UR15 de la biblioteca de RoboDK, Python 3 con `vosk` y `sounddevice`, y el modelo `vosk-model-small-ru-0.22`.

1. **Descarga** el repositorio y **descomprime** `UR15_proyecto/` en una carpeta local, fuera de OneDrive si es posible. Si se abre desde dentro del `.zip`, MATLAB trabaja en una carpeta temporal de solo lectura y no encuentra los modelos.
2. Abre **RoboDK** y carga el **UR15** desde la biblioteca.
3. En MATLAB, cámbiate a la carpeta del proyecto (`cd …/UR15_proyecto`), corre `clear all` y luego **`crear_escenario_UR15`**.
4. En una terminal, en la misma carpeta, corre **`python hmi_voz.py`**, elige el micrófono y presiona *Начать распознавание*.
5. Abre **`Cntr_Cin_UR15_RoboDk.slx`** y dale **Run**. En la HMI, el indicador de MATLAB se pone en verde.
6. Di **банан, яблоко, апельсин, мусор** o **водка**, o usa los botones.

**Reiniciar:** detén Simulink y corre `reset_ambiente_UR15`. Cada vez que arranca, Simulink también reinicia la escena.

**Demo de cinemática inversa:** con Simulink detenido, corre `entrega_CI_UR15` (los mismos comandos resueltos con CI geométrica, R1 y R2, quíntico o LSPB con `metodo`), o `ci_dos_orientaciones_UR15` (un punto con dos orientaciones).

## 2) Resultados

| Ciclo | Duración | Error máx. de seguimiento | Pico de velocidad articular | Holgura mín. eslabones ↔ persona* |
|:--|--:|--:|--:|--:|
| Entrega de fruta | 6.7 s | 6.5 mm | 55 % del límite | 10.9 cm |
| Basura | 7.9 s | 10.6 mm | 92 % del límite | 11.5 cm |
| Vodka (borracho) | 16.2 s | 4.0 mm | 37 % del límite | 13.9 cm |

\* Sobre el eje del eslabón; hay que restar unos 6 cm de radio. El detalle por objeto está en [Trayectorias]({{ '/04-trayectorias-ia/' | relative_url }}#resultados-finales).

- El robot entrega las tres frutas en la palma, recoge de la mano cualquier objeto (incluida la botella) y lo tira al bote, y hace el ciclo del borracho con tambaleo y espiral.
- La pinza se mantiene hacia abajo durante todo el ciclo y no pasa cerca de ninguna singularidad (|det Ja| ≥ 0.12).
- La simulación corre en tiempo real con la escena completa (unos 43 mil triángulos).
- La CI geométrica reproduce cada waypoint con error de cinemática directa ≈ 10⁻¹⁵, con dos orientaciones.

[![Escena final]({{ '/assets/img/robodk/escena-final.png' | relative_url }})]({{ '/assets/img/robodk/escena-final.png' | relative_url }})

**Figura 1:** Escena final en RoboDK.

## 3) Problemas de puesta en marcha y su solución

Además de los de trayectorias ([paso 4]({{ '/04-trayectorias-ia/' | relative_url }}#paso-4-iterar-con-cada-prueba-en-robodk)), hubo problemas de software que vale la pena documentar para quien repita el proyecto:

| Síntoma | Causa | Solución |
|:--|:--|:--|
| *Error sending data to the remote server* | Se perdió la conexión con RoboDK (un diálogo abierto o RoboDK reiniciado) | `RoboDK_moveRobot_UR15` reintenta y reconecta; si persiste, `clear all` y reiniciar RoboDK |
| Error de tiempo de muestreo en el bloque MATLAB Function | Los bloques con `persistent` y `coder.extrinsic` heredaban tiempo continuo | Reloj discreto (`DigitalClock` de 8 ms) |
| `udpport` no definido | Requiere el Instrument Control Toolbox | Comunicación por archivo de texto |
| *Undefined function RoboDK_escena_UR15* | MATLAB estaba en otra carpeta, o una copia vieja en `Documents\MATLAB` tapaba la del proyecto | El modelo agrega su carpeta al path al arrancar; revisar con `which -all` y borrar las copias viejas |
| *File doesn't exist …\Temp\…zip…* | El script se abrió desde dentro del `.zip` | Extraer la carpeta; `crear_escenario_UR15` ahora lo detecta y lo avisa |
| Modelos blancos, botella y bote invisibles | RoboDK no muestra texturas glTF y los materiales con transparencia salían invisibles | Modelos divididos en piezas de color ([Ambiente virtual]({{ '/02-ambiente-virtual/' | relative_url }}#23-color-de-texturas-a-piezas)) |
| Manga del antebrazo como una tira delgada | Giro de 180° en un solo hueso con skinning lineal | Giro repartido y cuaterniones duales ([Ambiente virtual]({{ '/02-ambiente-virtual/' | relative_url }}#problema-la-manga-del-antebrazo-se-estrangulaba)) |
| El micrófono de la laptop no daba señal | Tecla de silencio del micrófono | Diagnóstico de la HMI (*НЕТ СИГНАЛА*) |

[![Antebrazo antes de la corrección]({{ '/assets/img/robodk/problema-antebrazo.png' | relative_url }})]({{ '/assets/img/robodk/problema-antebrazo.png' | relative_url }})

**Figura 2:** Antes de la corrección del antebrazo: entre la manga y el puño se ve una tira delgada.

## 4) Conclusiones

- **La interacción por voz hace natural el escenario.** Con una gramática cerrada de cinco palabras, el reconocimiento offline en ruso es confiable y no necesita internet; la retroalimentación de la HMI (micrófono, MATLAB, comando en cola) fue clave para depurar en vivo.
- **El control cinemático con jacobiano aumentado** resolvió a la vez la posición y la orientación de la pinza. Con prealimentación de velocidad, el error se quedó en milímetros con ganancias bajas.
- **En HRI la geometría es lo primero.** Los choques con la persona y con el mobiliario no se resolvieron con ganancias ni tiempos, sino eligiendo la rama de la muñeca, el lugar del bote y el punto de agarre de la botella.
- **El polinomio quíntico** dio movimientos sin tirones, adecuados cerca de una persona; el **LSPB** queda como alternativa más directa, seleccionable con un parámetro.
- **Verificar con simulación antes de probar** ahorró iteraciones: cada propuesta se midió contra las mallas reales y los límites del UR15. Aun así, varios problemas solo se vieron en RoboDK, así que las dos herramientas se complementan.

## 5) Trabajo futuro

- Detección de colisiones en línea con RoboDK (`Collision`) como respaldo de la verificación previa.
- Velocidad adaptativa según la distancia a la persona, como en la norma ISO/TS 15066 para robots colaborativos.
- Confirmación hablada del robot (síntesis de voz en ruso) y comando de paro por voz (*стоп*).
- Pasar al UR15 real con `setRunMode` y `MoveJ`, ya previsto en `RoboDK_moveRobot_UR15.m`.
