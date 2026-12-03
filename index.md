---
layout: default
title: Proyecto
nav_order: 1
---

# Interacción humano-robot mediante comandos de voz para un manipulador UR15 simulado en RoboDK con control cinemático en MATLAB/Simulink

**Autor:** Carlos Ortega  
**Materia:** Control Avanzado y Robótica · Universidad Iberoamericana Ciudad de México · Otoño 2026

Contenido:
- [1. Proyecto](#resumen) (esta página): resumen, objetivos y arquitectura
- [2. Interacción humano-robot]({{ '/01-interaccion-humano-robot/' | relative_url }}): escenario, protocolo de interacción y seguridad
- [3. Ambiente virtual]({{ '/02-ambiente-virtual/' | relative_url }}): construcción de la escena en RoboDK
- [4. Cinemática y control]({{ '/03-cinematica-control/' | relative_url }}): modelo cinemático, control y cinemática inversa
- [5. Trayectorias: proceso de diseño con IA]({{ '/04-trayectorias-ia/' | relative_url }}): metodología de diseño y verificación
- [6. Código: Simulink]({{ '/05-simulink/' | relative_url }})
- [7. Código: control por voz en Python]({{ '/06-voz-python/' | relative_url }})
- [8. Ejecución, resultados y conclusiones]({{ '/07-resultados/' | relative_url }})

---

## Resumen

Se presenta un sistema de interacción humano-robot (HRI) en el que un manipulador colaborativo **UR15**, simulado en **RoboDK**, atiende órdenes verbales en **ruso** emitidas por un operador humano. El reconocimiento de voz se realiza localmente con **Vosk** sobre una gramática cerrada de cinco palabras. El control del manipulador se implementa en **MATLAB/Simulink** mediante un esquema de control cinemático en velocidad, basado en la pseudoinversa de un jacobiano aumentado con restricciones de orientación. Las trayectorias cartesianas se generan por interpolación entre puntos de paso con escalamiento temporal **quíntico** o **trapezoidal (LSPB)**.

El sistema ejecuta tres tareas colaborativas:

- la entrega de un objeto en la mano del operador;
- la retirada del objeto que el operador sostiene y su depósito en un contenedor;
- una trayectoria deliberadamente perturbada (modo "borracho"), que demuestra la expresividad del movimiento.

Todas las trayectorias se verificaron en simulación contra las mallas geométricas del operador y del mobiliario antes de su ejecución. En todos los ciclos se obtuvo:

- un error de seguimiento máximo de 6.5 mm;
- velocidades articulares por debajo del 61 % de los límites del fabricante;
- una distancia mínima de 10.9 cm entre el eje de los eslabones y el operador.

**Palabras clave:** interacción humano-robot, control cinemático, jacobiano aumentado, planeación de trayectorias, polinomio quíntico, reconocimiento de voz, UR15, RoboDK.

[![Escena final en RoboDK]({{ '/assets/img/robodk/escena-final.png' | relative_url }})]({{ '/assets/img/robodk/escena-final.png' | relative_url }})

**Figura 1.** Estación simulada: manipulador UR15 con pinza sobre pedestal, superficie de trabajo con los objetos manipulables (plátano, manzana, naranja y botella) y operador humano con la mano en posición de recepción.

<video controls preload="metadata" playsinline poster="{{ '/assets/video/demo-ur15-hri-poster.jpg' | relative_url }}" style="display:block;margin:0 auto;max-width:360px;width:100%;border-radius:8px;">
  <source src="{{ '/assets/video/demo-ur15-hri.mp4' | relative_url }}" type="video/mp4">
  Tu navegador no reproduce video HTML5. <a href="{{ '/assets/video/demo-ur15-hri.mp4' | relative_url }}">Descargar el video</a>.
</video>

**Video 1.** Ejecución del sistema en RoboDK (46 s): el manipulador atiende los comandos de voz, entrega los objetos en la mano del operador y deposita en el contenedor el objeto retirado.

---

## 1. Introducción

Los robots colaborativos comparten el espacio de trabajo con personas, lo que exige interfaces de comando naturales y garantías geométricas de no colisión. La voz es un canal de comando adecuado cuando el operador tiene las manos ocupadas o no tiene acceso a una consola. Sin embargo, su uso exige confirmar al operador que la orden fue recibida y ejecutada.

En este trabajo se integra una cadena completa, desde la palabra hablada hasta el movimiento del manipulador, sobre un escenario de entrega y retirada de objetos en la mano del operador. Se pone énfasis en tres aspectos de la interacción:

1. **comunicación bidireccional:** el operador recibe confirmación del estado del sistema;
2. **seguridad geométrica:** las holguras se verifican contra el modelo del operador;
3. **legibilidad del movimiento:** el estilo de la trayectoria comunica la naturaleza de la tarea.

### 1.1 Objetivos y requisitos

| Requisito | Implementación | Sección |
|:--|:--|:--|
| Cinemática directa | Convención de Denavit–Hartenberg estándar con los parámetros del UR15 (`cd_UR15.m` y bloque de Simulink) | [Cinemática]({{ '/03-cinematica-control/' | relative_url }}) |
| Control cinemático a un punto en el espacio | Ley de control en velocidad con pseudoinversa del jacobiano aumentado y prealimentación | [Cinemática]({{ '/03-cinematica-control/' | relative_url }}), [Simulink]({{ '/05-simulink/' | relative_url }}) |
| Cinemática inversa geométrica con al menos dos orientaciones | Solución analítica `ci_UR15.m` evaluada con **R1** (eje de aproximación vertical) y **R2** (inclinado 45°); implementada también dentro de Simulink en el bloque *Cinemática inversa UR15*, que la compara con la CI diferencial del control | [Cinemática]({{ '/03-cinematica-control/' | relative_url }}) |
| Planeación de trayectorias con al menos dos métodos (quíntico obligatorio) | Escalamiento temporal **quíntico** y **trapezoidal LSPB**, seleccionables | [Trayectorias]({{ '/04-trayectorias-ia/' | relative_url }}) |
| Escenario de interacción humano-robot | Comandos de voz, entrega y retirada en la mano del operador, verificación de holguras | [HRI]({{ '/01-interaccion-humano-robot/' | relative_url }}) |

### 1.2 Vocabulario de comandos

| Comando (ruso) | Transliteración | Tarea | Duración del ciclo |
|:--|:--|:--|--:|
| банан | *banán* | Entrega del plátano en la mano del operador | 10.1 s |
| яблоко | *iábloka* | Entrega de la manzana | 10.1 s |
| апельсин | *apelsín* | Entrega de la naranja | 10.1 s |
| мусор | *músar* ("basura") | Retirada del objeto sostenido por el operador y depósito en el contenedor | 11.9 s |
| водка | *vódka* | Entrega de la botella con trayectoria perturbada y aproximación en espiral | 20.4 s |

---

## 2. Arquitectura del sistema

El sistema consta de tres procesos concurrentes en la misma estación de trabajo:

- la interfaz de voz en Python;
- el modelo de control en Simulink;
- el simulador RoboDK.

La interfaz y Simulink se comunican mediante archivos de texto con escritura atómica. Simulink actúa sobre RoboDK a través de su API.

```mermaid
flowchart TB
    P(["Operador<br/>(comando verbal)"]) -->|micrófono| H
    subgraph PY["Python · hmi_voz.py"]
        H["HMI tkinter<br/>Vosk offline<br/>gramática cerrada"]
    end
    H -->|"comando_voz.txt<br/>(1–5)"| L
    L -->|"estado_matlab.txt<br/>(latido, 1 Hz)"| H
    subgraph ML["MATLAB / Simulink · Cntr_Cin_UR15_RoboDk.slx"]
        L["leer_comando_voz.m"] --> T["Planificación de<br/>trayectorias<br/>(quíntico / LSPB)"]
        T -->|"Xd, Ẋd"| C["Control cinemático<br/>q̇ = Ja⁺(Ẋd − K·e)"]
        C --> I["Integrador<br/>q = ∫q̇ dt"]
        I --> FK["Cinemática directa"]
        FK -->|"X"| C
        I --> M["Envío a RoboDK"]
        T -->|"estado de la pinza"| E["RoboDK_escena_UR15.m"]
    end
    M -->|"setJoints (API)"| R
    E -->|"pinza y objetos (API)"| R
    subgraph RD["RoboDK"]
        R["UR15 + pinza<br/>escritorio, operador,<br/>objetos, contenedor"]
    end
```

**Figura 2.** Arquitectura del sistema y flujo de información desde el comando verbal hasta el movimiento del manipulador.

| Componente | Archivo | Función |
|:--|:--|:--|
| Interfaz de voz | `UR15_proyecto/hmi_voz.py` | Captura de audio, reconocimiento, diagnóstico del micrófono y emisión del comando |
| Modelo de control | `UR15_proyecto/Cntr_Cin_UR15_RoboDk.slx` | Generación de trayectorias, control cinemático, integración y cinemática directa |
| Construcción de la escena | `UR15_proyecto/crear_escenario_UR15.m` | Ensamble programático de la estación en RoboDK |
| Gestión de la escena | `UR15_proyecto/RoboDK_escena_UR15.m` | Máquina de estados de la pinza y de los objetos manipulados |
| Demostración de cinemática inversa | `UR15_proyecto/entrega_CI_UR15.m` | Los mismos ciclos resueltos con cinemática inversa geométrica y dos orientaciones |

El código fuente completo se encuentra en el directorio [`UR15_proyecto/`](https://github.com/sebastiux/proyectofinalrobotica/tree/main/UR15_proyecto) del repositorio.

## 3. Organización del documento

- La sección **Interacción humano-robot** describe el escenario, el protocolo de interacción y las medidas de seguridad.
- La sección **Ambiente virtual** expone el procedimiento de construcción de la escena.
- La sección **Cinemática y control** presenta el modelo matemático.
- La sección **Trayectorias** detalla la metodología de diseño y verificación, asistida por un modelo de lenguaje.
- Las secciones de **código** documentan la implementación.
- La última sección reporta los **resultados y conclusiones**.

{: .note }
> El diseño de las trayectorias y la depuración del sistema se realizaron con apoyo de un modelo de lenguaje, Claude Opus 5.5 [Anthropic, 2026]. La sección [Trayectorias: proceso de diseño con IA]({{ '/04-trayectorias-ia/' | relative_url }}) documenta esa metodología, incluidas las hipótesis formuladas, su verificación numérica y las correcciones derivadas de cada prueba en el simulador.
