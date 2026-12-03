---
layout: default
title: Proyecto
nav_order: 1
---

# UR15 que obedece por voz: interacción humano-robot en RoboDK

**Proyecto final de Robótica · Universidad Iberoamericana Ciudad de México · Otoño 2026**  
**Autor:** Carlos Sebastián Ortega

Contenido:
- [1. Proyecto](#descripción-del-proyecto) (esta página): objetivo, requisitos y arquitectura
- [2. Interacción humano-robot]({{ '/01-interaccion-humano-robot/' | relative_url }}): escenario, comandos, seguridad y retroalimentación
- [3. Ambiente virtual]({{ '/02-ambiente-virtual/' | relative_url }}): cómo se construyó la escena en RoboDK, con visor 3D
- [4. Cinemática y control]({{ '/03-cinematica-control/' | relative_url }}): DH, cinemática directa, jacobiano, control cinemático y CI
- [5. Trayectorias: proceso de diseño con IA]({{ '/04-trayectorias-ia/' | relative_url }}): cómo se razonaron, verificaron y corrigieron
- [6. Código: Simulink]({{ '/05-simulink/' | relative_url }})
- [7. Código: control por voz en Python]({{ '/06-voz-python/' | relative_url }})
- [8. Ejecución, resultados y conclusiones]({{ '/07-resultados/' | relative_url }})

[![Escena final en RoboDK]({{ '/assets/img/robodk/escena-final.png' | relative_url }})]({{ '/assets/img/robodk/escena-final.png' | relative_url }})

**Figura 1:** Escena final en RoboDK: el UR15 con pinza sobre su pedestal, el escritorio con las frutas y la botella, y la persona con la mano extendida esperando el objeto.

---

## Descripción del proyecto

Un **UR15** simulado en **RoboDK** atiende a una persona que le habla **en ruso**. La persona pide una fruta y el robot la toma del escritorio y se la pone en la mano; le pide que tire lo que sostiene y el robot lo recoge de su mano y lo lleva al bote; le pide vodka y el robot, "borracho", le lleva la botella tambaleándose.

El tema central es la **interacción humano-robot (HRI)**: el robot trabaja junto a una persona, recibe órdenes por voz, le entrega y le quita objetos en la mano, y lo hace sin chocar con ella ni con el mobiliario.

| Voz (ruso) | Pronunciación | Qué hace el robot | Duración |
|:--|:--|:--|:--|
| банан | *banán* | Toma el plátano del escritorio y lo deja en la mano | 6.7 s |
| яблоко | *iábloka* | Igual, con la manzana | 6.7 s |
| апельсин | *apelsín* | Igual, con la naranja | 6.7 s |
| мусор | *músar* (basura) | Toma lo que la persona tiene en la mano (fruta o botella) y lo tira al bote | 7.9 s |
| водка | *vódka* | "Robot borracho": lleva la botella a la mano tambaleándose y con una espiral al final | 16.2 s |

## Requisitos de la entrega y dónde se cumplen

| Requisito | Cómo se cumple | Página |
|:--|:--|:--|
| Cinemática directa | Parámetros DH del UR15 y `cd_UR15.m`; el bloque *Cinemática directa UR15* de Simulink | [Cinemática]({{ '/03-cinematica-control/' | relative_url }}) |
| Control cinemático para llegar a un punto | Control con la pseudoinversa del jacobiano aumentado (posición + orientación) en Simulink | [Cinemática]({{ '/03-cinematica-control/' | relative_url }}), [Simulink]({{ '/05-simulink/' | relative_url }}) |
| Cinemática inversa geométrica con ≥ 2 orientaciones | `ci_UR15.m` con **R1** (pinza hacia abajo) y **R2** (pinza inclinada 45° hacia la mano) | [Cinemática]({{ '/03-cinematica-control/' | relative_url }}) |
| Planeación de trayectorias con ≥ 2 métodos (quíntico obligatorio) | **Polinomio quíntico** y **perfil trapezoidal LSPB**, seleccionables con `metodo` | [Trayectorias]({{ '/04-trayectorias-ia/' | relative_url }}) |
| Escenario de interacción humano-robot | Comandos de voz en ruso, entrega en la mano, retiro de la mano, holguras verificadas | [HRI]({{ '/01-interaccion-humano-robot/' | relative_url }}) |

## Arquitectura

Tres programas corren a la vez en la misma computadora y se comunican por archivos de texto y por la API de RoboDK:

```mermaid
flowchart TB
    P(["Persona<br/>(habla en ruso)"]) -->|micrófono| H
    subgraph PY["Python · hmi_voz.py"]
        H["HMI tkinter<br/>Vosk offline<br/>gramática cerrada"]
    end
    H -->|"comando_voz.txt<br/>(1–5)"| L
    L -->|"estado_matlab.txt<br/>(latido cada 1 s)"| H
    subgraph ML["MATLAB / Simulink · Cntr_Cin_UR15_RoboDk.slx"]
        L["leer_comando_voz.m"] --> T["Planificación de<br/>trayectorias<br/>(quíntico / LSPB)"]
        T -->|"xd, yd, zd<br/>+ derivadas"| C["Control cinemático<br/>dq = J⁺(ẋd − K·e)"]
        C --> I["Integrador<br/>q = ∫dq"]
        I --> FK["Cinemática directa"]
        FK -->|"x, y, z"| C
        I --> M["Mover robot<br/>RoboDK"]
        T -->|"estado de la pinza"| E["RoboDK_escena_UR15.m"]
    end
    M -->|"setJoints (API)"| R
    E -->|"dedos, frutas,<br/>setParent (API)"| R
    subgraph RD["RoboDK"]
        R["UR15 + pinza<br/>escritorio, persona,<br/>frutas, botella, bote"]
    end
```

**Figura 2:** Arquitectura del sistema. La HMI reconoce la palabra y deja un número en un archivo; Simulink lo lee, genera la trayectoria, cierra el lazo de control cinemático y mueve el robot y la escena en RoboDK.

| Componente | Archivo | Qué hace |
|:--|:--|:--|
| HMI de voz | `UR15_proyecto/hmi_voz.py` | Interfaz en ruso, reconocimiento con Vosk, diagnóstico del micrófono, envío del comando |
| Modelo de Simulink | `UR15_proyecto/Cntr_Cin_UR15_RoboDk.slx` | Trayectorias, control cinemático, integrador, cinemática directa y envío a RoboDK |
| Escena en RoboDK | `UR15_proyecto/crear_escenario_UR15.m` | Arma la estación con los modelos 3D de color |
| Estado de la escena | `UR15_proyecto/RoboDK_escena_UR15.m` | Abre y cierra los dedos, cuelga el objeto de la pinza, lo deja en la mano o en el bote |
| CI y trayectorias (demo aparte) | `UR15_proyecto/entrega_CI_UR15.m` | Los mismos comandos resueltos con cinemática inversa geométrica y dos orientaciones |

Todo el código está en la carpeta [`UR15_proyecto/`](https://github.com/sebastiux/proyectofinalrobotica/tree/main/UR15_proyecto) del repositorio.

{: .note }
> Gran parte del diseño y la depuración se hizo en conversación con un asistente de IA (Claude). La página [Trayectorias: proceso de diseño con IA]({{ '/04-trayectorias-ia/' | relative_url }}) documenta ese razonamiento: qué se propuso, cómo se verificó con simulación y qué se corrigió después de cada prueba en RoboDK.
