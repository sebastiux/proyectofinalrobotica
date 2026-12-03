---
layout: default
title: Interacción humano-robot
nav_order: 2
---

# Interacción humano-robot (HRI)

Esta página describe el escenario desde el punto de vista de la persona: qué puede pedir, qué hace el robot, cómo sabe la persona que la entendieron y qué se hizo para que el robot trabaje cerca de ella sin chocar.

---

## 1) Escenario

Una persona está de pie junto a un escritorio, con la **mano derecha extendida y la palma hacia arriba**. El UR15 está sobre un pedestal al lado del escritorio. Sobre la cubierta hay un plátano, una manzana, una naranja y una botella de vodka. A la izquierda del robot, del lado de la persona, hay un bote de basura.

La persona **no toca la computadora**: le habla al robot en ruso.

[![Escena de interacción]({{ '/assets/img/robodk/escena-final.png' | relative_url }})]({{ '/assets/img/robodk/escena-final.png' | relative_url }})

**Figura 1:** El robot en HOME, la persona con la palma lista para recibir y los objetos sobre el escritorio.

[![Mapa de la escena]({{ '/assets/img/trayectorias/vista-superior.png' | relative_url }})]({{ '/assets/img/trayectorias/vista-superior.png' | relative_url }})

**Figura 2:** Vista superior con las posiciones reales usadas en el código (marco de la base del robot, en metros) y la trayectoria de la brida en cada modo. A la derecha, la versión anterior en la que la ruta a la basura atravesaba el mueble alto del escritorio (ver [proceso de diseño]({{ '/04-trayectorias-ia/' | relative_url }})).

| Elemento | Posición [m] (marco de la base) | Nota |
|:--|:--|:--|
| Base del UR15 | (0, 0, 0) | Sobre un pedestal de 0.75 m, a la altura de la cubierta |
| Plátano / manzana / naranja | (0.70, −0.06) · (0.85, −0.06) · (1.00, −0.06) | Sobre la cubierta |
| Botella | (0.68, 0.12) | Se toma del cuello, a 25.5 cm de altura |
| Palma de la persona | (0.75, 0.357, 0.299) | Superficie de la palma |
| Bote de basura | (0.10, 0.75), boca a −0.30 m | Del lado libre, sin cruzar el escritorio |

---

## 2) Comandos y comportamiento

| Voz | Comando | Ciclo del robot | Estados de la pinza |
|:--|:--:|:--|:--|
| банан / яблоко / апельсин | 1 / 2 / 3 | HOME → sobre la fruta → baja → **cierra** → sube → sobre la mano → baja → **abre** (la fruta queda en la palma) → sube → HOME | 1 → 2 → 3 |
| мусор | 4 | HOME → sobre la mano → baja → **cierra** (toma lo que tenga la persona) → sube → sobre el bote → baja → **abre** (cae al fondo) → sube → HOME | 5 → 2 → 4 |
| водка | 5 | HOME → sobre la botella (tambaleándose) → baja → **cierra** del cuello → sube → la lleva tambaleándose → **espiral** sobre la mano → baja → **abre** → sube → HOME (tambaleándose) | 1 → 2 → 3 |

| | |
|:--:|:--:|
| ![Animación de una entrega]({{ '/assets/img/trayectorias/anim-entrega-manzana.gif' | relative_url }}) | ![Animación del modo borracho]({{ '/assets/img/trayectorias/anim-vodka.gif' | relative_url }}) |
| Entrega de la manzana | Modo borracho: tambaleo y espiral |

**Figura 3:** Simulación del lazo de control (esquema de alambre del UR15 sobre las nubes de puntos de la persona y el escritorio). El punto de color marca la base del objeto y la línea negra el recorrido de la brida.

Reglas del escenario, programadas en `RoboDK_escena_UR15.m`:

- **Si la persona ya tiene algo en la mano** y pide otra fruta, primero lo "deja" a un lado del escritorio y luego recibe la nueva.
- **мусор sin nada en la mano** no hace nada: el robot pregunta a la escena qué tiene la persona (`RoboDK_escena_UR15(0, …)`) antes de moverse.
- **La botella también se puede tirar**: si la persona tiene la botella, мусор la toma de su mano y la tira.
- Si se pide una fruta que ya estaba en el bote, se **repone** en su lugar del escritorio antes de tomarla.

### Ciclo de una interacción

```mermaid
sequenceDiagram
    actor P as Persona
    participant H as HMI (Python)
    participant S as Simulink
    participant R as RoboDK
    P->>H: "яблоко"
    H->>H: Vosk reconoce con gramática cerrada
    H->>S: comando_voz.txt = 2
    H-->>P: ЯБЛОКО: "отправлено, ждём MATLAB…"
    S->>S: leer_comando_voz() → cmd = 2 (≤ 0.1 s)
    S->>R: estado 1: abre la pinza, repone la manzana
    loop cada 8 ms
        S->>S: trayectoria quíntica → control → integrador
        S->>R: setJoints(q) (≈ 50 Hz)
    end
    S->>R: estado 2: cierra la pinza, cuelga la manzana
    S->>R: estado 3: la manzana queda en la palma
    S-->>H: estado_matlab.txt (latido)
    H-->>P: comando atendido
```

**Figura 4:** Secuencia completa de una entrega. El robot no se mueve hasta que Simulink consume el comando; mientras se ejecuta un ciclo, los comandos nuevos esperan en el archivo.

### Estados de la pinza y del objeto

```mermaid
stateDiagram-v2
    [*] --> Libre: reset (estado −1)
    Libre --> Abierta: 1 entrega / 5 basura
    Abierta --> Sujetando: 2 cierra y cuelga el objeto de la pinza
    Sujetando --> EnLaMano: 3 suelta sobre la palma
    Sujetando --> EnElBote: 4 suelta sobre el bote
    EnLaMano --> Abierta: nuevo comando
    EnElBote --> Abierta: nuevo comando
```

**Figura 5:** Máquina de estados de la escena. Simulink calcula el estado a partir del tiempo dentro del ciclo y `RoboDK_escena_UR15` solo actúa cuando el estado cambia.

---

## 3) Seguridad: trabajar cerca de una persona

En HRI lo más importante es **no chocar con la persona**. Como RoboDK no detiene el robot en una colisión (solo la muestra), cada trayectoria se verificó antes en simulación contra las mallas reales de la persona y del escritorio.

| Medida | Por qué | Resultado |
|:--|:--|:--|
| Muñeca del lado del robot (rama σd = [−3π/2, π/2, π]) | Con la otra rama, el antebrazo terminaba dentro del brazo de la persona al entregar | Holgura del eje de los eslabones a la persona: de 0.1 cm a 11.6 cm |
| Bote del lado libre | La ruta anterior cruzaba el mueble alto del escritorio | Eslabones a ≥ 16 cm del escritorio en el modo basura |
| Botella tomada del cuello y aproximación alta (0.75 m) | Si se tomaba a media altura atravesaba la pinza; al tomarla más arriba, su base rozaba los dedos de la persona | Botella a ≥ 3 cm de la persona |
| Velocidad articular ≤ límite del UR15 | El UR15 permite 120°/s en base y hombro y 180°/s en el resto | Pico: 92 % del límite (basura), 55 % (entrega), 37 % (vodka) |
| Lejos de singularidades | Cerca de una singularidad la pseudoinversa da velocidades enormes | \|det J\| ≥ 0.12 en todos los ciclos |
| Aproximaciones verticales a la mano | El objeto baja recto a la palma y sube recto | 12 cm de aproximación sobre la mano |

[![Holguras y error]({{ '/assets/img/trayectorias/holguras-error.png' | relative_url }})]({{ '/assets/img/trayectorias/holguras-error.png' | relative_url }})

**Figura 6:** Holgura entre el eje de los eslabones y la persona (izquierda) y el escritorio (centro) durante cada ciclo; la línea roja es el radio aproximado del eslabón. A la derecha, el error de seguimiento del control cinemático.

[![Rama de la muñeca]({{ '/assets/img/trayectorias/rama-muneca.png' | relative_url }})]({{ '/assets/img/trayectorias/rama-muneca.png' | relative_url }})

**Figura 7:** La misma entrega con las dos ramas de la muñeca. A la izquierda, la muñeca queda del lado de la persona y el antebrazo la toca; a la derecha, la muñeca se pliega hacia el robot.

{: .warning }
> Las holguras se calcularon sobre el eje de cada eslabón, no sobre su superficie: hay que restarles el radio del eslabón (unos 6 cm). Es una simulación; con un UR15 real habría que añadir el modo colaborativo (límites de fuerza y velocidad del controlador) y un escáner de área.

---

## 4) Retroalimentación a la persona

La HMI está en ruso para que quien da las órdenes entienda lo que pasa sin leer español. Muestra en todo momento:

- **Модель Vosk:** si el modelo de voz cargó.
- **Микрофон:** qué micrófono se usa, su API (MME, WASAPI…) y canales.
- **MATLAB / Simulink:** si MATLAB está escuchando, con el latido que escribe `leer_comando_voz.m` cada segundo.
- **Последняя команда:** el último comando y si sigue "en cola" o ya se atendió.
- **Уровень звука:** barra de nivel del micrófono.
- **Что понимает модель:** transcripción libre en tiempo real, para ver qué está oyendo el modelo.

[![HMI en ruso]({{ '/assets/img/hmi/hmi-ruso.png' | relative_url }})]({{ '/assets/img/hmi/hmi-ruso.png' | relative_url }})

**Figura 8:** HMI en ruso durante una prueba del micrófono. El diagnóstico detectó *"НЕТ СИГНАЛА: микрофон выключен"* (sin señal: micrófono apagado): era la tecla de silencio del micrófono de la laptop.

Si el reconocimiento falla, los botones de colores (**БАНАН, ЯБЛОКО, АПЕЛЬСИН, МУСОР, ВОДКА**) mandan el mismo comando sin voz. El detalle del código está en [Control por voz en Python]({{ '/06-voz-python/' | relative_url }}).

---

## 5) El "robot borracho"

El comando водка muestra que la **forma** del movimiento también comunica algo a la persona: el robot hace la misma tarea, pero con un estilo distinto.

- **Tambaleo:** sobre la trayectoria nominal se suma una oscilación con varias frecuencias que no son múltiplos entre sí, para que no se vea periódica. Se multiplica por sin²(πτ), así que vale cero al salir y al llegar a cada punto.
- **Espiral:** antes de entregar, la botella da 1.5 vueltas sobre la mano cerrándose de 8 cm a 0, como quien apunta con dificultad.
- **Lento:** el ciclo dura 16.2 s contra 6.7 s de una entrega normal.

[![Espiral del borracho]({{ '/assets/img/trayectorias/espiral-borracho.png' | relative_url }})]({{ '/assets/img/trayectorias/espiral-borracho.png' | relative_url }})

**Figura 9:** Trayectoria del modo borracho: tambaleo de ida y espiral (rojo) que se cierra sobre la palma.
