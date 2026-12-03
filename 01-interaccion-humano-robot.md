---
layout: default
title: Interacción humano-robot
nav_order: 2
---

# Interacción humano-robot

Esta sección formaliza el escenario de interacción:

- la disposición espacial de la estación;
- el conjunto de tareas y su descomposición en estados;
- el protocolo de comunicación con el operador;
- las medidas adoptadas para garantizar la separación geométrica entre el manipulador y la persona.

---

## 1. Descripción del escenario

El operador permanece de pie junto a la superficie de trabajo, con el antebrazo derecho extendido y la palma en posición supina como superficie de recepción. El manipulador se monta sobre un pedestal de 0.75 m, a la altura de la cubierta. Sobre la cubierta se disponen tres frutas y una botella; el contenedor de desechos se ubica en la región libre adyacente a la base del robot, del lado del operador.

El operador no interactúa con ningún dispositivo de entrada: toda orden se emite verbalmente.

[![Escena de interacción]({{ '/assets/img/robodk/escena-final.png' | relative_url }})]({{ '/assets/img/robodk/escena-final.png' | relative_url }})

**Figura 1.** Configuración inicial: manipulador en la postura de referencia (HOME), operador en posición de recepción y objetos sobre la superficie de trabajo.

[![Mapa de la escena]({{ '/assets/img/trayectorias/vista-superior.png' | relative_url }})]({{ '/assets/img/trayectorias/vista-superior.png' | relative_url }})

**Figura 2.** Vista superior de la estación en el marco de la base del robot [m], con la trayectoria de la brida en cada tarea (izquierda). A la derecha, la configuración preliminar, en la que la ruta hacia el contenedor intersecaba el mueble alto del escritorio (véase la [metodología de diseño]({{ '/04-trayectorias-ia/' | relative_url }})).

**Tabla 1.** Coordenadas de los elementos de la escena en el marco de la base del robot.

| Elemento | Posición [m] | Observaciones |
|:--|:--|:--|
| Base del UR15 | (0, 0, 0) | Pedestal de 0.75 m, a la altura de la cubierta |
| Plátano, manzana, naranja | (0.70, −0.06), (0.85, −0.06), (1.00, −0.06) | Sobre la cubierta |
| Botella | (0.68, 0.12) | Punto de sujeción en el cuello, a 0.255 m de su base |
| Palma del operador | (0.75, 0.357, 0.299) | Superficie de apoyo del objeto entregado |
| Contenedor | (0.10, 0.75); boca a −0.30 m | Región libre, sin obstáculos intermedios |

---

## 2. Tareas y lógica de interacción

**Tabla 2.** Descomposición de cada tarea en fases y transiciones del estado de la pinza.

| Comando | Código | Secuencia de fases | Estados de la pinza |
|:--|:--:|:--|:--|
| банан / яблоко / апельсин | 1 / 2 / 3 | HOME → aproximación al objeto → descenso → **sujeción** → ascenso → aproximación a la mano → descenso → **liberación** → ascenso → HOME | 1 → 2 → 3 |
| мусор | 4 | HOME → aproximación a la mano → descenso → **sujeción** → ascenso → aproximación al contenedor → descenso → **liberación** → ascenso → HOME | 5 → 2 → 4 |
| водка | 5 | HOME → aproximación perturbada a la botella → descenso → **sujeción por el cuello** → ascenso → traslado perturbado → **aproximación en espiral** → descenso → **liberación** → ascenso → HOME | 1 → 2 → 3 |

| | |
|:--:|:--:|
| ![Animación de una entrega]({{ '/assets/img/trayectorias/anim-entrega-manzana.gif' | relative_url }}) | ![Animación del modo borracho]({{ '/assets/img/trayectorias/anim-vodka.gif' | relative_url }}) |
| (a) Entrega de la manzana | (b) Trayectoria perturbada con aproximación en espiral |

**Figura 3.** Simulación del lazo de control: modelo alámbrico del UR15 sobre las nubes de puntos del operador y del escritorio. El marcador indica la base del objeto y la curva negra, la traza de la brida.

El gestor de escena (`RoboDK_escena_UR15.m`) impone las siguientes reglas de consistencia:

- **Objeto previo en la mano.** Si el operador ya sostiene un objeto y solicita otro, el objeto previo se reubica en una posición lateral de la cubierta antes de iniciar la entrega.
- **Retirada sin objeto.** La orden мусор se ignora cuando el operador no sostiene ningún objeto: el planificador consulta el estado de la escena antes de generar la trayectoria.
- **Retirada de la botella.** La botella admite la misma operación de retirada que las frutas.
- **Reposición.** Un objeto solicitado que se encuentra en el contenedor o fuera de su posición nominal se restituye antes de la sujeción.

### 2.1 Secuencia de interacción

```mermaid
sequenceDiagram
    actor P as Operador
    participant H as HMI (Python)
    participant S as Simulink
    participant R as RoboDK
    P->>H: "яблоко"
    H->>H: Vosk reconoce con gramática cerrada
    H->>S: comando_voz.txt = 2
    H-->>P: ЯБЛОКО: "отправлено, ждём MATLAB…"
    S->>S: leer_comando_voz() → cmd = 2 (≤ 0.1 s)
    S->>R: estado 1: apertura de la pinza, reposición del objeto
    loop cada 8 ms
        S->>S: trayectoria quíntica → control → integración
        S->>R: setJoints(q) (≈ 50 Hz)
    end
    S->>R: estado 2: cierre de la pinza, objeto vinculado a la herramienta
    S->>R: estado 3: objeto depositado en la palma
    S-->>H: estado_matlab.txt (latido)
    H-->>P: confirmación de comando atendido
```

**Figura 4.** Diagrama de secuencia de una entrega. El manipulador inicia el movimiento únicamente cuando Simulink consume el comando; las órdenes emitidas durante un ciclo permanecen en espera.

### 2.2 Máquina de estados de la pinza

```mermaid
stateDiagram-v2
    [*] --> Libre: reinicio (estado −1)
    Libre --> Abierta: 1 entrega / 5 retirada
    Abierta --> Sujetando: 2 cierre y vinculación del objeto
    Sujetando --> EnLaMano: 3 liberación sobre la palma
    Sujetando --> EnElContenedor: 4 liberación en el contenedor
    EnLaMano --> Abierta: nuevo comando
    EnElContenedor --> Abierta: nuevo comando
```

**Figura 5.** Máquina de estados de la escena. El estado se calcula en Simulink a partir del tiempo transcurrido dentro del ciclo, y el gestor de escena actúa únicamente en las transiciones.

---

## 3. Seguridad geométrica

RoboDK no detiene el movimiento ante una colisión, solo la señala. Por ello, la separación entre el manipulador y su entorno se garantizó **a priori**: cada trayectoria se verificó numéricamente contra las mallas del operador y del mobiliario (procedimiento en [Trayectorias]({{ '/04-trayectorias-ia/' | relative_url }})).

**Tabla 3.** Medidas de seguridad adoptadas y su efecto medido.

| Medida | Justificación | Resultado |
|:--|:--|:--|
| Rama de muñeca plegada hacia el robot ($$\sigma_d=[-3\pi/2,\ \pi/2,\ \pi]$$) | Con la rama alternativa, el antebrazo invadía el volumen del brazo del operador durante la entrega | Distancia eje–operador: de 0.1 cm a 11.6 cm |
| Reubicación del contenedor en la región libre | La ruta previa intersecaba el mueble alto del escritorio (0.59 m) | Distancia eslabones–escritorio ≥ 16 cm |
| Sujeción de la botella por el cuello y aproximación a 0.75 m | La sujeción a media altura provocaba la interpenetración botella–pinza; la sujeción alta reducía la holgura con los dedos del operador | Distancia botella–operador ≥ 3.0 cm |
| Velocidad articular acotada | Límites del UR15: 120 °/s en base y hombro, 180 °/s en codo y muñeca | Máximo: 61 % (retirada), 36 % (entrega), 29 % (botella) |
| Alejamiento de singularidades | Cerca de una singularidad, la pseudoinversa produce velocidades no acotadas | $$\lvert\det J_a\rvert \ge 0.12$$ en todos los ciclos |
| Aproximaciones verticales a la palma | El objeto desciende y asciende en línea recta | Aproximación de 0.12 m sobre la mano |

[![Holguras y error]({{ '/assets/img/trayectorias/holguras-error.png' | relative_url }})]({{ '/assets/img/trayectorias/holguras-error.png' | relative_url }})

**Figura 6.** Distancia mínima entre el eje de los eslabones y el operador (izquierda) y el escritorio (centro) a lo largo de cada ciclo; la línea roja indica el radio aproximado del eslabón. A la derecha, el error de seguimiento del control cinemático.

[![Rama de la muñeca]({{ '/assets/img/trayectorias/rama-muneca.png' | relative_url }})]({{ '/assets/img/trayectorias/rama-muneca.png' | relative_url }})

**Figura 7.** Postura en el instante de entrega para las dos ramas de la muñeca. La rama final (derecha) pliega la muñeca hacia la base y elimina la interferencia con el brazo del operador.

{: .warning }
> Las distancias reportadas se miden sobre el eje de cada eslabón; la holgura superficial se obtiene al restar el radio del eslabón (≈ 6 cm). Para una implementación física se requieren, además, las funciones colaborativas del controlador (limitación de fuerza y velocidad) y supervisión del área mediante escáner, conforme a ISO/TS 15066.

---

## 4. Retroalimentación al operador

La interfaz se presenta en ruso, el idioma del operador, y expone en tiempo real el estado de cada componente:

| Indicador | Información |
|:--|:--|
| Модель Vosk | Carga del modelo acústico |
| Микрофон | Dispositivo activo, API de audio y número de canales |
| MATLAB / Simulink | Actividad del modelo de control, inferida del latido de `leer_comando_voz.m` |
| Последняя команда | Último comando y su estado (en cola o atendido) |
| Уровень звука | Nivel de la señal de entrada |
| Что понимает модель | Transcripción libre en tiempo real |

[![HMI en ruso]({{ '/assets/img/hmi/hmi-ruso.png' | relative_url }})]({{ '/assets/img/hmi/hmi-ruso.png' | relative_url }})

**Figura 8.** Interfaz durante una prueba de entrada. El diagnóstico reportó *«НЕТ СИГНАЛА: микрофон выключен»* (ausencia de señal); la causa fue el silenciamiento del micrófono por hardware.

Como mecanismo redundante, cinco botones emiten los mismos comandos sin intervención del reconocedor. La implementación se detalla en [Control por voz en Python]({{ '/06-voz-python/' | relative_url }}).

---

## 5. Expresividad del movimiento: trayectoria perturbada

El comando водка ejecuta la misma tarea de entrega con un estilo de movimiento distinto, para mostrar que la forma de la trayectoria también comunica información al operador:

- **Perturbación cuasiperiódica.** A la trayectoria nominal se superpone una suma de senoides de frecuencias inconmensurables, modulada por $$\sin^2(\pi\tau/T)$$, que se anula, junto con su derivada, en los extremos de cada tramo.
- **Aproximación en espiral.** La botella describe 1.5 revoluciones sobre la mano con radio decreciente de 0.08 m a 0 antes del descenso final.
- **Duración extendida.** 20.4 s, frente a 10.1 s de una entrega nominal.

[![Espiral]({{ '/assets/img/trayectorias/espiral-borracho.png' | relative_url }})]({{ '/assets/img/trayectorias/espiral-borracho.png' | relative_url }})

**Figura 9.** Trayectoria de la brida en el modo perturbado: traslado con perturbación y espiral convergente sobre la palma (en rojo).
