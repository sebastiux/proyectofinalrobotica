---
layout: default
title: "Trayectorias: proceso con IA"
nav_order: 5
math: true
---

# Planeación de trayectorias: metodología de diseño asistida por IA

Las trayectorias se diseñaron con apoyo de un modelo de lenguaje, Claude Opus 5.5 [Anthropic, 2026], que actuó como asistente de diseño. Esta sección documenta su razonamiento:

- la formalización de cada tarea;
- la elección del escalamiento temporal;
- el procedimiento de verificación numérica;
- la secuencia de iteraciones derivada de las pruebas en el simulador.

---

## 1. Metodología

El principio rector fue que **ninguna trayectoria se acepta por inspección visual, sino por métricas cuantitativas**. Cada propuesta se evaluó en una réplica numérica del lazo de control, contra las mallas reales del operador y del mobiliario, antes de incorporarla al modelo de Simulink.

```mermaid
flowchart LR
    A["Especificación de la tarea<br/>(lenguaje natural)"] --> B["Puntos de paso<br/>(aproximación, descenso,<br/>sujeción, traslado, liberación)"]
    B --> C["Escalamiento temporal<br/>quíntico / LSPB"]
    C --> D["Simulación del lazo<br/>(Δt = 8 ms)"]
    D --> E{"‖e‖ < 1 cm<br/>q̇ < q̇max<br/>sin colisión<br/>|det Ja| > umbral"}
    E -- no --> F["Diagnóstico:<br/>eslabón, instante,<br/>obstáculo"]
    F --> B
    E -- sí --> G["Implementación<br/>en Simulink"]
    G --> H["Validación<br/>en RoboDK"]
    H -- "discrepancia observada" --> F
```

**Figura 1.** Ciclo de diseño y verificación. Las capturas del simulador aportadas por el autor alimentaron el diagnóstico de cada iteración.

## 2. Discretización de la tarea en puntos de paso

Cada tarea se descompone en una secuencia de *pick and place* con aproximaciones verticales. Esta estructura ofrece tres ventajas en un contexto colaborativo:

- el objeto desciende y asciende en línea recta sobre la cubierta y sobre la palma, sin barrer el entorno;
- la orientación de la herramienta permanece constante, por lo que el control solo corrige la posición;
- los intervalos de permanencia (0.25–0.3 s) permiten completar la apertura o el cierre de la pinza antes del siguiente movimiento.

**Tabla 1.** Secuencia de tramos por tarea.

| Tramo | Entrega | Retirada | Trayectoria perturbada |
|:--:|:--|:--|:--|
| 1 | HOME → sobre el objeto (z = 0.40 m) | HOME → 0.12 m sobre la palma | HOME → sobre la botella (z = 0.75 m), perturbado |
| 2 | Descenso → **sujeción** | Descenso → **sujeción** | Descenso al cuello → **sujeción** |
| 3 | Permanencia, 0.25 s | Permanencia, 0.25 s | Permanencia, 0.3 s |
| 4 | Ascenso | Ascenso | Ascenso |
| 5 | → 0.12 m sobre la palma | → sobre el contenedor (z = 0.40 m) | → inicio de la espiral, perturbado |
| 6 | Descenso → **liberación** | Descenso → **liberación** | **Espiral** convergente |
| 7 | Permanencia | Permanencia | Descenso → **liberación** |
| 8 | Ascenso | Ascenso | Permanencia |
| 9 | → HOME | → HOME | Ascenso |
| 10 | | | → HOME, perturbado |

La altura de la brida en la sujeción es $$z_G=c_F+L_g$$, con $$L_g=0.13$$ m (distancia de la brida al centro de los dedos) y $$c_F$$ la altura del punto de sujeción del objeto. En la entrega, $$z_H=z_P+c_F+L_g$$ garantiza que la base del objeto coincida con la superficie de la palma, $$z_P$$, independientemente del objeto.

## 3. Escalamiento temporal

Entre puntos de paso consecutivos, la brida recorre el segmento $$P(t)=P_k+(P_{k+1}-P_k)\,s(t)$$, con $$s:[0,T]\to[0,1]$$ definido por uno de dos perfiles, seleccionables mediante el parámetro `metodo`.

**Polinomio quíntico.** Con condiciones de frontera nulas en velocidad y aceleración, los coeficientes resultan de resolver el sistema lineal de 6×6 de `coef_quintico`:

$$
s(\tau)=10\tau^3-15\tau^4+6\tau^5,\qquad \tau=t/T,\qquad \dot s_{max}=\frac{1.875}{T}.
$$

**Perfil trapezoidal (LSPB)** con fases de aceleración y desaceleración del 25 % del tramo:

$$
\dot s_{max}=\frac{1}{T(1-t_b)}=\frac{1.333}{T},\qquad \ddot s=\pm\frac{\dot s_{max}}{t_b\,T}.
$$

[![Perfiles quíntico y LSPB]({{ '/assets/img/trayectorias/perfiles-quintico-lspb.png' | relative_url }})]({{ '/assets/img/trayectorias/perfiles-quintico-lspb.png' | relative_url }})

**Figura 2.** Perfiles normalizados de posición, velocidad y aceleración. El perfil quíntico tiene aceleración continua; el LSPB alcanza antes la velocidad de crucero, a costa de discontinuidades en la aceleración.

{: .note }
> Se adoptó el perfil quíntico por omisión. Aunque su velocidad pico es mayor para la misma duración (1.875/T frente a 1.333/T), su aceleración continua elimina los impulsos de jerk, deseable cuando el manipulador opera en proximidad de una persona. El cumplimiento de los límites articulares se verificó explícitamente (sección 4.1).

## 4. Iteración guiada por pruebas en RoboDK

### 4.1 Verificación numérica

Al no disponer de MATLAB en el entorno de ejecución del asistente [Anthropic, 2026], el lazo de Simulink se replicó en Python con componentes equivalentes.

**Tabla 2.** Correspondencia entre el modelo de Simulink y su réplica numérica.

| Componente en Simulink | Réplica |
|:--|:--|
| Bloque de trayectorias | Misma secuencia de puntos de paso, tiempos y perfil |
| Jacobiano y cinemática directa | Mismas expresiones simbólicas (`sympy` → `numpy`) |
| Control cinemático | $$\dot q=J_a^+[\dot X_d-K(X-X_d);\,-K_o(\sigma-\sigma_d)]$$ |
| Integrador, solver `ode1`, $$\Delta t=8$$ ms | Integración de Euler con el mismo paso |
| Escena de RoboDK | Mallas STL del operador y del escritorio indexadas en un KD-tree |

En cada paso se evaluaron cinco métricas:

1. **Error de seguimiento**, $$\lVert X-X_d\rVert$$.
2. **Velocidad articular normalizada** por los límites del UR15: 120 °/s en base y hombro; 180 °/s en codo y muñeca.
3. **Manipulabilidad**, a través de $$\lvert\det J_a\rvert$$, como indicador de proximidad a singularidades.
4. **Distancia mínima** entre el eje discretizado de cada eslabón y las mallas del operador y del escritorio.
5. **Distancia mínima** entre el objeto transportado, modelado como cilindro, y el entorno.

[![Trayectorias 3D]({{ '/assets/img/trayectorias/trayectorias-3d.png' | relative_url }})]({{ '/assets/img/trayectorias/trayectorias-3d.png' | relative_url }})

**Figura 3.** Trayectoria deseada (discontinua) y ejecutada (roja) en las tres tareas, sobre la geometría del operador y del escritorio.

[![Articulaciones]({{ '/assets/img/trayectorias/articulaciones.png' | relative_url }})]({{ '/assets/img/trayectorias/articulaciones.png' | relative_url }})

**Figura 4.** Posiciones articulares (arriba) y velocidades articulares normalizadas por su límite (abajo). Ninguna articulación excede el 100 %.

[![Holguras y error]({{ '/assets/img/trayectorias/holguras-error.png' | relative_url }})]({{ '/assets/img/trayectorias/holguras-error.png' | relative_url }})

**Figura 5.** Distancias mínimas a operador y escritorio, y error de seguimiento, en cada ciclo.

### 4.2 Registro de iteraciones

Cada prueba en RoboDK se reportó mediante una captura con una discrepancia observada. El asistente la tradujo a una hipótesis medible, la verificó en la réplica numérica y, solo entonces, modificó la implementación.

**Tabla 3.** Registro de iteraciones del diseño.

| # | Observación en RoboDK | Diagnóstico cuantitativo | Modificación | Resultado |
|:--:|:--|:--|:--|:--|
| 1 | El objeto penetraba la cubierta; la herramienta no se orientaba | Control solo en posición: orientación no restringida | Filas de orientación $$J_o$$ en el jacobiano | Eje de aproximación vertical en todo el ciclo |
| 2 | Picos de velocidad articular | $$\lvert\det J_a\rvert\to0$$ en las inmediaciones de la mano y del contenedor | Reubicación de ambos puntos y tramos más largos | $$\lvert\det J_a\rvert\ge0.12$$ |
| 3 | Colisión con el operador durante la entrega | Antebrazo dentro del volumen del brazo del operador (0.1 cm al eje) | Cambio de rama: $$\sigma_d=[-3\pi/2,\,\pi/2,\,\pi]$$ y nueva HOME | 11.6 cm (figura 6) |
| 4 | Desfase entre el objeto y la pinza tras la sujeción | Vinculación con la pose relativa del instante; sensible al retraso de visualización | Posición del objeto impuesta en $$L_g+c_F$$ bajo la brida | Objeto centrado entre los dedos |
| 5 | Ejecución por debajo del tiempo real | Solver `ode4` (4 evaluaciones por paso), escena de más de 10⁶ triángulos, lectura de archivo cada 8 ms | `ode1`, decimación a ≈ 4.3·10⁴ triángulos, lectura a 10 Hz | Ejecución en tiempo real |
| 6 | Intersección con el escritorio en la retirada | La ruta mano → contenedor cruzaba el mueble alto (0.59 m) | Contenedor reubicado en la región libre | Eslabones a 16 cm del escritorio (figura 7) |
| 7 | (detectado en la réplica) | Muñeca sobre el panel lateral al sujetar el plátano y la botella (0.1 cm) | Objetos desplazados hacia el interior de la cubierta | 9.6 cm |
| 8 | Interpenetración de la botella con la pinza | Sujeción a 0.11 m en una botella de 0.29 m: la tapa invadía la brida | Sujeción por el cuello (0.255 m) con menor apertura | Tapa 2.3 cm por debajo de la pinza |
| 9 | (detectado en la réplica) | Con la sujeción alta, la base de la botella alcanzaba los dedos del operador durante la perturbación | Altura de aproximación de 0.75 m | 3.3 cm |
| 10 | Requerimiento de mayor velocidad | Margen disponible respecto a los límites articulares | Reducción de duraciones hasta el 92 % del límite; retorno desde el contenedor de 2.4 s (giro de base ≈ 100°) | Entrega: 8.6 → 6.7 s; retirada: 10.7 → 7.9 s |
| 11 | Requerimiento de movimientos más pausados para la demostración | Margen de seguridad adicional y movimiento más legible para el operador | Duraciones de tramo ×1.5 (entrega y retirada) y ×1.25 (trayectoria perturbada) | Entrega: 10.1 s; retirada: 11.9 s; perturbada: 20.4 s; velocidad articular ≤ 61 % |

[![Rama de la muñeca]({{ '/assets/img/trayectorias/rama-muneca.png' | relative_url }})]({{ '/assets/img/trayectorias/rama-muneca.png' | relative_url }})

**Figura 6.** Iteración 3: postura de entrega con la rama inicial (izquierda) y la final (derecha), con idéntica orientación de la herramienta.

[![Vista superior antes y después]({{ '/assets/img/trayectorias/vista-superior.png' | relative_url }})]({{ '/assets/img/trayectorias/vista-superior.png' | relative_url }})

**Figura 7.** Iteración 6: ruta preliminar hacia el contenedor, que interseca el mueble alto (derecha), y rutas finales (izquierda).

| | |
|:--:|:--:|
| [![Fruta desfasada]({{ '/assets/img/robodk/problema-fruta-desfasada.png' | relative_url }})]({{ '/assets/img/robodk/problema-fruta-desfasada.png' | relative_url }}) | [![Choque con la persona]({{ '/assets/img/robodk/problema-choque-persona.png' | relative_url }})]({{ '/assets/img/robodk/problema-choque-persona.png' | relative_url }}) |
| (a) Iteración 4: objeto vinculado a la pinza pero retenido en la cubierta. | (b) Iteración 3: interferencia del antebrazo con el operador. |

**Figura 8.** Observaciones en RoboDK que originaron dos de las iteraciones.

### 4.3 Alternativas descartadas

Para la ruta de retirada se evaluaron y descartaron dos alternativas antes de reubicar el contenedor:

- **Puntos intermedios rodeando el mueble cerca de la base.** La brida se aproximaba al eje de la primera articulación: $$\lvert\det J_a\rvert$$ descendía a 0.05 y la velocidad articular alcanzaba el **288 %** del límite.
- **Paso por encima del mueble.** Requería la brida a más de 0.9 m de altura con la botella, y aun así la holgura con el mueble quedaba en el orden de milímetros.

La reubicación del contenedor proporcionó una ruta más corta, sin obstáculos intermedios y dentro de los límites articulares.

## 5. Diseño de la trayectoria perturbada

La trayectoria perturbada debía percibirse errática sin comprometer la precisión de la sujeción ni de la entrega. Por ello, la perturbación se anula en los extremos de cada tramo.

**Perturbación cuasiperiódica.** Sobre la trayectoria nominal se superpone

$$
\Delta P(t)=0.07\,\sin^2\!\left(\frac{\pi\,\tau}{T}\right)
\begin{bmatrix}
\sin 1.3t+0.5\sin(3.1t+1)\\
\sin(0.9t+0.5)+0.6\sin 2.3t\\
0.5\sin(1.7t+2)+0.3\sin 3.7t
\end{bmatrix}\ \text{[m]}.
$$

Las frecuencias son inconmensurables, por lo que el patrón no exhibe periodicidad perceptible. El factor $$\sin^2$$ anula la perturbación y su primera derivada en los extremos del tramo.

**Aproximación en espiral.** La botella inicia a una distancia radial $$r_0=0.08$$ m de la mano, del lado del robot, y describe $$n=1.5$$ revoluciones con radio decreciente:

$$
r(s)=r_0(1-s),\qquad \varphi(s)=\varphi_0+2\pi n s,\qquad
P(s)=P_{mano}+\begin{bmatrix}r\cos\varphi\\ r\sin\varphi\\ z_0+(z_1-z_0)s\end{bmatrix}.
$$

La fase inicial $$\varphi_0$$ se calcula a partir del punto de inicio, lo que asegura la continuidad con el tramo previo y la convergencia exacta sobre la palma ($$r=0$$).

[![Espiral]({{ '/assets/img/trayectorias/espiral-borracho.png' | relative_url }})]({{ '/assets/img/trayectorias/espiral-borracho.png' | relative_url }})

**Figura 9.** Trayectoria perturbada completa y detalle de la espiral convergente.

## 6. Resultados

**Tabla 4.** Métricas de desempeño obtenidas con los parámetros finales de Simulink (v12).

| Ciclo | Duración [s] | Error máx. [mm] | Pico q̇ / límite | Mín. \|det Ja\| | Eslabones ↔ operador [cm] | Eslabones ↔ escritorio [cm] | Objeto ↔ operador [cm] |
|:--|--:|--:|--:|--:|--:|--:|--:|
| Entrega del plátano | 10.1 | 4.0 | 36 % | 0.185 | 10.9 | 9.7 | 5.6 |
| Entrega de la manzana | 10.1 | 3.8 | 35 % | 0.217 | 11.6 | 12.0 | 5.6 |
| Entrega de la naranja | 10.1 | 3.9 | 35 % | 0.217 | 11.6 | 12.0 | 5.6 |
| Retirada (fruta) | 11.9 | 6.4 | 61 % | 0.122 | 11.6 | 16.3 | 3.6 |
| Retirada (botella) | 11.9 | 6.5 | 61 % | 0.122 | 17.5 | 16.3 | 3.0 |
| Trayectoria perturbada | 20.4 | 3.0 | 29 % | 0.197 | 13.9 | 16.2 | 3.3 |

Las distancias de los eslabones se miden sobre su eje (radio ≈ 6 cm); la del objeto, sobre su superficie.

## 7. Discusión de la metodología

- **Cuantificación previa a la modificación.** Cada observación cualitativa ("colisiona", "no coincide", "atraviesa") se convirtió en una magnitud: eslabón, instante y distancia. Ello evitó correcciones por ensayo y error.
- **Prevalencia de la geometría sobre la sintonía.** Las interferencias no se resolvieron modificando ganancias ni duraciones, sino mediante decisiones geométricas: la rama de la muñeca, la ubicación del contenedor y el punto de sujeción.
- **Efectos secundarios de las correcciones.** La sujeción por el cuello eliminó la interpenetración con la pinza, pero redujo la holgura con el operador; la réplica numérica detectó el problema antes de la siguiente prueba.
- **Complementariedad entre simulación y validación.** Ciertos defectos, como el desfase de vinculación o el colapso volumétrico del antebrazo, solo se manifestaron en el simulador gráfico. La combinación de ambas herramientas fue determinante.
