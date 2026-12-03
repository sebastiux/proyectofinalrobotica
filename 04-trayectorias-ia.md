---
layout: default
title: "Trayectorias: proceso con IA"
nav_order: 5
math: true
---

# Trayectorias: proceso de diseño con IA

Las trayectorias se diseñaron en conversación con un asistente de IA (Claude). Esta página documenta **cómo razonó**: qué decidió en cada paso, cómo lo comprobó antes de entregarlo y qué cambió cuando una prueba en RoboDK mostró un problema.

La regla que guió todo el proceso: **ninguna trayectoria se entrega por cómo se ve, solo por lo que mide la simulación**. Cada propuesta se simuló con la misma ley de control del Simulink, contra las mallas reales de la persona y del escritorio, antes de pasarla al modelo.

```mermaid
flowchart LR
    A["Tarea en lenguaje natural<br/>('dale la manzana')"] --> B["Waypoints<br/>(aproximar, bajar, sujetar,<br/>subir, llevar, soltar)"]
    B --> C["Escalado en el tiempo<br/>quíntico / LSPB"]
    C --> D["Simulación del lazo<br/>(Python, 8 ms)"]
    D --> E{"¿error < 1 cm?<br/>¿q̇ < límite?<br/>¿sin choques?<br/>¿lejos de singularidad?"}
    E -- no --> F["Diagnóstico:<br/>¿qué eslabón, cuándo,<br/>contra qué?"]
    F --> B
    E -- sí --> G["Código del bloque<br/>de Simulink"]
    G --> H["Prueba en RoboDK<br/>(captura del usuario)"]
    H -- "problema visible" --> F
```

**Figura 1:** Ciclo de diseño. Las pruebas en RoboDK, con las capturas de pantalla del usuario, alimentaban el diagnóstico de la siguiente iteración.

---

## Paso 1: traducir la tarea a waypoints

Cada comando de voz se descompone en la secuencia de un *pick and place* con aproximaciones verticales. Esa forma tiene tres ventajas para la interacción:

- el objeto **baja y sube en línea recta** sobre la mesa y sobre la palma, sin barrer lo que hay alrededor;
- la orientación no cambia (pinza hacia abajo), así que el control solo corrige posición;
- los tramos de **espera** (0.25–0.3 s) dan tiempo a que los dedos cierren o abran antes de moverse.

| Tramo | Entrega | Basura | Vodka |
|:--:|:--|:--|:--|
| 1 | HOME → sobre la fruta (z = 0.40) | HOME → 12 cm sobre la mano | HOME → sobre la botella (z = 0.75), tambaleándose |
| 2 | Baja a la altura de agarre → **cierra** | Baja a la mano → **cierra** | Baja al cuello → **cierra** |
| 3 | Espera 0.25 s | Espera 0.25 s | Espera 0.3 s |
| 4 | Sube | Sube | Sube |
| 5 | → 12 cm sobre la mano | → sobre el bote (z = 0.40) | → inicio de la espiral, tambaleándose |
| 6 | Baja a la palma → **abre** | Baja dentro del bote → **abre** | **Espiral** que se cierra sobre la mano |
| 7 | Espera | Espera | Baja a la palma → **abre** |
| 8 | Sube | Sube | Espera |
| 9 | → HOME | → HOME | Sube |
| 10 | | | → HOME, tambaleándose |

La altura de agarre de cada objeto es $$z_G = c_F + L_g$$, con $$L_g = 0.13$$ m (de la brida al centro de los dedos) y $$c_F$$ la altura del punto de agarre del objeto. Para dejarlo en la palma, $$z_H = z_P + c_F + L_g$$: así la base del objeto queda justo sobre la palma, sea cual sea el objeto.

## Paso 2: escalar en el tiempo (dos métodos)

Entre dos waypoints $$P_k$$ y $$P_{k+1}$$ la brida sigue la recta $$P(t)=P_k+(P_{k+1}-P_k)\,s(t)$$, y $$s(t)$$ va de 0 a 1 con uno de dos perfiles, seleccionables con `metodo`:

**1. Polinomio quíntico** (obligatorio). Con posición 0→1 y velocidad y aceleración cero en ambos extremos, los coeficientes salen de resolver el sistema de 6×6 de `coef_quintico`:

$$
s(\tau)=10\tau^3-15\tau^4+6\tau^5,\qquad \tau=t/T,\qquad \dot s_{max}=\frac{1.875}{T}
$$

**2. Trapezoidal LSPB** con rampas del 25 %: acelera, va a velocidad constante y frena.

$$
\dot s_{max}=\frac{1}{T(1-t_b)}=\frac{1.333}{T},\qquad \ddot s=\pm\frac{\dot s_{max}}{t_b\,T}
$$

[![Perfiles quíntico y LSPB]({{ '/assets/img/trayectorias/perfiles-quintico-lspb.png' | relative_url }})]({{ '/assets/img/trayectorias/perfiles-quintico-lspb.png' | relative_url }})

**Figura 2:** Los dos perfiles normalizados. El quíntico arranca y frena sin saltos de aceleración (movimiento suave, cómodo para la persona); el LSPB llega antes a la velocidad de crucero, pero con saltos de aceleración.

{: .note }
> **Por qué el quíntico va por defecto.** Con el mismo tiempo de tramo tiene más pico de velocidad (1.875 contra 1.333), pero su aceleración es continua. En HRI importa que el robot no dé tirones cerca de la persona, y el límite de velocidad se respeta igual (paso 3).

## Paso 3: verificar en simulación antes de entregar

Como no había MATLAB en el entorno del asistente, el lazo de Simulink se replicó en Python con las mismas piezas:

| Pieza del Simulink | Réplica para verificar |
|:--|:--|
| Bloque de trayectorias | La misma secuencia de waypoints, tiempos y perfil |
| Jacobiano y cinemática directa | Las mismas ecuaciones simbólicas (`sympy` → `numpy`) |
| Control cinemático | $$\dot q=J_a^+[\dot X_d-K(X-X_d);\,-K_o(\sigma-\sigma_d)]$$ |
| Integrador, solver `ode1`, paso 8 ms | Euler con $$\Delta t = 8$$ ms |
| Escena de RoboDK | Las mallas STL de la persona y del escritorio, en un KD-tree |

En cada paso de la simulación se mide:

1. **Error de seguimiento** $$\lVert X-X_d\rVert$$: debe quedarse en milímetros.
2. **Velocidad de cada articulación contra el límite del UR15** (120°/s en base y hombro, 180°/s en codo y muñecas).
3. **$$\lvert\det J_a\rvert$$**: si se acerca a cero, hay una singularidad y la pseudoinversa dispara velocidades.
4. **Holgura de los eslabones** con la persona y con el escritorio: cada eslabón se discretiza en puntos sobre su eje y se busca el vértice más cercano.
5. **Holgura del objeto que se carga**, modelado como un cilindro bajo la pinza, mientras va en la pinza.

[![Trayectorias 3D]({{ '/assets/img/trayectorias/trayectorias-3d.png' | relative_url }})]({{ '/assets/img/trayectorias/trayectorias-3d.png' | relative_url }})

**Figura 3:** Trayectoria deseada (punteada) y la que sigue el robot (roja) en los tres modos, con la persona y el escritorio de fondo.

[![Articulaciones]({{ '/assets/img/trayectorias/articulaciones.png' | relative_url }})]({{ '/assets/img/trayectorias/articulaciones.png' | relative_url }})

**Figura 4:** Ángulos articulares (arriba) y velocidad de cada articulación como porcentaje de su límite (abajo). Ninguna cruza el 100 %.

[![Holguras y error]({{ '/assets/img/trayectorias/holguras-error.png' | relative_url }})]({{ '/assets/img/trayectorias/holguras-error.png' | relative_url }})

**Figura 5:** Holgura de los eslabones con la persona y con el escritorio, y error de seguimiento, durante cada ciclo.

## Paso 4: iterar con cada prueba en RoboDK

Cada prueba del usuario en RoboDK llegaba como una captura de pantalla con un síntoma. El asistente lo convertía en una hipótesis que pudiera medir, la comprobaba en la simulación y solo entonces cambiaba el código.

| # | Síntoma en RoboDK | Diagnóstico (medido) | Cambio | Evidencia después |
|:--:|:--|:--|:--|:--|
| 1 | El cubo quedaba enterrado en la mesa y la pinza nunca se volteaba | El control solo seguía posición: la orientación quedaba libre | Filas de orientación $$J_o$$ en el jacobiano (pinza siempre abajo) | Pinza vertical en todo el ciclo |
| 2 | Picos de velocidad en algunas entregas | $$\lvert\det J_a\rvert\to 0$$ cerca de la mano y del bote | Se movieron la mano y el bote y se alargaron los tramos | $$\lvert\det J_a\rvert\ge 0.12$$ |
| 3 | El robot "colisiona con el personaje" al entregar | El antebrazo terminaba **dentro** del brazo de la persona: 0.1 cm del eje | Otra rama de la muñeca: $$\sigma_d=[-3\pi/2,\,\pi/2,\,\pi]$$ y nueva HOME | 11.6 cm (figura 6) |
| 4 | La fruta no coincidía con la pinza al levantarla | Se pegaba a la pinza con la posición relativa del momento; si el robot iba retrasado, quedaba lejos | Al agarrar, el objeto se centra entre los dedos ($$L_g+c_F$$ bajo la brida) | Fruta siempre en la pinza |
| 5 | Movimiento lento | Solver `ode4` (4 evaluaciones por paso), escena con más de 1 M de triángulos, lectura de archivo cada 8 ms | `ode1`, decimación a unos 43 k triángulos, lectura 10 veces/s | Tiempo real |
| 6 | Con "мусор" el robot atravesaba la mesa | La recta mano → bote cruzaba el **mueble alto** (59 cm) del escritorio | Bote al lado libre del robot | Eslabones a 16 cm del escritorio (figura 7) |
| 7 | (detectado en simulación) | Al tomar el plátano y la botella, la muñeca quedaba sobre el panel lateral del escritorio: 0.1 cm | Objetos más adentro del escritorio | 9.6 cm |
| 8 | La botella atravesaba la pinza | Se tomaba a 11 cm de una botella de 29 cm: la tapa entraba en la brida | Agarre del cuello, a 25.5 cm, con los dedos más cerrados | Tapa 2.3 cm bajo la pinza |
| 9 | (detectado en simulación) | Al tomar la botella más arriba, su base rozaba los dedos de la persona al tambalearse | Aproximación a 0.75 m | 3.3 cm |
| 10 | "Haz los movimientos más rápidos" | Margen disponible contra el límite articular | Tramos más cortos hasta el 92 % del límite (el regreso del bote quedó en 2.4 s porque la base gira casi 100°) | Entrega 8.6 → 6.7 s; basura 10.7 → 7.9 s |

[![Rama de la muñeca]({{ '/assets/img/trayectorias/rama-muneca.png' | relative_url }})]({{ '/assets/img/trayectorias/rama-muneca.png' | relative_url }})

**Figura 6:** Iteración 3. Con la rama inicial (izquierda) la muñeca queda del lado de la persona; con la final (derecha) se pliega hacia el robot. La orientación de la pinza es idéntica en las dos.

[![Vista superior antes y después]({{ '/assets/img/trayectorias/vista-superior.png' | relative_url }})]({{ '/assets/img/trayectorias/vista-superior.png' | relative_url }})

**Figura 7:** Iteración 6. A la derecha, la ruta anterior hacia el bote cruza el mueble alto del escritorio; a la izquierda, las rutas finales.

| Antes | |
|:--:|:--:|
| [![Fruta desfasada]({{ '/assets/img/robodk/problema-fruta-desfasada.png' | relative_url }})]({{ '/assets/img/robodk/problema-fruta-desfasada.png' | relative_url }}) | [![Choque con la persona]({{ '/assets/img/robodk/problema-choque-persona.png' | relative_url }})]({{ '/assets/img/robodk/problema-choque-persona.png' | relative_url }}) |
| Iteración 4: la manzana cuelga de la pinza pero se quedó en la mesa. | Iteración 3: el antebrazo entra en el brazo de la persona. |

**Figura 8:** Capturas de RoboDK que dispararon dos de las iteraciones.

### Alternativas que se descartaron

Parte del razonamiento fue descartar opciones que parecían razonables. Por ejemplo, para la ruta a la basura:

- **Puntos intermedios para rodear el mueble por fuera** (cerca de la base): la brida pasaba cerca del eje de la primera articulación, $$\lvert\det J_a\rvert$$ caía a 0.05 y la velocidad articular llegaba al **288 %** del límite.
- **Pasar por encima del mueble**: la botella necesitaba la brida a más de 0.9 m y, aun así, la holgura con el mueble quedaba en milímetros.
- **Mover el bote al lado libre** (elegida): ruta corta, sin cruzar el escritorio y con la velocidad dentro del límite.

## Paso 5: tambaleo y espiral del modo borracho

El "borracho" se diseñó para que se viera errático **sin perder la seguridad**: la oscilación debía valer cero al salir y al llegar a cada punto, para que el robot tome y entregue con precisión.

**Tambaleo.** Sobre la recta nominal se suma

$$
\Delta P(t)=0.07\,\sin^2\!\left(\frac{\pi\,\tau}{T}\right)
\begin{bmatrix}
\sin 1.3t+0.5\sin(3.1t+1)\\
\sin(0.9t+0.5)+0.6\sin 2.3t\\
0.5\sin(1.7t+2)+0.3\sin 3.7t
\end{bmatrix}
$$

Las frecuencias no son múltiplos entre sí, así que el patrón no se repite a simple vista, y el factor $$\sin^2$$ lo hace cero en los extremos del tramo, con derivada también cero.

**Espiral.** Antes de entregar, la botella llega a 8 cm de la mano (del lado del robot) y da $$n=1.5$$ vueltas mientras el radio se cierra:

$$
r(s)=r_0(1-s),\qquad \varphi(s)=\varphi_0+2\pi n s,\qquad
P(s)=P_{mano}+\begin{bmatrix}r\cos\varphi\\ r\sin\varphi\\ z_0+(z_1-z_0)s\end{bmatrix}
$$

$$\varphi_0$$ se calcula del punto de inicio, así que la espiral empieza donde terminó el tambaleo y acaba exactamente sobre la palma ($$r=0$$).

[![Espiral]({{ '/assets/img/trayectorias/espiral-borracho.png' | relative_url }})]({{ '/assets/img/trayectorias/espiral-borracho.png' | relative_url }})

**Figura 9:** Modo borracho completo y detalle de la espiral sobre la mano.

## Resultados finales

Medidos en la simulación del lazo con los parámetros finales del Simulink:

| Ciclo | Duración [s] | Error máx. [mm] | Pico de q̇ / límite | Mín. \|det Ja\| | Eslabones ↔ persona [cm] | Eslabones ↔ escritorio [cm] | Objeto ↔ persona [cm] |
|:--|--:|--:|--:|--:|--:|--:|--:|
| Entrega plátano | 6.7 | 6.5 | 55 % | 0.185 | 10.9 | 9.6 | 5.5 |
| Entrega manzana | 6.7 | 6.2 | 53 % | 0.216 | 11.6 | 12.0 | 5.6 |
| Entrega naranja | 6.7 | 6.4 | 53 % | 0.216 | 11.6 | 12.0 | 5.6 |
| Basura (fruta) | 7.9 | 10.3 | 92 % | 0.121 | 11.5 | 16.2 | 3.6 |
| Basura (botella) | 7.9 | 10.6 | 92 % | 0.121 | 17.5 | 16.2 | 3.0 |
| Vodka | 16.2 | 4.0 | 37 % | 0.197 | 13.9 | 16.3 | 3.3 |

Las holguras de los eslabones se miden sobre su eje (hay que restar unos 6 cm de radio); la del objeto, sobre su superficie.

## Lecciones del proceso

- **Medir antes de cambiar.** Cada síntoma ("choca", "no coincide", "atraviesa") se convirtió en un número: qué eslabón, en qué instante, a qué distancia. Eso evitó correcciones a ciegas.
- **La geometría manda sobre los parámetros.** Los choques no se resolvieron bajando ganancias ni alargando tiempos, sino cambiando la rama de la muñeca, el lugar del bote y el punto de agarre.
- **Una corrección puede crear otro problema.** Tomar la botella del cuello resolvió que atravesara la pinza, pero bajó su base hasta los dedos de la persona; la simulación lo detectó antes de la siguiente prueba.
- **La simulación no sustituye la prueba.** Detalles como la fruta desfasada o la manga estrangulada solo se vieron en RoboDK; la combinación de las dos fue lo que funcionó.
