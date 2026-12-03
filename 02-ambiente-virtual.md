---
layout: default
title: Ambiente virtual
nav_order: 3
stl_viewer: true
math: true
---

# Construcción del ambiente virtual

La estación se ensambla de forma programática: el script `crear_escenario_UR15.m` construye la escena completa en RoboDK a partir de modelos tridimensionales preprocesados en Python. Esta sección describe la evolución del escenario, la cadena de procesamiento geométrico y las correcciones que fueron necesarias.

---

## 1. Evolución del escenario

| | |
|:--:|:--:|
| [![v1]({{ '/assets/img/robodk/evolucion-1-cubos.png' | relative_url }})]({{ '/assets/img/robodk/evolucion-1-cubos.png' | relative_url }}) | [![v2]({{ '/assets/img/robodk/evolucion-2-frutas.png' | relative_url }})]({{ '/assets/img/robodk/evolucion-2-frutas.png' | relative_url }}) |
| (a) Mesa y tres cubos: tarea de *pick and place* seleccionada por voz. | (b) Operador y objetos generados por primitivas: primera tarea de entrega en la mano. |
| [![v3]({{ '/assets/img/robodk/evolucion-3-glb-sin-color.png' | relative_url }})]({{ '/assets/img/robodk/evolucion-3-glb-sin-color.png' | relative_url }}) | [![v4]({{ '/assets/img/robodk/escena-final.png' | relative_url }})]({{ '/assets/img/robodk/escena-final.png' | relative_url }}) |
| (c) Modelos glTF importados directamente: RoboDK omite las texturas y los materiales translúcidos se vuelven invisibles. | (d) Escena final: modelos segmentados por color, operador en postura de recepción y contenedor reubicado. |

**Figura 1.** Iteraciones sucesivas de la escena en RoboDK.

---

## 2. Cadena de procesamiento geométrico

```mermaid
flowchart LR
    A["7 modelos glTF<br/>(Sketchfab)"] --> B["Cambio de base<br/>Y-up → Z-up<br/>m → mm"]
    B --> C["Escalamiento real<br/>y origen en la base<br/>del objeto"]
    C --> D["Operador:<br/>IK de 2 eslabones<br/>+ skinning DQS"]
    D --> E["Color por cara<br/>(muestreo UV)<br/>+ k-means"]
    C --> E
    E --> F["Decimación<br/>global (QEM)"]
    F --> G["Piezas STL<br/>+ partes.json"]
    G --> H["crear_escenario_UR15.m<br/>(API de RoboDK)"]
```

**Figura 2.** Cadena de procesamiento desde los modelos fuente hasta la estación en RoboDK. Las etapas intermedias se implementaron en Python con `trimesh`, `numpy`, `scipy` y `fast_simplification`.

### 2.1 Modelos fuente y normalización

Se emplearon siete modelos en formato glTF binario (`.glb`), cuyos créditos se listan en la [sección 5](#5-créditos-de-los-modelos).

**Tabla 1.** Modelos fuente y ajustes aplicados.

| Modelo | Función en la escena | Ajuste |
|:--|:--|:--|
| Table | Superficie de trabajo (cubierta a 0.75 m) | Escalamiento y posicionamiento contiguo a la base |
| Wladimir P. | Operador humano | Modificación de postura (sección 2.2) |
| Banana, Apple, Orange | Objetos manipulables | Dimensiones reales: 196, 80 y 74 mm |
| Ruski Standard vodka | Objeto manipulable | 290 mm de altura; vidrio semitransparente |
| Trash Can | Contenedor | 450 mm de altura |

Todas las geometrías se transformaron de la convención *Y-up* de glTF a la convención *Z-up* de RoboDK y de metros a milímetros. El origen de los objetos manipulables se ubicó en el centro de su base, de modo que su colocación sobre la cubierta o sobre la palma se reduce a una traslación pura.

### 2.2 Modificación de la postura del operador

El modelo del operador se distribuye en postura T. Para obtener la postura de recepción se modificó su esqueleto mediante el siguiente procedimiento:

1. **Brazo derecho.** Cinemática inversa analítica de dos eslabones (hombro–codo–centro de la palma) para ubicar la palma 0.36 m delante del hombro, con el codo hacia abajo.
2. **Supinación.** Rotación de la mano sobre el eje del antebrazo; se evaluaron 73 ángulos y se eligió el que maximiza la componente vertical de la normal de la palma.
3. **Alineación de la mano** con el antebrazo en el plano horizontal.
4. **Brazo izquierdo** en aducción a lo largo del cuerpo.
5. **Deformación de la malla** (*skinning*) según los pesos de cada vértice respecto a los huesos.

[![Pose de la persona]({{ '/assets/img/ambiente/humano-pose.png' | relative_url }})]({{ '/assets/img/ambiente/humano-pose.png' | relative_url }})

**Figura 3.** Modelo en postura T original (izquierda) y en postura de recepción (derecha).

#### Corrección del colapso volumétrico del antebrazo

La supinación requiere una rotación de 180° sobre el eje del antebrazo. En la primera implementación, esa rotación se aplicó a un único hueso y la malla se deformó por *linear blend skinning* (LBS). LBS interpola linealmente matrices de transformación, y para rotaciones cercanas a 180° la interpolación colapsa los vértices de la zona de transición (efecto conocido como *candy-wrapper*). El radio de la manga se redujo de ≈ 5 cm a ≈ 2 cm.

La corrección consistió en:

- **Distribuir la torsión** entre los tres huesos del antebrazo (`RightForeArm1`, `RightForeArm2`, `RightHand`), 60° en cada uno, de forma análoga a la pronosupinación anatómica.
- **Sustituir LBS por skinning con cuaterniones duales (DQS)** [Kavan et al., 2007], que interpola transformaciones rígidas y preserva el volumen.

[![Antebrazo antes y después]({{ '/assets/img/ambiente/antebrazo-antes-despues.png' | relative_url }})]({{ '/assets/img/ambiente/antebrazo-antes-despues.png' | relative_url }})

**Figura 4.** Radio de la manga a lo largo del antebrazo antes y después de la corrección, y su apariencia en cada caso.

### 2.3 Segmentación cromática

RoboDK no representa las texturas de los modelos glTF (figura 1c), pero sí respeta el color asignado a cada objeto mediante `setColor`. Por ello, cada modelo se segmentó en piezas monocromáticas:

1. **Muestreo** de la textura en la coordenada UV del baricentro de cada cara.
2. **Agrupamiento** de los colores por *k-means*, con *k* entre 2 y 7 según el modelo.
3. **Filtro de mayoría** sobre la vecindad de cada cara (tres pasadas), para eliminar regiones espurias.
4. **Exportación** de cada grupo como STL, con su color registrado en `partes.json`.

En las frutas se aplicó una paleta ordenada por luminancia, porque el color medio de la textura resultaba desaturado. La botella se segmentó por material: vidrio (opacidad 0.55), etiqueta y tapa.

[![Modelos por piezas de color]({{ '/assets/img/ambiente/modelos-piezas-color.png' | relative_url }})]({{ '/assets/img/ambiente/modelos-piezas-color.png' | relative_url }})

**Figura 5.** Modelos segmentados por color, en la forma en que se cargan en RoboDK.

### 2.4 Reducción de la complejidad geométrica

La escena original superaba el millón de triángulos; la manzana por sí sola contenía 775 000. RoboDK redibuja la escena en cada actualización articular, lo que degradaba la simulación por debajo del tiempo real. La geometría se redujo mediante decimación por métrica de error cuadrático (QEM) [Garland y Heckbert, 1997].

**Tabla 2.** Complejidad geométrica final por modelo.

| Modelo | Piezas | Triángulos |
|:--|:--:|--:|
| Operador | 7 | 29 999 |
| Botella | 3 | 3 806 |
| Manzana | 3 | 3 000 |
| Plátano | 3 | 2 500 |
| Escritorio | 3 | 2 032 |
| Contenedor | 2 | 1 070 |
| Naranja | 2 | 1 002 |
| **Total** | **23** | **≈ 43 400** |

{: .note }
> La decimación independiente de cada pieza generó discontinuidades en las fronteras entre colores y la pérdida de detalles finos (falanges distales y rasgos faciales). La versión final decima la superficie completa y, después, reasigna cada cara a su color por voto mayoritario de sus vecinos más cercanos en la malla original (KD-tree). Así se preserva la continuidad, con una desviación máxima de 10 mm (6 mm en la mano).

### 2.5 Ensamble de la estación

`crear_escenario_UR15.m` ejecuta, mediante la API de RoboDK para MATLAB, las siguientes operaciones:

- Elimina los objetos de ejecuciones previas (el script es idempotente).
- Posiciona la base del UR15 a 750 mm sobre un pedestal generado programáticamente.
- Define la **pinza** como herramienta (`AddTool`), compuesta por un cuerpo y dos dedos accionados por `RoboDK_escena_UR15`.
- Carga cada modelo con `modelo_color`: la pieza de mayor tamaño actúa como objeto principal y las demás se vinculan jerárquicamente a ella.
- Vincula los objetos manipulables a `UR15 Base`; el escritorio, el operador y el contenedor se definen en coordenadas de la estación.
- Lleva el robot a HOME, $$[0,\,-90,\,-90,\,-90,\,90,\,180]^\circ$$, que coincide con la condición inicial del integrador de Simulink.

```matlab
function principal = modelo_color(RDK, carpeta, partes, padre, nombre, pose)
% La primera pieza es el objeto principal (se llama 'nombre' y es la que se mueve);
% las demás cuelgan de ella y la siguen.
principal = agregar(RDK, fullfile(carpeta, partes(1).archivo), padre, nombre, pose, partes(1).color(:).');
for i = 2:numel(partes)
    agregar(RDK, fullfile(carpeta, partes(i).archivo), principal, sprintf('%s %d', nombre, i), ...
            eye(4), partes(i).color(:).');
end
end
```

---

## 3. Visualización tridimensional

El visor emplea las mismas geometrías STL que carga RoboDK. El manipulador se representa de forma **esquemática** en HOME, con cilindros sobre los ejes de Denavit–Hartenberg, porque su modelo pertenece a la biblioteca de RoboDK.

<div class="stl-viewer stl-viewer--tall" data-assembly="{{ '/assets/stl/escena/escena.json' | relative_url }}" data-base="{{ '/assets/stl/escena/' | relative_url }}"></div>

**Figura 6.** Escena completa en coordenadas de la estación [mm]. Arrastrar para rotar; rueda para acercar.

---

## 4. Restablecimiento del ambiente

1. Detener la simulación en Simulink.
2. Ejecutar `reset_ambiente_UR15`. La función reinicia las variables persistentes, restituye los objetos a su posición nominal, abre la pinza, descarta el comando pendiente y lleva el robot a HOME.
3. Si se modificaron los modelos, ejecutar de nuevo `crear_escenario_UR15`.

El bloque de planificación de trayectorias invoca `RoboDK_escena_UR15(-1, 1)` en su primera ejecución, de modo que cada simulación inicia desde el estado nominal de la escena.

---

## 5. Créditos de los modelos

| Modelo | Autor | Licencia |
|:--|:--|:--|
| [Apple](https://sketchfab.com/3d-models/apple-da0cfd4c6a4e41c5aaf06797b463235b) | Moshe Caine | CC BY 4.0 |
| [Banana](https://sketchfab.com/3d-models/banana-e0c2951ac0ca47b8978b2a6eca426c3f) | ShekhirevaVictoria | CC BY 4.0 |
| [Orange](https://sketchfab.com/3d-models/orange-d86ab3f2c9934fb79bd82458fcd350a9) | RPSebb | Sketchfab Standard |
| [Ruski Standard vodka](https://sketchfab.com/3d-models/ruski-standard-vodka-5555de9eedb045ecb30f9039a7b17711) | lapologia | CC BY 4.0 |
| [Table](https://sketchfab.com/3d-models/table-d56481de55aa48f182a2c8c3105df5fb) | RedHorn | CC BY 4.0 |
| [Trash Can](https://sketchfab.com/3d-models/trash-can-0ad3407cd8104ba58f71885c0e58ca9a) | Yury Misiyuk | CC BY 4.0 |
| [Wladimir P.](https://sketchfab.com/3d-models/wladimir-p-2c7fdb9d20cd4c9199b17d4d32bee268) | jamray747 | CC BY 4.0 |

Los modelos se modificaron en escala, postura, segmentación cromática y resolución. La pinza y el pedestal se generaron programáticamente.
