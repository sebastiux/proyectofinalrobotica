---
layout: default
title: Ambiente virtual
nav_order: 3
stl_viewer: true
---

# Ambiente virtual en RoboDK

La escena se construyó **por código**: un solo script (`crear_escenario_UR15.m`) arma toda la estación en RoboDK a partir de modelos 3D preparados en Python. Esta página cuenta cómo se llegó a esa escena y qué problemas hubo que resolver en el camino.

---

## 1) Evolución de la escena

La escena cambió cuatro veces conforme se definía el escenario de interacción:

| | |
|:--:|:--:|
| [![v1]({{ '/assets/img/robodk/evolucion-1-cubos.png' | relative_url }})]({{ '/assets/img/robodk/evolucion-1-cubos.png' | relative_url }}) | [![v2]({{ '/assets/img/robodk/evolucion-2-frutas.png' | relative_url }})]({{ '/assets/img/robodk/evolucion-2-frutas.png' | relative_url }}) |
| **1. Mesa y 3 cubos de colores.** Primer pick and place por voz: el comando elegía el cubo. | **2. Persona y frutas generadas por código.** El robot ya entrega en la mano, pero las piezas son primitivas. |
| [![v3]({{ '/assets/img/robodk/evolucion-3-glb-sin-color.png' | relative_url }})]({{ '/assets/img/robodk/evolucion-3-glb-sin-color.png' | relative_url }}) | [![v4]({{ '/assets/img/robodk/escena-final.png' | relative_url }})]({{ '/assets/img/robodk/escena-final.png' | relative_url }}) |
| **3. Modelos reales de Sketchfab (.glb).** RoboDK no mostró sus texturas: todo salió blanco y la botella y el bote, invisibles. | **4. Escena final.** Cada modelo dividido en piezas de color, persona reposada para recibir, bote del lado libre. |

**Figura 1:** Evolución de la escena en RoboDK.

---

## 2) Proceso de generación

```mermaid
flowchart LR
    A["7 modelos .glb<br/>de Sketchfab"] --> B["Conversión<br/>Y-up → Z-up<br/>metros → mm"]
    B --> C["Escala real<br/>y origen en la base<br/>de cada objeto"]
    C --> D["Persona:<br/>IK de 2 eslabones<br/>+ skinning"]
    D --> E["Color por cara<br/>(muestreo de textura)<br/>+ k-means"]
    C --> E
    E --> F["Decimación de<br/>la superficie completa"]
    F --> G["Piezas STL<br/>+ partes.json"]
    G --> H["crear_escenario_UR15.m<br/>(API de RoboDK)"]
```

**Figura 2:** De los modelos descargados a la estación de RoboDK. Los pasos en Python usan `trimesh`, `numpy`, `scipy` y `fast_simplification`.

### 2.1 Modelos de partida

Siete modelos `.glb` descargados de Sketchfab, con licencia y autor (créditos completos en la [sección 5](#5-créditos-de-los-modelos)):

| Modelo | Uso en la escena | Ajuste |
|:--|:--|:--|
| Table | Escritorio (cubierta a 0.75 m, igual que el pedestal) | Escala real y colocado junto al robot |
| Wladimir P. | Persona "caracterizada como rusa" | Reposada con la palma hacia arriba |
| Banana, Apple, Orange | Frutas | Escala real (plátano 19.6 cm, manzana 8 cm, naranja 7.4 cm) |
| Ruski Standard vodka | Botella | 29 cm de alto; vidrio semitransparente |
| Trash Can | Bote de basura | 45 cm de alto |

Cada modelo se pasó de **Y arriba** (glTF) a **Z arriba** (RoboDK) y de metros a **milímetros**. Las frutas y la botella llevan el origen **en el centro de su base**: así, poner un objeto sobre la mesa o en la palma es solo un `transl(x, y, z)`.

### 2.2 Reposar a la persona

El modelo venía en **pose T** (brazos extendidos a los lados). Para que pudiera recibir objetos se le cambió la pose con su propio esqueleto:

1. **Brazo derecho al frente:** una cinemática inversa de 2 eslabones (hombro–codo–palma) coloca el centro de la palma 36 cm al frente del hombro, con el codo hacia abajo.
2. **Palma hacia arriba:** se gira la mano sobre el eje del antebrazo hasta que la normal de la palma apunta a +z. Se prueban 73 ángulos y se elige el mejor.
3. **Mano plana:** la mano se alinea horizontal con el antebrazo.
4. **Brazo izquierdo abajo**, a un costado del cuerpo.
5. **Skinning:** cada vértice de la malla se mueve con los huesos a los que está pegado, según sus pesos.

[![Pose de la persona]({{ '/assets/img/ambiente/humano-pose.png' | relative_url }})]({{ '/assets/img/ambiente/humano-pose.png' | relative_url }})

**Figura 3:** Modelo original en pose T (izquierda) y reposado para recibir objetos (derecha).

#### Problema: la manga del antebrazo se estrangulaba

Girar la palma requiere **180°** sobre el antebrazo. En la primera versión ese giro se aplicaba de golpe a un solo hueso y la malla se deformaba con *linear blend skinning* (LBS), que promedia matrices. Con 180° el promedio colapsa los vértices de la transición: la manga se veía como una tira delgada (radio de 2 cm en lugar de 5 cm).

La corrección tuvo dos partes:

- **Repartir el giro** entre los tres huesos de torsión del antebrazo (`RightForeArm1`, `RightForeArm2`, `RightHand`), 60° cada uno, como ocurre en la pronación real.
- **Skinning con cuaterniones duales (DQS)** en lugar de LBS: mezcla rotaciones en vez de matrices, así que conserva el volumen al girar.

[![Antebrazo antes y después]({{ '/assets/img/ambiente/antebrazo-antes-despues.png' | relative_url }})]({{ '/assets/img/ambiente/antebrazo-antes-despues.png' | relative_url }})

**Figura 4:** Radio de la manga a lo largo del antebrazo antes y después de la corrección, y cómo se veía en cada caso.

### 2.3 Color: de texturas a piezas

RoboDK **no muestra las texturas** de los `.glb` (figura 1, panel 3), pero sí respeta el color que se le asigna a cada objeto con `setColor`. Por eso cada modelo se dividió en **piezas de un solo color**:

1. Se muestrea la textura en la coordenada UV del centro de cada cara.
2. Los colores de todas las caras se agrupan con **k-means** en *k* colores (*k* = 2 a 7 según el modelo).
3. Un **filtro de mayoría entre caras vecinas** (3 pasadas) quita los puntos sueltos de otro color.
4. Cada grupo se exporta como un STL con su color en `partes.json`.

En las frutas se usó una paleta realista ordenada por brillo, porque el color promedio de la textura salía apagado. La botella se dividió por material: vidrio al 55 % de opacidad, etiqueta y tapa.

[![Modelos por piezas de color]({{ '/assets/img/ambiente/modelos-piezas-color.png' | relative_url }})]({{ '/assets/img/ambiente/modelos-piezas-color.png' | relative_url }})

**Figura 5:** Los siete modelos ya divididos en piezas de color, tal como se cargan en RoboDK.

### 2.4 Reducción de triángulos

La escena original pasaba de un millón de triángulos (solo la manzana tenía 775 mil). RoboDK vuelve a dibujar la escena en cada `setJoints`, así que una escena pesada hace lenta la simulación. Se redujo con decimación por error cuadrático (`fast_simplification`):

| Modelo | Piezas | Triángulos finales |
|:--|:--:|--:|
| Persona | 7 | 29 999 |
| Botella | 3 | 3 806 |
| Manzana | 3 | 3 000 |
| Plátano | 3 | 2 500 |
| Escritorio | 3 | 2 032 |
| Bote | 2 | 1 070 |
| Naranja | 2 | 1 002 |
| **Total** | **23** | **≈ 43 400** |

{: .note }
> La primera reducción se hizo **pieza por pieza** y abrió huecos entre colores; en la persona se perdieron las puntas de los dedos y partes de la cara. La versión final reduce **toda la superficie a la vez** y después reparte las caras entre los colores con un KD-tree sobre la malla original: no quedan huecos y ninguna zona se desvía más de 1 cm (6 mm en la mano).

### 2.5 Armado en RoboDK

`crear_escenario_UR15.m` arma la estación con la API de RoboDK para MATLAB:

- Borra los objetos de versiones anteriores (se puede correr varias veces).
- Coloca la base del UR15 a 750 mm sobre un pedestal generado por código.
- Agrega la **pinza** como herramienta (`AddTool`), con su cuerpo y dos dedos que `RoboDK_escena_UR15` abre y cierra.
- Carga cada modelo con `modelo_color`: la pieza más grande es el objeto principal y las demás cuelgan de ella, así que al mover el objeto se mueven todas.
- Las frutas y la botella cuelgan de `UR15 Base`; el escritorio, la persona y el bote quedan en coordenadas de la estación.
- Lleva el robot a HOME `[0 −90 −90 −90 90 180]°`, la misma condición inicial del integrador de Simulink.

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

## 3) Escena en 3D

Arrastra para girar y usa la rueda para acercar. Son los mismos STL de color que carga RoboDK. El UR15 es un **esquema aproximado** en HOME (cilindros sobre los ejes DH), porque el modelo del robot es de la biblioteca de RoboDK.

<div class="stl-viewer stl-viewer--tall" data-assembly="{{ '/assets/stl/escena/escena.json' | relative_url }}" data-base="{{ '/assets/stl/escena/' | relative_url }}"></div>

**Figura 6:** Escena completa en coordenadas de la estación [mm].

---

## 4) Reiniciar el ambiente

Durante las pruebas los objetos quedan en la mano, en el bote o a un lado del escritorio. Para volver al inicio:

1. Detén Simulink.
2. Corre `reset_ambiente_UR15` en MATLAB: limpia las variables persistentes, regresa los objetos a su lugar, abre la pinza, borra el comando pendiente y lleva el robot a HOME.
3. Si cambiaste modelos o la escena se ve mal, corre de nuevo `crear_escenario_UR15`.

Al arrancar, el bloque de trayectorias de Simulink también hace un reset de la escena (`RoboDK_escena_UR15(-1, 1)`), así que cada simulación empieza con los objetos en su lugar.

---

## 5) Créditos de los modelos

| Modelo | Autor | Licencia |
|:--|:--|:--|
| [Apple](https://sketchfab.com/3d-models/apple-da0cfd4c6a4e41c5aaf06797b463235b) | Moshe Caine | CC BY 4.0 |
| [Banana](https://sketchfab.com/3d-models/banana-e0c2951ac0ca47b8978b2a6eca426c3f) | ShekhirevaVictoria | CC BY 4.0 |
| [Orange](https://sketchfab.com/3d-models/orange-d86ab3f2c9934fb79bd82458fcd350a9) | RPSebb | Sketchfab Standard |
| [Ruski Standard vodka](https://sketchfab.com/3d-models/ruski-standard-vodka-5555de9eedb045ecb30f9039a7b17711) | lapologia | CC BY 4.0 |
| [Table](https://sketchfab.com/3d-models/table-d56481de55aa48f182a2c8c3105df5fb) | RedHorn | CC BY 4.0 |
| [Trash Can](https://sketchfab.com/3d-models/trash-can-0ad3407cd8104ba58f71885c0e58ca9a) | Yury Misiyuk | CC BY 4.0 |
| [Wladimir P.](https://sketchfab.com/3d-models/wladimir-p-2c7fdb9d20cd4c9199b17d4d32bee268) | jamray747 | CC BY 4.0 |

Los modelos se modificaron (escala, pose, división por color y reducción de triángulos). La pinza y el pedestal se generaron por código.
