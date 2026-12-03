# UR15 · Interacción humano-robot por voz (RoboDK + MATLAB/Simulink + Python)

Proyecto final de **Control Avanzado y Robótica** (Universidad Iberoamericana, Otoño 2026) · Autor: **Carlos Ortega**. Un UR15 simulado en RoboDK atiende comandos de voz en ruso: entrega frutas en la mano de una persona, recoge lo que tiene en la mano y lo tira al bote, y lleva una botella de vodka en modo "robot borracho".

**Documentación:** https://sebastiux.github.io/proyectofinalrobotica/

## Contenido del sitio

| Página | Archivo | Qué documenta |
|:--|:--|:--|
| Proyecto | `index.md` | Objetivo, requisitos, arquitectura |
| Interacción humano-robot | `01-interaccion-humano-robot.md` | Escenario, comandos, seguridad, retroalimentación |
| Ambiente virtual | `02-ambiente-virtual.md` | Generación de la escena de RoboDK (modelos, pose, color, decimación) con visor 3D |
| Cinemática y control | `03-cinematica-control.md` | DH, cinemática directa, jacobiano, control, CI con 2 orientaciones |
| Trayectorias: proceso con IA | `04-trayectorias-ia.md` | Diseño, verificación por simulación e iteraciones |
| Código: Simulink | `05-simulink.md` | Bloques del modelo y funciones de RoboDK |
| Código: voz en Python | `06-voz-python.md` | HMI, Vosk, protocolo con MATLAB |
| Ejecución y resultados | `07-resultados.md` | Cómo correrlo, resultados, problemas, conclusiones |

## Dónde están los archivos

| Qué | Dónde |
|:--|:--|
| Proyecto (MATLAB, Simulink, Python, modelos) | `UR15_proyecto/` |
| Imágenes de la documentación | `assets/img/` |
| STL de la escena para el visor 3D | `assets/stl/escena/` |
| Visor 3D (three.js) | `assets/js/stl-viewer.js` |
| Estilos | `assets/css/custom.css` |

## Publicar cambios

1. Editar los `*.md` o `assets/` y subir el cambio a la rama que publica GitHub Pages.
2. GitHub Pages compila con Jekyll y [Just the Docs](https://just-the-docs.com/); el avance se ve en **Actions → pages build and deployment**.
3. La configuración (URL, `baseurl`, Mermaid, callouts, archivos excluidos) está en `_config.yml`.
