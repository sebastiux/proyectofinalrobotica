---
layout: default
title: "Código: voz en Python"
nav_order: 7
math: true
---

# Implementación de la interfaz de voz en Python

`hmi_voz.py` constituye la interfaz entre el operador y el sistema de control. Sus funciones son:

- adquirir la señal de audio;
- reconocer localmente un vocabulario cerrado en ruso;
- transmitir el comando al modelo de Simulink;
- exponer el estado de cada componente, para diagnosticar fallas durante la operación.

Archivo fuente: [`UR15_proyecto/hmi_voz.py`](https://github.com/sebastiux/proyectofinalrobotica/blob/main/UR15_proyecto/hmi_voz.py)

---

## 1. Decisiones de diseño

**Tabla 1.** Decisiones de diseño y alternativas consideradas.

| Decisión | Alternativa descartada | Justificación |
|:--|:--|:--|
| Reconocimiento local con **Vosk** (`vosk-model-small-ru-0.22`, 45 MB) | Servicios de reconocimiento en la nube | Independencia de la red y baja latencia; el modelo compacto es suficiente para cinco palabras |
| **Gramática cerrada** (`банан, яблоко, апельсин, мусор, водка, [unk]`) | Transcripción libre con búsqueda de palabras clave | Restringe la hipótesis del decodificador al vocabulario de comandos, reduce los falsos positivos y tolera variaciones de pronunciación |
| **Reconocedor libre en paralelo** | Reconocedor único | Permite visualizar en tiempo real lo que el modelo percibe, como retroalimentación al operador |
| **Comunicación por archivo** (`comando_voz.txt`) | `udpport` de MATLAB | `udpport` requiere el Instrument Control Toolbox; el archivo funciona en cualquier instalación |
| **Escritura atómica** (`.tmp` + `os.replace`) | Escritura directa | Impide que MATLAB lea un archivo parcialmente escrito |
| **Latido** (`estado_matlab.txt`) | Comunicación unidireccional | Permite inferir si el modelo de control está activo y si consumió el comando |
| Interfaz en **ruso** | Español | Corresponde al idioma del operador |

## 2. Arquitectura del programa

```mermaid
flowchart TB
    subgraph HILOS["Hilos de trabajo (threading)"]
        CM["CargarModelo<br/>carga asíncrona del modelo"]
        MV["MotorVoz<br/>audio → dos reconocedores"]
        PM["PruebaMic<br/>grabación de 3 s, nivel y reproducción"]
        BM["BuscarMic<br/>barrido de dispositivos (0.8 s c/u)"]
    end
    CM -->|eventos| Q[["Cola de eventos"]]
    MV -->|"nivel, parcial, final,<br/>libre_parcial, libre_final"| Q
    PM -->|"prueba, nivel"| Q
    BM -->|"busqueda_fin"| Q
    Q --> UI["Hilo de interfaz (tkinter)<br/>ciclo de 100 ms"]
    UI -->|"palabra → código"| F["comando_voz.txt"]
    L["estado_matlab.txt<br/>(latido de MATLAB)"] --> UI
```

**Figura 1.** Arquitectura concurrente. Los hilos de trabajo no acceden a los elementos gráficos: publican eventos en una cola que el hilo de interfaz procesa cada 100 ms, lo que evita bloquear la ventana durante la carga del modelo o la adquisición.

[![HMI en ruso]({{ '/assets/img/hmi/hmi-ruso.png' | relative_url }})]({{ '/assets/img/hmi/hmi-ruso.png' | relative_url }})

**Figura 2.** Interfaz de usuario:

- **Parte superior:** indicadores de estado del modelo, el micrófono, MATLAB y el último comando.
- **Parte central:** selección del micrófono, resultado del reconocedor con gramática y transcripción libre.
- **Parte inferior:** comandos manuales y bitácora.

## 3. Reconocimiento de voz

`MotorVoz` adquiere bloques de audio de 0.25 s y alimenta con ellos dos reconocedores en paralelo:

```python
# Palabras que reconoce el micrófono -> comando
VOZ = {"банан": 1, "яблоко": 2, "апельсин": 3, "мусор": 4, "водка": 5}

rec = KaldiRecognizer(self.modelo, fs, json.dumps(list(VOZ) + ["[unk]"], ensure_ascii=False))
libre = KaldiRecognizer(self.modelo, fs)          # sin gramática: transcribe todo
...
while not self.parar.is_set():
    datos = audio.get(timeout=0.3)
    self.eventos.put(("nivel", nivel_pico(datos)))
    if libre.AcceptWaveform(datos):                    # transcripción libre (solo se muestra)
        texto = json.loads(libre.Result()).get("text", "")
        if texto:
            self.eventos.put(("libre_final", texto))
    if rec.AcceptWaveform(datos):                      # gramática cerrada (dispara el comando)
        texto = json.loads(rec.Result()).get("text", "")
        if texto:
            self.eventos.put(("final", texto))
```

El símbolo `[unk]` permite al decodificador rechazar una emisión ajena al vocabulario, en lugar de forzar la palabra más próxima. Cada resultado final se traduce a un código numérico:

```python
elif tipo == "final":
    cmd = next((c for p, c in VOZ.items() if p in dato), None)
    if cmd:
        self.enviar(cmd, f"голос: '{dato}'")
    else:
        self.lbl_final.config(text=f"'{dato}' (не команда)", fg=WARN)
```

## 4. Robustez de la adquisición de audio

Los micrófonos integrados de computadoras portátiles presentaron diversas anomalías. La interfaz las mitiga o las diagnostica con los siguientes mecanismos:

- **Negociación del formato.** `abrir_entrada` prueba la frecuencia nativa y 48 000, 44 100 y 16 000 Hz, con 1, 2 o el máximo número de canales, hasta abrir el flujo.
- **Reducción multicanal.** En arreglos de micrófonos, algunos canales llegan en silencio; `a_mono` selecciona en cada bloque el canal de mayor amplitud.
- **Identificación de la API de audio** (MME, WASAPI) y del número de canales de cada dispositivo.
- **Prueba de entrada.** Graba 3 s con transcripción en vivo, calcula el valor pico y el RMS, emite un dictamen (sin señal, señal débil o señal adecuada) y reproduce la grabación.
- **Búsqueda automática.** Evalúa cada dispositivo durante 0.8 s mientras el operador habla y selecciona el que registra señal.
- **Detección de silencio.** Si no se registra nivel durante 3 s, emite una advertencia sobre el volumen o los permisos del sistema operativo.

```python
def a_mono(datos: bytes, ch: int) -> bytes:
    """De varios canales a uno: se queda con el canal más fuerte del bloque
    (en arreglos de micrófonos de laptop a veces un canal viene en silencio)."""
    if ch == 1:
        return datos
    a = array("h", datos)
    canales = [a[c::ch] for c in range(ch)]
    mejor = max(canales, key=lambda x: max((abs(v) for v in x), default=0))
    return mejor.tobytes()
```

{: .note }
> Durante las pruebas, el micrófono integrado no entregaba señal aunque el sistema operativo reportaba su uso por Python. La prueba de entrada emitió el dictamen *«НЕТ СИГНАЛА: микрофон выключен»* (figura 2). La causa fue el silenciamiento del micrófono mediante la tecla de hardware.

## 5. Protocolo de comunicación con MATLAB

La comunicación sigue un esquema de **buzón de capacidad unitaria**: la desaparición del archivo constituye el acuse de recibo.

```mermaid
sequenceDiagram
    participant H as HMI (Python)
    participant F as comando_voz.txt
    participant M as leer_comando_voz.m (Simulink)
    participant B as estado_matlab.txt
    loop cada 1 s
        M->>B: "MATLAB escuchando"
    end
    H->>F: escritura en .tmp y os.replace()
    Note over H: estado: en espera de MATLAB
    M->>F: lectura (10 Hz) y eliminación
    H->>H: archivo ausente → comando recibido
```

**Figura 3.** Protocolo de intercambio por archivos.

**Emisión (Python):** escritura atómica.

```python
def enviar(self, cmd, origen):
    tmp = ARCHIVO_CMD + ".tmp"
    with open(tmp, "w") as f:
        f.write(str(cmd))
    os.replace(tmp, ARCHIVO_CMD)          # aparece completo o no aparece
    self.cmd_pendiente = (cmd, time.time())
```

**Recepción (MATLAB, `leer_comando_voz.m`, invocada por el bloque de trayectorias):** lectura no bloqueante y emisión del latido.

```matlab
if toc(t_latido) > 1
    escribir_latido(latido);          % la HMI sabe que Simulink está corriendo
    t_latido = tic;
end
cmd = 0;
quiere_descartar = nargin > 0 && descartar;
if ~quiere_descartar && toc(t_rev) < 0.1, return; end   % revisa el archivo 10 veces/s (no cada 8 ms)
t_rev = tic;
if ~isfile(archivo), return; end
if quiere_descartar
    delete(archivo);
    return
end
try
    cmd = str2double(strtrim(fileread(archivo)));
    delete(archivo);
catch
    cmd = 0;          % la HMI lo estaba escribiendo: se lee en el siguiente paso
end
if isnan(cmd) || cmd < 1 || cmd > 5, cmd = 0; end
```

**Tabla 2.** Interpretación del latido en la interfaz.

| Condición | Indicación (traducción) |
|:--|:--|
| `estado_matlab.txt` inexistente | Sin señal: iniciar la simulación en Simulink |
| Latido con antigüedad < 3 s | MATLAB a la escucha de comandos |
| Latido con antigüedad ≥ 3 s | Sin señal desde hace *N* s: simulación detenida o con error |
| Comando pendiente y MATLAB activo | En cola: el robot ejecuta el comando anterior |
| Comando pendiente y MATLAB inactivo | MATLAB no lee el archivo: verificar el directorio de trabajo |

## 6. Instalación y ejecución

1. Instalar las dependencias: `pip install vosk sounddevice`.
2. Descargar [`vosk-model-small-ru-0.22`](https://alphacephei.com/vosk/models) y descomprimirlo en `UR15_proyecto/`.
3. Ejecutar `python hmi_voz.py` desde el mismo directorio que `leer_comando_voz.m` y el modelo de Simulink.
4. Seleccionar el micrófono, verificarlo con *Проверить вход* (probar entrada) e iniciar el reconocimiento (*Начать распознавание*).
5. Iniciar la simulación en Simulink: el indicador de MATLAB cambia a estado activo.
6. Emitir cualquiera de los cinco comandos, de forma verbal o mediante los botones.
