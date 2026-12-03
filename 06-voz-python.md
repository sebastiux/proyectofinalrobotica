---
layout: default
title: "Código: voz en Python"
nav_order: 7
---

# Código: control por voz en Python

`hmi_voz.py` es la interfaz con la persona: escucha el micrófono, reconoce las cinco palabras en ruso **sin internet** y le avisa a MATLAB qué comando se pidió. También muestra si cada parte del sistema está funcionando, porque en una demostración lo primero que falla suele ser el micrófono.

Archivo completo: [`UR15_proyecto/hmi_voz.py`](https://github.com/sebastiux/proyectofinalrobotica/blob/main/UR15_proyecto/hmi_voz.py)

---

## 1) Decisiones de diseño

| Decisión | Alternativa descartada | Por qué |
|:--|:--|:--|
| **Vosk** con el modelo `vosk-model-small-ru-0.22` (45 MB) | Reconocimiento en la nube | Funciona sin internet y con poca latencia; el modelo pequeño basta para cinco palabras |
| **Gramática cerrada** (`банан, яблоко, апельсин, мусор, водка, [unk]`) | Transcribir todo y buscar la palabra | El reconocedor solo puede elegir entre los comandos: casi no hay falsos positivos y tolera acentos |
| **Un segundo reconocedor libre** en paralelo | Solo la gramática | Muestra en vivo qué está oyendo el modelo; si no entiende, la persona lo ve |
| **Archivo de texto** `comando_voz.txt` como canal | `udpport` de MATLAB | `udpport` requiere el Instrument Control Toolbox; un archivo funciona en cualquier instalación |
| **Escritura atómica** (`.tmp` + `os.replace`) | Escribir directo | MATLAB nunca lee un archivo a medio escribir |
| **Latido** `estado_matlab.txt` | Ninguna confirmación | La HMI sabe si Simulink está corriendo y si ya consumió el comando |
| Interfaz **en ruso** | Español | Quien da las órdenes habla ruso: debe entender los mensajes de estado |

## 2) Arquitectura del programa

```mermaid
flowchart TB
    subgraph HILOS["Hilos de trabajo (threading)"]
        CM["CargarModelo<br/>carga Vosk sin bloquear la ventana"]
        MV["MotorVoz<br/>micrófono → 2 reconocedores"]
        PM["PruebaMic<br/>graba 3 s, mide nivel, reproduce"]
        BM["BuscarMic<br/>prueba cada micrófono 0.8 s"]
    end
    CM -->|eventos| Q[["Cola de eventos"]]
    MV -->|"nivel, parcial, final,<br/>libre_parcial, libre_final"| Q
    PM -->|"prueba, nivel"| Q
    BM -->|"busqueda_fin"| Q
    Q --> UI["Hilo de la interfaz (tkinter)<br/>ciclo cada 100 ms"]
    UI -->|"palabra → número"| F["comando_voz.txt"]
    L["estado_matlab.txt<br/>(latido de MATLAB)"] --> UI
```

**Figura 1:** Los hilos nunca tocan la ventana: mandan eventos a una cola y la interfaz los procesa cada 100 ms. Así la ventana no se congela mientras se carga el modelo o se graba.

[![HMI en ruso]({{ '/assets/img/hmi/hmi-ruso.png' | relative_url }})]({{ '/assets/img/hmi/hmi-ruso.png' | relative_url }})

**Figura 2:** La HMI. Arriba, el estado del modelo, el micrófono, MATLAB y el último comando; en medio, el micrófono, lo que reconoce la gramática y la transcripción libre; abajo, los botones manuales y la bitácora.

## 3) Reconocimiento de voz

`MotorVoz` abre el micrófono y alimenta **dos reconocedores** con cada bloque de audio de 0.25 s:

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

La palabra `[unk]` le permite al reconocedor decir "no es ningún comando" en vez de forzar la palabra más parecida. Cuando llega un resultado final, la interfaz lo traduce a número:

```python
elif tipo == "final":
    cmd = next((c for p, c in VOZ.items() if p in dato), None)
    if cmd:
        self.enviar(cmd, f"голос: '{dato}'")
    else:
        self.lbl_final.config(text=f"'{dato}' (не команда)", fg=WARN)
```

## 4) Un micrófono que no falla en la demostración

Los micrófonos de laptop dieron varios problemas, y la HMI los resuelve o los diagnostica:

- **Combinación de canales y frecuencia.** `abrir_entrada` prueba la frecuencia por defecto, 48 000, 44 100 y 16 000 Hz con 1, 2 o todos los canales, hasta que una abre.
- **Arreglos multicanal.** En algunos arreglos de micrófonos un canal llega en silencio: `a_mono` se queda con el canal más fuerte de cada bloque.
- **API de audio.** El selector muestra la API de cada entrada (MME, WASAPI…) y sus canales.
- **«🎤 Проверить вход» (probar entrada).** Graba 3 s mostrando la transcripción en vivo, calcula pico y RMS, da un veredicto (*sin señal / muy bajo / buena señal*) y reproduce la grabación.
- **«🔍 Найти рабочий» (buscar uno que funcione).** Prueba cada micrófono 0.8 s mientras la persona habla y elige el que recibe señal.
- **Aviso de silencio.** Si en 3 s no hay nivel, avisa que revise el volumen o los permisos de Windows.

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
> En las pruebas, el micrófono interno no daba señal aunque Windows mostraba que Python lo estaba usando. La prueba de entrada dio *«НЕТ СИГНАЛА: микрофон выключен»* (figura 2): era la **tecla de silencio del micrófono** de la laptop.

## 5) Protocolo con MATLAB

La comunicación es un **buzón de un solo mensaje**:

```mermaid
sequenceDiagram
    participant H as HMI (Python)
    participant F as comando_voz.txt
    participant M as leer_comando_voz.m (Simulink)
    participant B as estado_matlab.txt
    loop cada 1 s
        M->>B: "MATLAB escuchando"
    end
    H->>F: escribe "2" en .tmp y os.replace()
    Note over H: estado: "в очереди / ждём MATLAB"
    M->>F: lee (10 veces/s) y borra
    H->>H: ve que el archivo ya no existe → "получено MATLAB"
```

**Figura 3:** Protocolo por archivos. Que el archivo desaparezca es la confirmación de que MATLAB recibió el comando.

**Lado Python**: escritura atómica.

```python
def enviar(self, cmd, origen):
    tmp = ARCHIVO_CMD + ".tmp"
    with open(tmp, "w") as f:
        f.write(str(cmd))
    os.replace(tmp, ARCHIVO_CMD)          # aparece completo o no aparece
    self.cmd_pendiente = (cmd, time.time())
```

**Lado MATLAB** (`leer_comando_voz.m`, lo llama el bloque de trayectorias): lectura sin bloquear y latido.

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

La HMI interpreta el latido así:

| Situación | Lo que muestra la HMI |
|:--|:--|
| No existe `estado_matlab.txt` | *Сигнала ещё нет: нажмите Run в Simulink* (todavía no hay señal: dale Run a Simulink) |
| Latido de hace menos de 3 s | *Слушает команды* (escuchando comandos) |
| Latido viejo | *Нет сигнала N с → Simulink остановлен или ошибка?* (¿Simulink detenido o con error?) |
| Comando pendiente y MATLAB vivo | *в очереди: робот выполняет предыдущую команду* (en cola: el robot termina el comando anterior) |
| Comando pendiente y MATLAB sin latido | *MATLAB не читает (Simulink запущен в этой же папке?)* (MATLAB no lee: ¿Simulink corre en esta carpeta?) |

## 6) Instalación y uso

1. Instala las dependencias: `pip install vosk sounddevice`.
2. Descarga [`vosk-model-small-ru-0.22`](https://alphacephei.com/vosk/models) y descomprímelo dentro de `UR15_proyecto/`.
3. Corre `python hmi_voz.py` **desde la misma carpeta** que `leer_comando_voz.m` y el `.slx`.
4. Elige el micrófono, usa **🎤 Проверить вход** para probarlo y presiona *Начать распознавание* (iniciar reconocimiento).
5. Dale Run al Simulink: el indicador de MATLAB se pone en verde.
6. Di una de las cinco palabras o usa los botones de colores.
