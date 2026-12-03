"""hmi_voz.py - ЧМИ (HMI) голосовых команд для UR15 / HMI de comandos de voz para el UR15

Interfaz en ruso. Reconoce (Vosk, sin internet) y deja el número en comando_voz.txt,
que MATLAB lee con leer_comando_voz.m:
    банан 1 | яблоко 2 | апельсин 3 | мусор 4 (basura) | водка 5

Uso:
    pip install vosk sounddevice
    python hmi_voz.py
Va en la misma carpeta que leer_comando_voz.m y el modelo vosk-model-small-ru-0.22.
"""
import json
import os
import queue
import socket
import threading
import time
import tkinter as tk
from array import array
from tkinter import ttk, scrolledtext

CARPETA = os.path.dirname(os.path.abspath(__file__))
ARCHIVO_CMD = os.path.join(CARPETA, "comando_voz.txt")
ARCHIVO_LATIDO = os.path.join(CARPETA, "estado_matlab.txt")
MODELO_DEFAULT = os.path.join(CARPETA, "vosk-model-small-ru-0.22")

# Palabras que reconoce el micrófono -> comando
VOZ = {"банан": 1, "яблоко": 2, "апельсин": 3, "мусор": 4, "водка": 5}
NOMBRES = {1: "БАНАН", 2: "ЯБЛОКО", 3: "АПЕЛЬСИН", 4: "МУСОР", 5: "ВОДКА"}
COLORES = {1: "#d4ac0d", 2: "#c0392b", 3: "#e67e22", 4: "#2e5e3e", 5: "#5d6d7e"}
OK, WARN, ERR, OFF = "#2e7d32", "#ef6c00", "#c62828", "#757575"


def nivel_pico(datos: bytes) -> float:
    muestras = array("h", datos)
    return max((abs(s) for s in muestras), default=0) / 32768


def a_mono(datos: bytes, ch: int) -> bytes:
    """De varios canales a uno: se queda con el canal más fuerte del bloque
    (en arreglos de micrófonos de laptop a veces un canal viene en silencio)."""
    if ch == 1:
        return datos
    a = array("h", datos)
    canales = [a[c::ch] for c in range(ch)]
    mejor = max(canales, key=lambda x: max((abs(v) for v in x), default=0))
    return mejor.tobytes()


def abrir_entrada(sd, dispositivo, bloque_s):
    """Abre el micrófono probando varias combinaciones de canales y frecuencia.
    Devuelve (stream, cola_mono, fs, canales, info). Los datos de la cola ya son mono int16."""
    info = sd.query_devices(dispositivo, "input")
    max_ch = max(1, int(info["max_input_channels"]))
    frecuencias = []
    for f in (int(info["default_samplerate"]), 48000, 44100, 16000):
        if f not in frecuencias:
            frecuencias.append(f)
    canales = sorted({1, min(2, max_ch), max_ch})
    cola = queue.Queue()
    ultimo = None
    for fs in frecuencias:
        for ch in canales:
            def callback(indata, frames, t, status, ch=ch):
                cola.put(a_mono(bytes(indata), ch))
            try:
                st = sd.RawInputStream(samplerate=fs, blocksize=int(fs * bloque_s), dtype="int16",
                                       channels=ch, device=dispositivo, callback=callback)
                st.start()
                return st, cola, fs, ch, info
            except Exception as e:
                ultimo = e
    raise RuntimeError(f"no se pudo abrir ({ultimo})")


def nombre_api(sd, info):
    try:
        return sd.query_hostapis(info["hostapi"])["name"]
    except Exception:
        return "?"


class CargarModelo(threading.Thread):
    def __init__(self, ruta, eventos):
        super().__init__(daemon=True)
        self.ruta, self.eventos = ruta, eventos

    def run(self):
        try:
            from vosk import Model, SetLogLevel
        except (ImportError, OSError) as e:
            self.eventos.put(("error_modelo", f"Нет библиотеки vosk ({e}). pip install vosk"))
            return
        SetLogLevel(-1)
        if not os.path.isdir(os.path.join(self.ruta, "am")):
            self.eventos.put(("error_modelo", f"Модель не найдена: {self.ruta} (нужны папки am, conf, graph, ivector)"))
            return
        try:
            self.eventos.put(("modelo_ok", Model(self.ruta)))
        except Exception as e:
            self.eventos.put(("error_modelo", f"Не удалось загрузить модель: {e}"))


class MotorVoz(threading.Thread):
    """Lee el micrófono elegido, calcula el nivel y reconoce con la gramática cerrada."""

    def __init__(self, modelo, dispositivo, eventos):
        super().__init__(daemon=True)
        self.modelo, self.dispositivo, self.eventos = modelo, dispositivo, eventos
        self.parar = threading.Event()

    def run(self):
        st = None
        try:
            import sounddevice as sd
            from vosk import KaldiRecognizer
            st, audio, fs, ch, info = abrir_entrada(sd, self.dispositivo, 0.25)
            rec = KaldiRecognizer(self.modelo, fs, json.dumps(list(VOZ) + ["[unk]"], ensure_ascii=False))
            libre = KaldiRecognizer(self.modelo, fs)          # sin gramática: transcribe todo
            self.eventos.put(("mic_ok", f"{info['name']} [{nombre_api(sd, info)}] @ {fs} Гц, {ch} кан."))
            while not self.parar.is_set():
                try:
                    datos = audio.get(timeout=0.3)
                except queue.Empty:
                    continue
                self.eventos.put(("nivel", nivel_pico(datos)))
                if libre.AcceptWaveform(datos):
                    texto = json.loads(libre.Result()).get("text", "")
                    if texto:
                        self.eventos.put(("libre_final", texto))
                else:
                    self.eventos.put(("libre_parcial", json.loads(libre.PartialResult()).get("partial", "")))
                if rec.AcceptWaveform(datos):
                    texto = json.loads(rec.Result()).get("text", "")
                    if texto:
                        self.eventos.put(("final", texto))
                else:
                    self.eventos.put(("parcial", json.loads(rec.PartialResult()).get("partial", "")))
        except Exception as e:
            self.eventos.put(("error_mic", f"Ошибка микрофона: {e}"))
        finally:
            if st is not None:
                st.stop(); st.close()


class PruebaMic(threading.Thread):
    """Graba 3 s mostrando en vivo lo que entiende el modelo, mide el nivel y reproduce la grabación."""

    def __init__(self, dispositivo, modelo, eventos):
        super().__init__(daemon=True)
        self.dispositivo, self.modelo, self.eventos = dispositivo, modelo, eventos

    def run(self):
        try:
            import sounddevice as sd
            st, audio, fs, ch, info = abrir_entrada(sd, self.dispositivo, 0.125)
            libre = None
            if self.modelo is not None:
                from vosk import KaldiRecognizer
                libre = KaldiRecognizer(self.modelo, fs)
            else:
                self.eventos.put(("log", "Модель не загружена: проверяю только уровень (нажмите 'Начать распознавание', чтобы увидеть текст)"))
            self.eventos.put(("log", f"Проверка [{nombre_api(sd, info)}, {fs} Гц, {ch} кан.]: говорите 3 секунды..."))
            bloques = []
            try:
                fin = time.time() + 3.0
                while time.time() < fin:
                    try:
                        datos = audio.get(timeout=0.3)
                    except queue.Empty:
                        continue
                    bloques.append(datos)
                    self.eventos.put(("nivel", nivel_pico(datos)))
                    if libre is not None:
                        if libre.AcceptWaveform(datos):
                            texto = json.loads(libre.Result()).get("text", "")
                            if texto:
                                self.eventos.put(("libre_final", texto))
                        else:
                            self.eventos.put(("libre_parcial", json.loads(libre.PartialResult()).get("partial", "")))
            finally:
                st.stop(); st.close()
            if libre is not None:
                texto = json.loads(libre.FinalResult()).get("text", "")
                if texto:
                    self.eventos.put(("libre_final", texto))
                self.eventos.put(("log", f"Модель поняла: '{texto}'" if texto else "Модель ничего не поняла"))

            b = b"".join(bloques)
            muestras = array("h", b)
            pico = nivel_pico(b)
            sub = muestras[::4]
            rms = (sum(x * x for x in sub) / max(1, len(sub))) ** 0.5 / 32768
            if pico < 0.01:
                veredicto = "НЕТ СИГНАЛА: микрофон выключен, без разрешения Windows или выбран не тот"
            elif pico < 0.08:
                veredicto = "СЛИШКОМ ТИХО: увеличьте громкость микрофона в Windows или говорите ближе"
            else:
                veredicto = "СИГНАЛ ХОРОШИЙ"
            self.eventos.put(("prueba", f"Пик {pico*100:.0f}%, RMS {rms*100:.1f}% -> {veredicto}"))
            self.eventos.put(("log", "Воспроизведение записи..."))
            with sd.RawOutputStream(samplerate=fs, channels=1, dtype="int16") as salida:
                salida.write(b)
        except Exception as e:
            self.eventos.put(("prueba", f"Ошибка проверки: {e}"))
        self.eventos.put(("prueba_fin", None))


class BuscarMic(threading.Thread):
    """Prueba cada micrófono 0.8 s y reporta cuál recibe señal (hay que hablar o hacer ruido)."""

    def __init__(self, dispositivos, eventos):
        super().__init__(daemon=True)
        self.dispositivos, self.eventos = dispositivos, eventos

    def run(self):
        try:
            import sounddevice as sd
        except (ImportError, OSError) as e:
            self.eventos.put(("log", f"Нет доступа к звуку: {e}"))
            self.eventos.put(("busqueda_fin", None))
            return
        resultados = []
        for k, (idx, nombre) in enumerate(self.dispositivos):
            pico, detalle = -1.0, ""
            try:
                st, audio, fs, ch, info = abrir_entrada(sd, idx, 0.1)
                try:
                    fin = time.time() + 0.8; datos = b""
                    while time.time() < fin:
                        try:
                            datos += audio.get(timeout=0.3)
                        except queue.Empty:
                            pass
                finally:
                    st.stop(); st.close()
                pico = nivel_pico(datos)
                detalle = f"{pico*100:.1f}% ({fs} Гц, {ch} кан.)"
            except Exception as e:
                detalle = f"ошибка: {e}"
            resultados.append((pico, k))
            self.eventos.put(("log", f"  {nombre}: {detalle}"))
        mejor = max(resultados, default=(-1, None))
        self.eventos.put(("busqueda_fin", mejor[1] if mejor[0] >= 0.01 else None))


class HMI:
    def __init__(self, root):
        self.root = root
        root.title("ЧМИ UR15 — голосовые команды")
        root.geometry("980x800")
        self.eventos = queue.Queue()
        self.modelo = None
        self.motor = None
        self.escuchando = False
        self.probando = False
        self.cmd_pendiente = None
        self.niveles = []              # (instante, nivel) de los últimos 3 s
        self.t_ultimo_audio = 0.0
        self.nombre_mic = ""
        self.mics = []

        # ---------- Estado ----------
        marco = ttk.LabelFrame(root, text="Состояние")
        marco.pack(fill="x", padx=10, pady=6)
        self.ind = {}
        for fila, (clave, texto) in enumerate([
                ("modelo", "Модель Vosk"), ("mic", "Микрофон"),
                ("matlab", "MATLAB / Simulink"), ("cmd", "Последняя команда")]):
            ttk.Label(marco, text=texto + ":", width=20).grid(row=fila, column=0, sticky="w", padx=6, pady=2)
            punto = tk.Label(marco, text="●", fg=OFF, font=("Segoe UI", 14))
            punto.grid(row=fila, column=1)
            lbl = ttk.Label(marco, text="-", width=78)
            lbl.grid(row=fila, column=2, sticky="w")
            self.ind[clave] = (punto, lbl)
        ttk.Label(marco, text="Уровень звука:").grid(row=4, column=0, sticky="w", padx=6, pady=4)
        self.barra = ttk.Progressbar(marco, length=460, maximum=100)
        self.barra.grid(row=4, column=1, columnspan=2, sticky="w")

        # ---------- Micrófono ----------
        conf = ttk.LabelFrame(root, text="Микрофон и модель")
        conf.pack(fill="x", padx=10, pady=6)
        ttk.Label(conf, text="Микрофон:").grid(row=0, column=0, padx=6, sticky="w")
        self.cmb_mic = ttk.Combobox(conf, width=52, state="readonly")
        self.cmb_mic.grid(row=0, column=1, padx=6, pady=3, sticky="w")
        self.cmb_mic.bind("<<ComboboxSelected>>", self.cambiar_mic)
        ttk.Button(conf, text="⟳ Обновить", command=self.cargar_microfonos).grid(row=0, column=2, padx=3)
        self.btn_prueba = ttk.Button(conf, text="🎤 Проверить вход", command=self.probar_mic)
        self.btn_prueba.grid(row=0, column=3, padx=3)
        self.btn_buscar = ttk.Button(conf, text="🔍 Найти рабочий", command=self.buscar_mic)
        self.btn_buscar.grid(row=0, column=4, padx=3)
        ttk.Label(conf, text="Модель:").grid(row=1, column=0, padx=6, sticky="w")
        self.ent_modelo = ttk.Entry(conf, width=55)
        self.ent_modelo.insert(0, MODELO_DEFAULT)
        self.ent_modelo.grid(row=1, column=1, padx=6, pady=3, sticky="w")
        self.btn_escuchar = ttk.Button(conf, text="▶ Начать распознавание", command=self.alternar_escucha)
        self.btn_escuchar.grid(row=1, column=2, columnspan=2, padx=3, sticky="we")
        self.lbl_prueba = ttk.Label(conf, text="", foreground=OFF)
        self.lbl_prueba.grid(row=2, column=0, columnspan=4, padx=6, pady=2, sticky="w")

        # ---------- Reconocimiento ----------
        rec = ttk.LabelFrame(root, text="Распознавание (банан / яблоко / апельсин / мусор / водка)")
        rec.pack(fill="x", padx=10, pady=6)
        ttk.Label(rec, text="Слышу:").grid(row=0, column=0, padx=6, sticky="w")
        self.lbl_parcial = ttk.Label(rec, text="", font=("Segoe UI", 11, "italic"), width=60)
        self.lbl_parcial.grid(row=0, column=1, sticky="w")
        ttk.Label(rec, text="Распознано:").grid(row=1, column=0, padx=6, sticky="w")
        self.lbl_final = tk.Label(rec, text="", font=("Segoe UI", 16, "bold"))
        self.lbl_final.grid(row=1, column=1, sticky="w", pady=4)

        # ---------- Lo que entiende el modelo (transcripción libre) ----------
        lib = ttk.LabelFrame(root, text="Что понимает модель (свободная речь, в реальном времени)")
        lib.pack(fill="x", padx=10, pady=6)
        self.lbl_libre = ttk.Label(lib, text="", font=("Segoe UI", 11, "italic"), foreground="#1565c0")
        self.lbl_libre.pack(fill="x", padx=6)
        self.txt_libre = scrolledtext.ScrolledText(lib, height=4, font=("Segoe UI", 10))
        self.txt_libre.pack(fill="x", padx=6, pady=3)

        # ---------- Comando manual ----------
        man = ttk.LabelFrame(root, text="Ручная команда")
        man.pack(fill="x", padx=10, pady=6)
        for cmd in (1, 2, 3, 4, 5):
            tk.Button(man, text=NOMBRES[cmd], bg=COLORES[cmd], fg="white", width=11,
                      font=("Segoe UI", 11, "bold"),
                      command=lambda c=cmd: self.enviar(c, "кнопка")).pack(side="left", padx=4, pady=6)
        ttk.Button(man, text="Проверить RoboDK", command=self.probar_robodk).pack(side="right", padx=8)

        # ---------- Bitácora ----------
        bit = ttk.LabelFrame(root, text="Журнал / диагностика")
        bit.pack(fill="both", expand=True, padx=10, pady=6)
        self.log = scrolledtext.ScrolledText(bit, height=9, font=("Consolas", 9))
        self.log.pack(fill="both", expand=True)

        self.registrar(f"Папка: {CARPETA}")
        self.registrar("1) Начать распознавание  2) Run в Simulink  3) Ждите зелёный 'MATLAB / Simulink'")
        self.cargar_microfonos()
        self.root.after(100, self.ciclo)

    # ---------- utilidades ----------
    def registrar(self, msg):
        self.log.insert("end", time.strftime("%H:%M:%S  ") + msg + "\n")
        self.log.see("end")

    def estado(self, clave, color, texto):
        punto, lbl = self.ind[clave]
        punto.config(fg=color)
        lbl.config(text=texto)

    def dispositivo(self):
        if not self.mics:
            return None
        return self.mics[self.cmb_mic.current()][0]

    def cargar_microfonos(self):
        activo = self.motor is not None
        self.detener_motor()                           # no se puede refrescar con el micrófono abierto
        try:
            import sounddevice as sd
            try:
                sd._terminate(); sd._initialize()      # vuelve a detectar micrófonos conectados
            except Exception:
                pass
            apis = [a["name"] for a in sd.query_hostapis()]
            self.mics = [(i, f'{d["name"]} [{apis[d["hostapi"]]}, {d["max_input_channels"]} кан.]')
                         for i, d in enumerate(sd.query_devices())
                         if d["max_input_channels"] > 0 and "WDM-KS" not in apis[d["hostapi"]]]
            self.cmb_mic["values"] = [f"{i}: {n}" for i, n in self.mics]
            por_defecto = sd.default.device[0]
            idx = next((k for k, (i, _) in enumerate(self.mics) if i == por_defecto), 0)
            if self.mics:
                self.cmb_mic.current(idx)
                self.registrar(f"Найдено микрофонов: {len(self.mics)}")
            else:
                self.estado("mic", ERR, "Нет устройств ввода")
        except (ImportError, OSError) as e:
            self.mics = []
            self.estado("mic", ERR, f"Нет доступа к звуку ({e}). pip install sounddevice")
        if activo:
            self.iniciar_motor()

    # ---------- acciones ----------
    def alternar_escucha(self):
        if self.escuchando:
            self.detener_motor()
            self.escuchando = False
            self.btn_escuchar.config(text="▶ Начать распознавание")
            self.registrar("Распознавание остановлено")
            return
        if self.dispositivo() is None:
            self.registrar("Нет микрофона. Используйте ручные кнопки.")
            return
        self.escuchando = True
        self.btn_escuchar.config(text="⏸ Остановить распознавание")
        if self.modelo is None:
            self.estado("modelo", WARN, "Загрузка модели...")
            CargarModelo(self.ent_modelo.get(), self.eventos).start()
        else:
            self.iniciar_motor()

    def iniciar_motor(self):
        self.detener_motor()
        if self.escuchando and self.modelo is not None and not self.probando:
            self.t_ultimo_audio = 0.0
            self.motor = MotorVoz(self.modelo, self.dispositivo(), self.eventos)
            self.motor.start()

    def detener_motor(self):
        if self.motor is not None:
            self.motor.parar.set()
            self.motor.join(timeout=1.0)
            self.motor = None

    def cambiar_mic(self, _evento=None):
        self.registrar(f"Выбран микрофон: {self.cmb_mic.get()}")
        if self.escuchando:
            self.iniciar_motor()

    def buscar_mic(self):
        if not self.mics or self.probando:
            return
        self.probando = True
        self.btn_buscar.config(state="disabled"); self.btn_prueba.config(state="disabled")
        self.detener_motor()
        self.lbl_prueba.config(text="Поиск: говорите или хлопайте, пока проверяются все микрофоны...", foreground=WARN)
        self.registrar("Поиск рабочего микрофона (говорите без остановки):")
        BuscarMic(list(self.mics), self.eventos).start()

    def probar_mic(self):
        if self.dispositivo() is None or self.probando:
            return
        self.probando = True
        self.btn_prueba.config(state="disabled")
        self.detener_motor()                           # libera el micrófono durante la prueba
        self.lbl_prueba.config(text="Запись 3 с... говорите", foreground=WARN)
        self.txt_libre.insert("end", "\n--- проверка микрофона ---\n"); self.txt_libre.see("end")
        PruebaMic(self.dispositivo(), self.modelo, self.eventos).start()

    def enviar(self, cmd, origen):
        try:
            tmp = ARCHIVO_CMD + ".tmp"
            with open(tmp, "w") as f:
                f.write(str(cmd))
            os.replace(tmp, ARCHIVO_CMD)
        except OSError as e:
            self.registrar(f"ОШИБКА записи {ARCHIVO_CMD}: {e}")
            return
        self.cmd_pendiente = (cmd, time.time())
        self.lbl_final.config(text=NOMBRES[cmd], fg=COLORES[cmd])
        self.estado("cmd", WARN, f"{NOMBRES[cmd]} отправлено ({origen}), ждём MATLAB...")
        self.registrar(f"Команда {NOMBRES[cmd]} ({cmd}) отправлена: {origen}")

    def probar_robodk(self):
        s = socket.socket()
        s.settimeout(1.0)
        try:
            s.connect(("127.0.0.1", 20500))
            self.registrar("RoboDK: API отвечает на порту 20500")
        except OSError:
            self.registrar("RoboDK: НЕ отвечает на порту 20500 -> откройте или перезапустите RoboDK")
        finally:
            s.close()

    # ---------- ciclo de la interfaz ----------
    def ciclo(self):
        while not self.eventos.empty():
            tipo, dato = self.eventos.get()
            if tipo == "modelo_ok":
                self.modelo = dato
                self.estado("modelo", OK, f"Загружена: {os.path.basename(self.ent_modelo.get())}")
                self.registrar("Модель загружена")
                self.iniciar_motor()
            elif tipo == "error_modelo":
                self.estado("modelo", ERR, dato)
                self.registrar("ОШИБКА " + dato)
                self.escuchando = False
                self.btn_escuchar.config(text="▶ Начать распознавание")
            elif tipo == "mic_ok":
                self.nombre_mic = dato
                self.estado("mic", OK, dato)
                self.registrar(f"Микрофон открыт: {dato}")
            elif tipo == "error_mic":
                self.estado("mic", ERR, dato)
                self.registrar("ОШИБКА " + dato)
            elif tipo == "nivel":
                self.t_ultimo_audio = time.time()
                self.niveles.append((self.t_ultimo_audio, dato))
                self.barra["value"] = min(100, dato * 300)
            elif tipo == "parcial":
                self.lbl_parcial.config(text=dato)
            elif tipo == "final":
                self.lbl_parcial.config(text="")
                cmd = next((c for p, c in VOZ.items() if p in dato), None)
                if cmd:
                    self.enviar(cmd, f"голос: '{dato}'")
                else:
                    self.lbl_final.config(text=f"'{dato}' (не команда)", fg=WARN)
                    self.registrar(f"Услышано '{dato}', это не команда")
            elif tipo == "libre_parcial":
                self.lbl_libre.config(text=dato + " ▌" if dato else "")
            elif tipo == "libre_final":
                self.lbl_libre.config(text="")
                self.txt_libre.insert("end", time.strftime("%H:%M:%S  ") + dato + "\n")
                self.txt_libre.see("end")
            elif tipo == "prueba":
                color = OK if "ХОРОШИЙ" in dato else (WARN if "ТИХО" in dato else ERR)
                self.lbl_prueba.config(text=dato, foreground=color)
                self.registrar(dato)
            elif tipo == "prueba_fin":
                self.probando = False
                self.btn_prueba.config(state="normal")
                self.iniciar_motor()                   # retoma el reconocimiento si estaba activo
            elif tipo == "busqueda_fin":
                self.probando = False
                self.btn_buscar.config(state="normal"); self.btn_prueba.config(state="normal")
                if dato is None:
                    self.lbl_prueba.config(text="Ни один микрофон не дал сигнал. Проверьте Windows: Параметры звука > Ввод "
                                                "(полоска громкости), клавишу отключения микрофона, громкость.", foreground=ERR)
                    self.registrar("Сигнала нет ни на одном микрофоне")
                else:
                    self.cmb_mic.current(dato)
                    self.lbl_prueba.config(text=f"Выбран: {self.mics[dato][1]}", foreground=OK)
                    self.registrar(f"Лучший микрофон: {self.mics[dato][1]}")
                self.iniciar_motor()
            elif tipo == "log":
                self.registrar(dato)

        # micrófono: sin datos / en silencio los últimos 3 s / con señal
        ahora = time.time()
        self.niveles = [(t, n) for t, n in self.niveles if ahora - t < 3]
        if self.motor is not None and self.t_ultimo_audio:
            if ahora - self.t_ultimo_audio > 2:
                self.estado("mic", ERR, "Нет данных с микрофона (отключён или занят?)")
            elif max((n for _, n in self.niveles), default=0) < 0.005:
                self.estado("mic", WARN, "Тишина 3 с: проверьте громкость/разрешение микрофона в Windows")
            else:
                self.estado("mic", OK, f"{self.nombre_mic} — сигнал есть")

        # latido de MATLAB
        if os.path.exists(ARCHIVO_LATIDO):
            edad = time.time() - os.path.getmtime(ARCHIVO_LATIDO)
            if edad < 3:
                self.estado("matlab", OK, "Слушает команды (Simulink или скрипт запущен)")
            else:
                self.estado("matlab", ERR, f"Нет сигнала {edad:.0f} с -> Simulink остановлен или ошибка?")
        else:
            self.estado("matlab", OFF, "Сигнала ещё нет: нажмите Run в Simulink или запустите скрипт")

        # ¿MATLAB recibió el último comando?
        if self.cmd_pendiente:
            cmd, t_envio = self.cmd_pendiente
            espera = time.time() - t_envio
            if not os.path.exists(ARCHIVO_CMD):
                self.estado("cmd", OK, f"{NOMBRES[cmd]} получено MATLAB за {espera:.1f} с")
                self.registrar(f"MATLAB получил {NOMBRES[cmd]}")
                self.cmd_pendiente = None
            elif espera > 3:
                if os.path.exists(ARCHIVO_LATIDO) and ahora - os.path.getmtime(ARCHIVO_LATIDO) < 3:
                    self.estado("cmd", WARN, f"{NOMBRES[cmd]} в очереди {espera:.0f} с: робот выполняет предыдущую команду")
                else:
                    self.estado("cmd", ERR, f"{NOMBRES[cmd]} не прочитано {espera:.0f} с: MATLAB не читает "
                                            "(Simulink запущен в этой же папке?)")

        self.root.after(100, self.ciclo)


if __name__ == "__main__":
    raiz = tk.Tk()
    HMI(raiz)
    raiz.mainloop()
