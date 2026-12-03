---
layout: default
title: "Código: Simulink"
nav_order: 6
math: true
---

# Implementación en Simulink

El modelo `Cntr_Cin_UR15_RoboDk.slx` conserva la estructura del modelo de referencia del curso (UR3), adaptada al UR15. El comportamiento se concentra en:

- **cinco bloques MATLAB Function**, cuyo código se transcribe íntegramente en esta sección;
- **tres funciones auxiliares** de MATLAB que interactúan con RoboDK.

Repositorio: [`UR15_proyecto/`](https://github.com/sebastiux/proyectofinalrobotica/tree/main/UR15_proyecto). El código de cada bloque se encuentra también en los archivos `codigo_bloque_*.txt`.

---

## 1. Estructura del modelo

```mermaid
flowchart LR
    CLK["Clock1<br/>(DigitalClock, 8 ms)"] -->|t| TR["Planificación de<br/>trayectorias"]
    TR -->|"xd, yd, zd"| GT["Goto xd · yd · zd"]
    TR --> DER["Derivative ×3"] -->|"ẋd, ẏd, żd"| GT
    GT --> CC["Control cinemático<br/>de posición UR15"]
    K["Kx, Ky, Kz"] --> CC
    CC -->|q̇| INT["Integrador 1/s<br/>IC = HOME"]
    INT -->|q| CD["Cinemática<br/>directa UR15"]
    CD -->|"xr, yr, zr"| CC
    INT -->|q| MV["Mover robot<br/>RoboDK UR15"]
    INT --> DMX["Demux → q1…q6"]
    CD --> ERR["Errores x, y, z<br/>Scopes · Record"]
    GT -->|"xd, yd, zd"| CI["Cinemática inversa<br/>UR15 (ci_UR15)"]
    DMX -->|"q1…q6"| CI
    CI --> DCI["Display 3×7<br/>R1 · R2 · diferencial"]
    MV -.->|"setJoints"| R[("RoboDK")]
    TR -.->|"estado de la pinza"| R
```

**Figura 1.** Diagrama de bloques reconstruido a partir del archivo `.slx` (bloques y conexiones reales). Las líneas discontinuas representan llamadas extrínsecas a MATLAB que actúan sobre RoboDK.

[![Detalle del modelo]({{ '/assets/img/simulink/modelo-detalle-trayectorias-control.png' | relative_url }})]({{ '/assets/img/simulink/modelo-detalle-trayectorias-control.png' | relative_url }})

**Figura 2.** Detalle del modelo: bloque de trayectorias con sus derivadores (izquierda) y entradas del bloque de control junto al integrador (derecha).

### 1.1 Configuración de la simulación

**Tabla 1.** Parámetros de configuración del modelo.

| Parámetro | Valor | Justificación |
|:--|:--|:--|
| Solver | `ode1` (Euler), paso fijo de 8 ms | Una evaluación por paso; suficiente para el lazo cinemático y cuatro veces menos costoso que `ode4` |
| Tiempo de paro | `inf` | Operación continua a la espera de comandos |
| *Pacing* | Tiempo real (1×) | La visualización en RoboDK reproduce la escala temporal de la trayectoria |
| Reloj | `DigitalClock`, 8 ms | Los bloques con variables `persistent` y llamadas `coder.extrinsic` requieren tiempo de muestreo discreto |
| Condición inicial del integrador | `[0; -pi/2; -pi/2; -pi/2; pi/2; pi]` | HOME, $$[0,-90,-90,-90,90,180]^\circ$$, consistente con RoboDK |
| $$K_x, K_y, K_z$$ | 1 | La prealimentación $$\dot X_d$$ permite ganancias bajas |

{: .note }
> En su primera ejecución, los bloques agregan el directorio del modelo al *path* de MATLAB (`addpath(fileparts(get_param(...)))`). Así, las funciones auxiliares se resuelven aunque el directorio de trabajo sea otro.

---

## 2. Bloque «Planificación de trayectorias»

| | |
|:--|:--|
| **Firma** | `[xd, yd, zd] = Trayectorias_deseadas(t)` |
| **Entrada** | `t`: tiempo de simulación (reloj discreto de 8 ms) |
| **Salidas** | `xd, yd, zd`: posición deseada de la brida [m]; sus derivadas se obtienen con tres bloques *Derivative* |
| **Llamadas extrínsecas** | `leer_comando_voz` (comando de la interfaz) y `RoboDK_escena_UR15` (estado de la pinza) |

El bloque implementa el supervisor de tareas. En cada periodo de muestreo:

1. En reposo, consulta la llegada de un comando de voz.
2. Selecciona la tarea: entrega (1–3), retirada (4) o trayectoria perturbada (5). Para la retirada, consulta previamente qué objeto sostiene el operador.
3. Evalúa la posición deseada interpolando los puntos de paso con perfil quíntico o LSPB (`metodo = 1` o `2`).
4. Determina el estado de la pinza a partir del tiempo transcurrido en el ciclo y lo comunica a `RoboDK_escena_UR15`.

Las funciones locales son:

- `recorre`: interpolación por tramos (rectilíneos, perturbados o en espiral);
- `fase`: estado de la pinza;
- `escala_tiempo`: perfil quíntico o LSPB;
- `coef_quintico`: solución del sistema de 6×6 para los coeficientes del polinomio.

**Código del bloque** (`codigo_bloque_trayectorias.txt`):

```matlab
function [xd,yd,zd]=Trayectorias_deseadas(t)

%% Comandos de voz - UR15 (control cinemático, Simulink)
% La HMI (hmi_voz.py) deja un número en comando_voz.txt:
%   1/2/3 = банан/яблоко/апельсин -> toma esa fruta de la mesa y la deja en la mano del humano
%   4     = мусор (basura)       -> toma lo que la persona tiene en la mano (fruta o botella)
%                                    y lo tira al bote
%   5     = водка                -> "robot borracho": lleva la botella de vodka a la mano,
%                                    tambaleándose y con una espiral antes de entregarla
% Planificación cartesiana entre waypoints (elige con 'metodo'):
%   1 = Polinomio quíntico  s(t) = c0 + c1 t + ... + c5 t^5  (pos., vel. y acel. cero en extremos)
%   2 = Perfil trapezoidal LSPB (acelera - velocidad constante - frena)
% Reloj discreto (8 ms). Stop Time = inf. Pacing = tiempo real.
% Orientación: el control cinemático mantiene la pinza hacia abajo (R1) en todos los tramos.
% La CI geométrica con las dos orientaciones (R1 y R2) se calcula en el bloque
% "Cinemática inversa UR15" y en entrega_CI_UR15.m.
coder.extrinsic('leer_comando_voz', 'RoboDK_escena_UR15');
coder.extrinsic('addpath', 'fileparts', 'get_param');

metodo = 1;

persistent ocupado t0 fruta modo
if isempty(ocupado)
    ocupado = 0;  t0 = 0;  fruta = 1;  modo = 1;
    addpath(fileparts(get_param('Cntr_Cin_UR15_RoboDk', 'FileName')));  % carpeta del .slx al path
    RoboDK_escena_UR15(-1, 1);    % frutas a su lugar, pinza abierta, comando pendiente borrado
end

% Geometría [m] (base del robot al nivel de la mesa; posiciones de la BRIDA)
P0  = [0.6525, -0.1824, 0.7227];  % HOME = CD de [0 -90 -90 -90 90 180]° (condición inicial del integrador)
xO  = [0.70, 0.85, 1.00, 0.68];   % posición de cada objeto en el escritorio
yO  = [-0.06, -0.06, -0.06, 0.12];  %   (plátano, manzana, naranja, botella)
cF  = [0.024, 0.038, 0.037, 0.255]; % altura del punto de agarre (la botella se toma del cuello)
Lg  = 0.130;                      % brida -> centro de agarre de la pinza
zA  = 0.40;                       % altura de aproximación
zAV = 0.75;                       % altura de aproximación para la botella (es alta)
xM  = 0.75;  yM = 0.357;          % mano de la persona
zP  = 0.299;                      % superficie de la palma
xB  = 0.10;  yB = 0.75;  zB = 0.0;    % sobre el bote de basura (lado libre, sin cruzar el escritorio)
Rs  = 0.08;  nv = 1.5;            % espiral del borracho: radio inicial [m] y vueltas
Tent = [1.8 0.9 0.4 0.9 2.1 0.9 0.4 0.9 1.8];         % entrega: 10.1 s
Tbas = [1.8 0.9 0.4 0.9 2.1 0.9 0.4 0.9 3.6];         % basura:  11.9 s
Tv   = [3.0 1.5 0.4 1.5 3.8 3.8 1.5 0.4 1.5 3.0];     % vodka:  20.4 s (lento, con espiral)

% 1) Esperando en HOME: revisa si llegó un comando de voz
if ocupado == 0
    cmd = 0;
    cmd = leer_comando_voz();
    if cmd >= 1 && cmd <= 3
        modo = 1;  fruta = cmd;  t0 = t;  ocupado = 1;
    elseif cmd == 4
        fm = 0;
        fm = RoboDK_escena_UR15(0, fruta);       % ¿qué tiene el humano en la mano? (1-3 fruta, 4 botella)
        if fm >= 1 && fm <= 4
            modo = 2;  fruta = fm;  t0 = t;  ocupado = 1;
        end
    elseif cmd == 5
        modo = 3;  fruta = 4;  t0 = t;  ocupado = 1;     % objeto 4 = botella
    end
end

xd = P0(1);  yd = P0(2);  zd = P0(3);
estado = 0;

% 2) Ejecuta el ciclo del modo activo
%    tipo de tramo: 0 recto | 1 tambaleándose | 2 espiral que se cierra sobre el punto final
if ocupado == 1
    tau = t - t0;
    zH  = zP + cF(fruta) + Lg;                    % brida sobre la palma
    if modo == 3
        % ---- Vodka: lleva la botella a la mano, tambaleándose y con una espiral al final ----
        xV = xO(4);  yV = yO(4);  zG = cF(4) + Lg;
        W = [P0;
             xV yV zAV;   xV yV zG;   xV yV zG;           % baja y agarra la botella
             xV yV zAV;   xM yM-Rs zH+0.20;               % se la lleva tambaleándose
             xM yM zH+0.12;                               % espiral sobre la mano
             xM yM zH;    xM yM zH;   xM yM zH+0.12;      % la deja y sube
             P0];
        tipo = [1 0 0 0 1 2 0 0 0 1];
        [xd, yd, zd, fin] = recorre(tau, W, Tv, tipo, metodo, nv);
        estado = fase(tau, Tv, 7, 1, 3);           % agarra al final del tramo 2, suelta al final del 7
    else
        if modo == 1
            % ---- Entrega: de la mesa a la mano ----
            x = xO(fruta);  y = yO(fruta);  zG = cF(fruta) + Lg;
            W = [P0;
                 x y zA;   x y zG;   x y zG;                   % baja y agarra
                 x y zA;   xM yM zH+0.12;  xM yM zH;           % lleva a la mano
                 xM yM zH;    xM yM zH+0.12;                   % entrega y sube
                 P0];
            T = Tent;  e1 = 1;  e3 = 3;
        else
            % ---- Basura: de la mano al bote ----
            W = [P0;
                 xM yM zH+0.12;  xM yM zH;  xM yM zH;          % toma de la mano
                 xM yM zH+0.12;  xB yB zA;  xB yB zB;          % lleva al bote
                 xB yB zB;       xB yB zA;                     % suelta y sube
                 P0];
            T = Tbas;  e1 = 5;  e3 = 4;
        end
        [xd, yd, zd, fin] = recorre(tau, W, T, zeros(1, 9), metodo, nv);
        estado = fase(tau, T, 6, e1, e3);          % agarra al final del tramo 2, suelta al final del 6
    end
    if fin
        ocupado = 0;
    end
end

RoboDK_escena_UR15(estado, fruta);
end

%% ---------- Funciones locales ----------
function [x, y, z, fin] = recorre(tau, W, T, tipo, metodo, nv)
% Posición deseada en el instante tau recorriendo los waypoints W con los tiempos T
x = W(end,1);  y = W(end,2);  z = W(end,3);
fin = tau >= sum(T);
t1 = 0;
for k = 1:numel(T)
    if tau < t1 + T(k)
        s = escala_tiempo(tau - t1, T(k), metodo);
        P = W(k,:) + (W(k+1,:) - W(k,:))*s;
        if tipo(k) == 1                                    % tambaleo (cero al llegar y al salir)
            e = sin(pi*(tau - t1)/T(k))^2;
            d = [sin(1.3*tau) + 0.5*sin(3.1*tau + 1), ...
                 sin(0.9*tau + 0.5) + 0.6*sin(2.3*tau), ...
                 0.5*sin(1.7*tau + 2) + 0.3*sin(3.7*tau)];
            P = P + 0.07*e*d;
        elseif tipo(k) == 2                                % espiral que se cierra sobre W(k+1)
            r0 = sqrt((W(k,1) - W(k+1,1))^2 + (W(k,2) - W(k+1,2))^2);
            r  = r0*(1 - s);
            ph = atan2(W(k,2) - W(k+1,2), W(k,1) - W(k+1,1)) + 2*pi*nv*s;
            P(1) = W(k+1,1) + r*cos(ph);
            P(2) = W(k+1,2) + r*sin(ph);
        end
        x = P(1);  y = P(2);  z = P(3);
        return
    end
    t1 = t1 + T(k);
end
end

function e = fase(tau, T, kS, e1, e3)
% Estado de la pinza: e1 hasta agarrar (fin del tramo 2), 2 con el objeto, e3 al soltar (fin del tramo kS)
tS = 0;
for k = 1:kS
    tS = tS + T(k);
end
if tau < T(1) + T(2)
    e = e1;
elseif tau < tS
    e = 2;
else
    e = e3;
end
end

function s = escala_tiempo(t, T, metodo)
% Avance normalizado s de 0 a 1 en el tiempo T
if metodo == 1
    % Polinomio quíntico con s(0)=0, s(T)=1 y velocidad/aceleración cero en ambos extremos
    c = coef_quintico(0, 1, 0, 0, 0, 0, T);
    s = c(1) + c(2)*t + c(3)*t^2 + c(4)*t^3 + c(5)*t^4 + c(6)*t^5;
else
    % Perfil trapezoidal (LSPB): rampas de 25% de T
    tb = 0.25*T;  vmax = 1/(T - tb);  acc = vmax/tb;
    if t < tb
        s = 0.5*acc*t^2;
    elseif t < T - tb
        s = 0.5*acc*tb^2 + vmax*(t - tb);
    else
        s = 1 - 0.5*acc*(T - t)^2;
    end
end
end

function c = coef_quintico(q0, qf, v0, vf, a0, af, T)
% Coeficientes c0..c5 del polinomio quíntico a partir de las 6 condiciones de frontera
M = [1  0   0     0       0        0;
     0  1   0     0       0        0;
     0  0   2     0       0        0;
     1  T   T^2   T^3     T^4      T^5;
     0  1   2*T   3*T^2   4*T^3    5*T^4;
     0  0   2     6*T     12*T^2   20*T^3];
c = M \ [q0; v0; a0; qf; vf; af];
end
```

---

## 3. Bloque «Control Cinemático Posición UR15»

| | |
|:--|:--|
| **Firma** | `dq = robot(t, q, xd, yd, zd, dxd, dyd, dzd, Kx, Ky, Kz, xrobot, yrobot, zrobot)` |
| **Entradas** | `q` del integrador, posición y velocidad deseadas, ganancias y posición actual (cinemática directa) |
| **Salida** | `dq`: velocidades articulares [rad/s], integradas para obtener `q` |

El bloque implementa la ley de control

$$\dot q = J_a^{+}\begin{bmatrix}\dot X_d - K(X-X_d)\\ -K_o(\sigma-\sigma_d)\end{bmatrix}.$$

Las filas de $$J_p$$ son las derivadas parciales de la cinemática directa del UR15 (véase [Cinemática y control]({{ '/03-cinematica-control/' | relative_url }})). Las filas de $$J_o$$ imponen el eje de aproximación vertical, con la muñeca en la rama plegada hacia la base.

**Código del bloque** (`codigo_bloque_control.txt`):

```matlab
function dq=robot(t,q,xd,yd,zd,dxd,dyd,dzd,Kx,Ky,Kz, xrobot, yrobot, zrobot)
%% CONTROL CINEMÁTICO = MÉTODO 2 DE CINEMÁTICA INVERSA: CI DIFERENCIAL
% (control de velocidad resuelto). En lugar de calcular los ángulos de golpe, en cada
% paso convierte la velocidad deseada de la pinza en velocidades articulares:
%     dq = pinv(Ja) * [ dXd - K*(X - Xd) ;  -Ko*(sigma - sigmad) ]
% y el integrador acumula q = integral(dq). Ja = [J (posición 3x6); Jo (orientación 3x6)].
% Orientación: Jo mantiene la pinza hacia abajo (la familia de R1) con la muñeca
% plegada hacia la base. El MÉTODO 1 (CI geométrica con R1 y R2) está en el bloque
% "Cinemática inversa UR15".
dq=zeros(6,1);

th1=q(1);  
th2=q(2);
th3=q(3);
th4=q(4);
th5=q(5);
th6=q(6);


%% Constantes DH UR15 [m] (Universal Robots)
d1 = 0.2186;  a2 = -0.6475;  a3 = -0.5164;
d4 = 0.1824;  d5 = 0.1361;   d6 = 0.1434;

%AQUÍ VAN TUS ECUACIONES x y z

X=[xrobot;yrobot;zrobot];

%derivadas parciales de x
% AQUÍ CONSTRUYES LA PRIMERA FILA DEL JACOBIANO 

%derivadas parciales de y
% AQUÍ CONSTRUYES LA SEGUNDA FILA DEL JACOBIANO 

%derivadas parciales de z
% AQUÍ CONSTRUYES LA TERCER FILA DEL JACOBIANO 


J = zeros(3,6);
J(1,1) = -a2*sin(th1)*cos(th2) - a3*sin(th1)*cos(th2 + th3) + d4*cos(th1) - d5*sin(th1)*sin(th2 + th3 + th4) + d6*sin(th1)*sin(th5)*cos(th2 + th3 + th4) + d6*cos(th1)*cos(th5);
J(1,2) = (-a2*sin(th2) - a3*sin(th2 + th3) + d5*cos(th2 + th3 + th4) + d6*sin(th5)*sin(th2 + th3 + th4))*cos(th1);
J(1,3) = (-a3*sin(th2 + th3) + d5*cos(th2 + th3 + th4) + d6*sin(th5)*sin(th2 + th3 + th4))*cos(th1);
J(1,4) = (d5*cos(th2 + th3 + th4) + d6*sin(th5)*sin(th2 + th3 + th4))*cos(th1);
J(1,5) = -d6*(sin(th1)*sin(th5) + cos(th1)*cos(th5)*cos(th2 + th3 + th4));
J(2,1) = a2*cos(th1)*cos(th2) + a3*cos(th1)*cos(th2 + th3) + d4*sin(th1) + d5*sin(th2 + th3 + th4)*cos(th1) + d6*sin(th1)*cos(th5) - d6*sin(th5)*cos(th1)*cos(th2 + th3 + th4);
J(2,2) = (-a2*sin(th2) - a3*sin(th2 + th3) + d5*cos(th2 + th3 + th4) + d6*sin(th5)*sin(th2 + th3 + th4))*sin(th1);
J(2,3) = (-a3*sin(th2 + th3) + d5*cos(th2 + th3 + th4) + d6*sin(th5)*sin(th2 + th3 + th4))*sin(th1);
J(2,4) = (d5*cos(th2 + th3 + th4) + d6*sin(th5)*sin(th2 + th3 + th4))*sin(th1);
J(2,5) = d6*(-sin(th1)*cos(th5)*cos(th2 + th3 + th4) + sin(th5)*cos(th1));
J(3,2) = a2*cos(th2) + a3*cos(th2 + th3) + d5*sin(th2 + th3 + th4) - d6*sin(th5)*cos(th2 + th3 + th4);
J(3,3) = a3*cos(th2 + th3) + d5*sin(th2 + th3 + th4) - d6*sin(th5)*cos(th2 + th3 + th4);
J(3,4) = d5*sin(th2 + th3 + th4) - d6*sin(th5)*cos(th2 + th3 + th4);
J(3,5) = -d6*sin(th2 + th3 + th4)*cos(th5);

%% Orientación: herramienta hacia abajo (q2+q3+q4 = -270°, q5 = 90°, q6 = 180°)
Jo = [0 1 1 1 0 0;
      0 0 0 0 1 0;
      0 0 0 0 0 1];
sigma  = Jo*q(:);
sigmad = [-3*pi/2; pi/2; pi];   % pinza hacia abajo, muñeca hacia el lado del robot (no choca con la persona)
Ko = 1;                                  %ganancia de orientación

%Jacobiano aumentado (posición + orientación)
Ja = [J; Jo];
Ja_inv = pinv(Ja);

%Posiciones y velocidades deseadas
Xd=[xd,yd,zd]'; %posiciones cartesianas deseadas
dXd=[dxd,dyd,dzd]'; %velocidades cartesianas deseadas

%Ganancias
K=[Kx   0   0;
   0   Ky   0;
   0    0   Kz]; %Matriz de Ganancias

dq=Ja_inv*[dXd-K*(X-Xd); -Ko*(sigma-sigmad)]; %Modelo cinematico del Robot
end
```

---

## 4. Bloque «Cinemática directa UR15»

| | |
|:--|:--|
| **Firma** | `[x, y, z] = cin_dir(q)` |
| **Entrada** | `q` del integrador [rad] |
| **Salidas** | Posición actual de la brida [m], realimentada al controlador y a las señales de error |

El bloque evalúa el producto de las seis transformaciones homogéneas de Denavit–Hartenberg del UR15.

**Código del bloque** (`codigo_bloque_cd.txt`):

```matlab
function [x,y,z]=cin_dir(q)

th1=q(1);  % Rotaciones en el eje Y
th2=q(2);
th3=q(3);
th4=q(4);
th5=q(5);
th6=q(6);

%% Constantes DH del UR15 (a,d,alpha) [m] - Universal Robots
a1 = 0;        d1 = 0.2186;  alpha1 = pi/2;  %eslabón 1
a2 = -0.6475;  d2 = 0;       alpha2 = 0;     %eslabón 2
a3 = -0.5164;  d3 = 0;       alpha3 = 0;     %eslabón 3
a4 = 0;        d4 = 0.1824;  alpha4 = pi/2;  %eslabón 4
a5 = 0;        d5 = 0.1361;  alpha5 = -pi/2; %eslabón 5
a6 = 0;        d6 = 0.1434;  alpha6 = 0;     %eslabón 6

%AQUÍ CONSTRUYES TUS ECUACIONES Y CÁLCULO DE CIN DIR.

%% Comienzo CD usando método DH
T01= [cos(th1), -sin(th1)*cos(alpha1),  sin(th1)*sin(alpha1), a1*cos(th1);
      sin(th1),  cos(th1)*cos(alpha1), -cos(th1)*sin(alpha1), a1*sin(th1);
            0,                sin(alpha1),              cos(alpha1),        d1;
            0,                    0,                        0,               1        ];

T12= [cos(th2), -sin(th2)*cos(alpha2),  sin(th2)*sin(alpha2), a2*cos(th2);
      sin(th2),  cos(th2)*cos(alpha2), -cos(th2)*sin(alpha2), a2*sin(th2);
            0,                sin(alpha2),              cos(alpha2),        d2;
            0,                    0,                        0,               1        ];

T23= [cos(th3), -sin(th3)*cos(alpha3),  sin(th3)*sin(alpha3), a3*cos(th3);
      sin(th3),  cos(th3)*cos(alpha3), -cos(th3)*sin(alpha3), a3*sin(th3);
            0,                sin(alpha3),              cos(alpha3),        d3;
            0,                    0,                        0,               1        ];

T34 = [cos(th4), -sin(th4)*cos(alpha4),  sin(th4)*sin(alpha4), a4*cos(th4);
      sin(th4),  cos(th4)*cos(alpha4), -cos(th4)*sin(alpha4), a4*sin(th4);
            0,                sin(alpha4),              cos(alpha4),        d4;
            0,                    0,                        0,               1        ];

T45 = [cos(th5), -sin(th5)*cos(alpha5),  sin(th5)*sin(alpha5), a5*cos(th5);
      sin(th5),  cos(th5)*cos(alpha5), -cos(th5)*sin(alpha5), a5*sin(th5);
            0,                sin(alpha5),              cos(alpha5),        d5;
            0,                    0,                        0,               1        ];

T56 = [cos(th6), -sin(th6)*cos(alpha6),  sin(th6)*sin(alpha6), a6*cos(th6);
      sin(th6),  cos(th6)*cos(alpha6), -cos(th6)*sin(alpha6), a6*sin(th6);
            0,                sin(alpha6),              cos(alpha6),        d6;
            0,                    0,                        0,               1        ];
CD_UR15 = T01 * T12 * T23 * T34 * T45 * T56;

x = CD_UR15(1,4);
y = CD_UR15(2,4);
z = CD_UR15(3,4);
```

---

## 5. Bloque «Mover robot RoboDK UR15»

| | |
|:--|:--|
| **Firma** | `q_robot1 = Mover_UR15(q)` |
| **Entrada** | `q` del integrador [rad] |
| **Salida** | `q_robot1`: posiciones articulares en grados (visualización en *Display*) |

El bloque convierte $$q$$ a grados y lo transmite a RoboDK. En su primera ejecución agrega el directorio del modelo al *path*.

**Código del bloque** (`codigo_bloque_mover.txt`):

```matlab
function q_robot1=Mover_UR15(q)
r1_th1=q(1);
r1_th2=q(2);
r1_th3=q(3);
r1_th4=q(4);
r1_th5=q(5);
r1_th6=q(6);
r1_q1=rad2deg(r1_th1);
r1_q2=rad2deg(r1_th2);
r1_q3=rad2deg(r1_th3);
r1_q4=rad2deg(r1_th4);
r1_q5=rad2deg(r1_th5);
r1_q6=rad2deg(r1_th6);
joints_r1=[r1_q1,r1_q2,r1_q3,r1_q4,r1_q5,r1_q6];
coder.extrinsic('RoboDK_moveRobot_UR15', 'addpath', 'fileparts', 'get_param');
persistent listo
if isempty(listo)
    listo = 1;
    addpath(fileparts(get_param('Cntr_Cin_UR15_RoboDk', 'FileName')));  % carpeta del .slx al path
end
RoboDK_moveRobot_UR15(joints_r1)
q_robot1=joints_r1;
```

La transmisión se delega en `RoboDK_moveRobot_UR15.m`, con las siguientes características:

- emplea `setJoints` (asignación inmediata, no bloqueante) en lugar de `MoveJ`;
- limita la tasa de envío a ≈ 50 Hz;
- restablece automáticamente la conexión si RoboDK la cierra.

```matlab
function RoboDK_moveRobot_UR15(q)
% Manda las articulaciones q [grados] a RoboDK sin esperar a que termine el movimiento.
%  - Simulación: setJoints (instantáneo). Simulink marca el ritmo en tiempo real (pacing).
%  - Envía como máximo ~50 veces por segundo para no saturar la conexión.
%  - Robot real (setRunMode(6)): cambia setJoints por MoveJ.

persistent t_ult
if any(~isfinite(q))
    error('q no es finito (NaN/Inf): revisa el control / Jacobiano. q = %s', mat2str(q, 4));
end
if isempty(t_ult)
    t_ult = tic;
elseif toc(t_ult) < 0.02
    return
end
t_ult = tic;

for intento = 1:2
    try
        robot = RoboDK_getRobot_UR15(intento > 1);   % 2o intento: reconecta
        robot.setJoints(q);
        return
    catch err
        if intento == 2, rethrow(err); end
        warning('RoboDK: se perdió la conexión (%s). Reconectando...', err.message);
    end
end
```

---

## 6. Bloque «Cinemática inversa UR15»

| | |
|:--|:--|
| **Firma** | `ci = Cinematica_Inversa_UR15(u)` |
| **Entrada** | `u = [xd; yd; zd; q1; …; q6]`: posición deseada y ángulos del integrador (bloques *From* y *Mux* de 9 entradas) |
| **Salida** | `ci`: matriz de 3×7 en un *Display*; cada fila contiene q1…q6 [°] y un valor de verificación |
| **Funciones locales** | `ci_geometrica` (método 1) y `cd_ur15` (verificación) |

El bloque hace explícitos los **dos métodos de cinemática inversa** del proyecto y las **dos orientaciones** de la herramienta. Todo el código está dentro del bloque, sin llamadas a archivos externos. No interviene en el lazo de control.

**Tabla 2.** Contenido del *Display* del bloque.

| Fila | Método | Orientación | Verificación (7.ª columna) |
|:--:|:--|:--|:--|
| 1 | **Método 1: CI geométrica** (analítica, forma cerrada) | **R1**: pinza hacia abajo, $$a=(0,0,-1)$$ | Error de la cinemática directa respecto a la posición pedida [mm] (≈ 10⁻¹³) |
| 2 | **Método 1: CI geométrica** | **R2**: inclinada 45° hacia la mano, $$a=(0.71,0,-0.71)$$ | Error de la cinemática directa [mm] |
| 3 | **Método 2: CI diferencial** (ángulos del integrador del control cinemático) | La que mantiene el control (familia de R1) | Diferencia máxima con el método 1 resuelto con la orientación actual [°] |

- **En HOME:** la fila 1 y la fila 3 coinciden, $$[0,\ -90,\ -90,\ -90,\ 90,\ 180]^\circ$$, con diferencia 0°. La fila 2 muestra otra configuración para el mismo punto, $$[0,\ -86.2,\ -109.2,\ -29.6,\ 90,\ 90]^\circ$$, porque la pinza está inclinada.
- **Durante el movimiento:** la diferencia de la fila 3 se mantiene alrededor de 1°. Se debe al error de seguimiento de milímetros: el método 1 resuelve la posición deseada y el integrador está en la real.
- La teoría de ambos métodos se desarrolla en [Cinemática y control]({{ '/03-cinematica-control/' | relative_url }}#5-cinemática-inversa).

**Código del bloque** (`codigo_bloque_ci.txt`):

```matlab
function ci = Cinematica_Inversa_UR15(u)
%% ===================== CINEMÁTICA INVERSA DEL UR15 =====================
%  Se usan DOS MÉTODOS de cinemática inversa (CI):
%
%  MÉTODO 1 · CI GEOMÉTRICA (analítica, en forma cerrada) -> función local ci_geometrica
%     Calcula q1..q6 de golpe a partir de la pose deseada (R, p).
%     Rama elegida: hombro con raíz +, muñeca q5 > 0 (plegada hacia la base), codo arriba.
%     Se evalúa con DOS ORIENTACIONES de la herramienta, R = [n o a]:
%        R1 = pinza hacia abajo             a = ( 0,    0, -1   )  -> tomar y soltar objetos
%        R2 = pinza inclinada 45° hacia +x   a = ( 0.71, 0, -0.71)  -> entregar en la mano
%
%  MÉTODO 2 · CI DIFERENCIAL (bloque "Control Cinemático"): es el que mueve al robot
%     dq = pinv(Ja)*[dXd - K(X - Xd); -Ko(sigma - sigmad)]   y   q = integral de dq
%
%  Entrada  u  = [xd; yd; zd; q1; ...; q6]   (posición deseada y ángulos del integrador)
%  Salida   ci = matriz 3x7 para el Display; cada fila = [q1 ... q6 en grados, verificación]
%     fila 1 -> MÉTODO 1 con R1     verificación = error de la cinemática directa [mm]
%     fila 2 -> MÉTODO 1 con R2     verificación = error de la cinemática directa [mm]
%     fila 3 -> MÉTODO 2 (q del integrador)   verificación = diferencia máxima con el
%               MÉTODO 1 resuelto con la orientación actual de la pinza [grados]
%% ========================================================================

%% Las dos orientaciones de la herramienta
R1 = [0 1  0;                % n = (0, 1, 0)
      1 0  0;                % o = (1, 0, 0)
      0 0 -1];               % a = (0, 0, -1)   pinza hacia abajo
c45 = sqrt(2)/2;
R2 = [-c45 0  c45;           % n = (-0.71, 0, -0.71)
        0  1   0;            % o = ( 0,    1,  0   )
      -c45 0 -c45];          % a = ( 0.71, 0, -0.71)   pinza inclinada 45° hacia la mano

pd = u(1:3);  pd = pd(:);    % posición deseada de la brida [m]
q  = u(4:9);  q  = q(:);     % ángulos del integrador (método 2) [rad]

persistent qp1 qp2           % solución anterior de cada orientación (continuidad)
if isempty(qp1)
    qp1 = q;  qp2 = q;
end

ci = nan(3,7);

%% Fila 1: MÉTODO 1 (geométrica) con R1
[qa, ok] = ci_geometrica(R1, pd, qp1);
if ok
    qp1 = qa;
    T = cd_ur15(qa);
    ci(1,:) = [qa' * 180/pi, 1000*norm(T(1:3,4) - pd)];
end

%% Fila 2: MÉTODO 1 (geométrica) con R2
[qb, ok] = ci_geometrica(R2, pd, qp2);
if ok
    qp2 = qb;
    T = cd_ur15(qb);
    ci(2,:) = [qb' * 180/pi, 1000*norm(T(1:3,4) - pd)];
end

%% Fila 3: MÉTODO 2 (diferencial, integrador) comparado con el MÉTODO 1
T = cd_ur15(q);                                  % orientación actual de la pinza
[qc, ok] = ci_geometrica(T(1:3,1:3), pd, q);
if ok
    d = qc - q;
    ci(3,:) = [q' * 180/pi, max(abs(atan2(sin(d), cos(d)))) * 180/pi];
end
end


function [q, ok] = ci_geometrica(R, p, q_prev)
%% MÉTODO 1: cinemática inversa geométrica del UR15 (igual que ci_UR15.m)
% R = [n o a] orientación deseada, p = posición deseada de la brida [m]
% q_prev = solución anterior: elige el ángulo equivalente más cercano (sin saltos de 360°)
d1 = 0.2186;  d4 = 0.1824;  d5 = 0.1361;  d6 = 0.1434;   % parámetros DH del UR15 [m]
a2 = -0.6475; a3 = -0.5164;
q = zeros(6,1);  ok = false;

nx = R(1,1); ox = R(1,2); ax = R(1,3); px = p(1);
ny = R(2,1); oy = R(2,2); ay = R(2,3); py = p(2);
                          az = R(3,3); pz = p(3);

% 1) q1: vista superior -> centro de la muñeca (p - d6*a) y desfase lateral d4
r2 = (px - ax*d6)^2 + (py - ay*d6)^2 - d4^2;
if r2 < 0, return; end                                   % fuera de alcance
q1 = atan2(py - ay*d6, px - ax*d6) - atan2(-d4, sqrt(r2));

% 2) q5: muñeca (raíz + -> q5 > 0, muñeca plegada hacia la base)
S5 = sqrt((-sin(q1)*nx + cos(q1)*ny)^2 + (-sin(q1)*ox + cos(q1)*oy)^2);
if S5 < 1e-6, return; end                                % singularidad de muñeca
q5 = atan2(S5, sin(q1)*ax - cos(q1)*ay);

% 3) q6: giro de la herramienta sobre su eje (vectores n y o)
q6 = atan2((-sin(q1)*ox + cos(q1)*oy)/S5, (sin(q1)*nx - cos(q1)*ny)/S5);

% 4) q2+q3+q4: inclinación total del brazo en su plano (vector a)
q234 = atan2(-az/S5, -(cos(q1)*ax + sin(q1)*ay)/S5);

% 5) q2 y q3: brazo planar de dos eslabones (a2, a3), ley de cosenos con atan2 (codo arriba)
B1 = cos(q1)*px + sin(q1)*py - d5*sin(q234) + d6*cos(q234)*S5;
B2 = pz - d1 + d5*cos(q234) + d6*sin(q234)*S5;
A  = -2*B2*a2;
B  =  2*B1*a2;
C  =  B1^2 + B2^2 + a2^2 - a3^2;
disc = A^2 + B^2 - C^2;
if disc < 0, return; end                                 % fuera de alcance
q2  = atan2(B, A) - atan2(C, sqrt(disc));
q23 = atan2((B2 - a2*sin(q2))/a3, (B1 - a2*cos(q2))/a3);
q3  = q23 - q2;

% 6) q4: lo que falta de la suma
q4 = q234 - q23;

% Normaliza a [-pi, pi] y continuidad con la solución anterior
q  = atan2(sin([q1; q2; q3; q4; q5; q6]), cos([q1; q2; q3; q4; q5; q6]));
dq = q - q_prev(:);
q  = q_prev(:) + atan2(sin(dq), cos(dq));
ok = true;
end


function T = cd_ur15(q)
%% Cinemática directa (DH estándar) para verificar la CI
a     = [0, -0.6475, -0.5164, 0, 0, 0];
d     = [0.2186, 0, 0, 0.1824, 0.1361, 0.1434];
alpha = [pi/2, 0, 0, pi/2, -pi/2, 0];
T = eye(4);
for i = 1:6
    ct = cos(q(i)); st = sin(q(i)); ca = cos(alpha(i)); sa = sin(alpha(i));
    T = T * [ct, -st*ca,  st*sa, a(i)*ct;
             st,  ct*ca, -ct*sa, a(i)*st;
             0,   sa,     ca,    d(i);
             0,   0,      0,     1];
end
end
```

---

## 7. Funciones auxiliares de MATLAB

### 7.1 `RoboDK_escena_UR15.m`: gestor de la escena

Simulink determina **cuándo** se sujeta y se libera un objeto; esta función materializa esos eventos en RoboDK. Se trata de una máquina de estados que actúa únicamente en las transiciones.

**Tabla 3.** Estados del gestor de escena.

| Estado | Acción en RoboDK |
|:--:|:--|
| −1 | Reinicio: objetos en posición nominal, pinza abierta y comando pendiente descartado |
| 0 | Consulta: devuelve el objeto que sostiene el operador |
| 1 | Inicio de entrega: reubicación del objeto previo, reposición del objeto solicitado y apertura de la pinza |
| 2 | Sujeción: cierre de los dedos según el objeto y vinculación del objeto a la herramienta, centrado entre los dedos |
| 3 | Liberación en la palma |
| 4 | Liberación en el contenedor |
| 5 | Inicio de retirada: apertura de la pinza |

```matlab
function fm = RoboDK_escena_UR15(estado, fruta)
% Controla la escena en RoboDK: pinza (dedos), frutas, botella, entrega en la mano y bote de basura.
% Se puede llamar en cada paso: solo actúa cuando cambia 'estado'.
%   estado: -1 reinicia la escena  | 0 en espera (consulta)
%            1 inicia entrega (reabastece la fruta, abre pinza)
%            2 agarra la fruta      | 3 la deja en la mano del humano
%            4 la tira al bote (fruta o botella) | 5 inicia ciclo de basura (abre pinza)
%   fruta : objeto -> 1 plátano | 2 manzana | 3 naranja | 4 botella de vodka
%   fm    : objeto que el humano tiene en la mano (0 = ninguno)

persistent prev en_mano ubic
if isempty(prev), prev = 0; en_mano = 0; ubic = [0 0 0 0]; end
fm = en_mano;
if estado == prev && estado ~= -1, return; end
prev = estado;
if estado == 0, return; end

% ---- Datos de la escena [mm, respecto a 'UR15 Base'] ----
nombres = {'Platano', 'Manzana', 'Naranja', 'Vodka'};
mesa    = [700 -60; 850 -60; 1000 -60; 680 120];  % posición (x, y) de cada objeto en el escritorio
apert   = [22, 40, 37, 14];               % media apertura de la pinza al cerrar sobre cada objeto
alto    = [24, 38, 37, 255];              % altura del punto de agarre de cada objeto (= cF del Simulink)
Lg      = 130;                            % brida -> centro de agarre de la pinza
ABIERTA = 55;                             % media apertura con la pinza abierta
mano    = transl(750, 357, 299);          % objeto apoyado en la palma de la persona
lado    = [1050 300; 1150 200; 1050 100; 1150 0];   % donde la persona deja el objeto anterior
bote    = [70 720; 130 780; 140 710; 60 790];         % dónde cae cada objeto dentro del bote

robot = RoboDK_getRobot_UR15();
RDK   = robot.link;
base  = RDK.Item('UR15 Base');
pinza = RDK.Item('Pinza', RDK.ITEM_TYPE_TOOL);

switch estado
    case -1                                            % reinicio completo
        for i = 1:4
            f = RDK.Item(nombres{i});
            if f.Valid()
                f.setParentStatic(base);
                f.setPose(transl(mesa(i,1), mesa(i,2), 0));
            end
        end
        mover_dedos(RDK, ABIERTA);
        en_mano = 0;  ubic = [0 0 0 0];  prev = 0;
        leer_comando_voz(true);                        % descarta comandos viejos

    case 1                                             % empieza una entrega
        if en_mano > 0 && en_mano ~= fruta             % el humano deja la fruta anterior en la mesa
            f = RDK.Item(nombres{en_mano});
            f.setPose(transl(lado(en_mano,1), lado(en_mano,2), 0));
            ubic(en_mano) = 2;  en_mano = 0;
        end
        if ubic(fruta) ~= 0                            % reabastece la fruta pedida
            f = RDK.Item(nombres{fruta});
            f.setPose(transl(mesa(fruta,1), mesa(fruta,2), 0));
            ubic(fruta) = 0;
            if en_mano == fruta, en_mano = 0; end
        end
        mover_dedos(RDK, ABIERTA);

    case 5                                             % empieza el ciclo de basura
        mover_dedos(RDK, ABIERTA);

    case 2                                             % agarra (de la mesa o de la mano)
        mover_dedos(RDK, apert(fruta));
        f = RDK.Item(nombres{fruta});
        f.setParentStatic(pinza);                      % se cuelga de la pinza conservando su giro
        T = f.Pose();                                  % pose respecto a la brida
        T(1:3,4) = [0; 0; Lg + alto(fruta)];           % centrado entre los dedos, sin importar el retraso
        f.setPose(T);
        if en_mano == fruta, en_mano = 0; end

    case 3                                             % entrega en la mano
        f = RDK.Item(nombres{fruta});
        f.setParentStatic(base);
        f.setPose(mano);                               % queda apoyada en la palma
        mover_dedos(RDK, ABIERTA);
        en_mano = fruta;  ubic(fruta) = 1;

    case 4                                             % la tira al bote
        f = RDK.Item(nombres{fruta});
        f.setParentStatic(base);
        f.setPose(transl(bote(fruta,1), bote(fruta,2), -720) * rotz(0.7*fruta));   % cae al fondo
        mover_dedos(RDK, ABIERTA);
        ubic(fruta) = 3;
end
fm = en_mano;
end

function mover_dedos(RDK, g)
% Coloca los dedos a +-g mm del centro (marco de la brida, se abren en y)
d1 = RDK.Item('Dedo +y');
d2 = RDK.Item('Dedo -y');
if d1.Valid(), d1.setPose(transl(0,  g + 6, 0)); end
if d2.Valid(), d2.setPose(transl(0, -(g + 6), 0) * rotz(pi)); end
end
```

### 7.2 `leer_comando_voz.m`: recepción de comandos

La función lee el comando de forma no bloqueante y emite el latido hacia la interfaz. El protocolo se describe en [Control por voz en Python]({{ '/06-voz-python/' | relative_url }}).

```matlab
function cmd = leer_comando_voz(descartar)
% Lee sin bloquear el comando que deja la HMI (hmi_voz.py / voz_robot.py) en comando_voz.txt
% cmd = 1 plátano | 2 manzana | 3 naranja | 4 basura | 5 vodka | 0 sin comando
% leer_comando_voz(true) descarta el comando pendiente
% Cada ~1 s escribe estado_matlab.txt para que la HMI sepa que MATLAB está escuchando

persistent archivo latido t_latido t_rev
if isempty(archivo)
    carpeta  = fileparts(mfilename('fullpath'));
    archivo  = fullfile(carpeta, 'comando_voz.txt');
    latido   = fullfile(carpeta, 'estado_matlab.txt');
    t_latido = tic;  t_rev = tic;
    escribir_latido(latido);
end
if toc(t_latido) > 1
    escribir_latido(latido);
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
end

function escribir_latido(f)
fid = fopen(f, 'w');
if fid > 0
    fprintf(fid, 'MATLAB escuchando');
    fclose(fid);
end
end
```

---

## 8. Gráficas de Simulink

Los seis *Scopes* del modelo comparan la posición de la brida, obtenida por cinemática directa, con la referencia, y registran el error en cada eje.

### 8.1 Robot en reposo en HOME (capturas de Simulink)

| | |
|:--:|:--:|
| [![Convergencia x]({{ '/assets/img/simulink/scopes/convergencia-x.png' | relative_url }})]({{ '/assets/img/simulink/scopes/convergencia-x.png' | relative_url }}) | [![Error x]({{ '/assets/img/simulink/scopes/error-x.png' | relative_url }})]({{ '/assets/img/simulink/scopes/error-x.png' | relative_url }}) |
| (a) Convergencia en x: $$x=x_d=0.6525$$ m | (b) Error en x: $$\approx-6.8\times10^{-15}$$ m |
| [![Convergencia y]({{ '/assets/img/simulink/scopes/convergencia-y.png' | relative_url }})]({{ '/assets/img/simulink/scopes/convergencia-y.png' | relative_url }}) | [![Error y]({{ '/assets/img/simulink/scopes/error-y.png' | relative_url }})]({{ '/assets/img/simulink/scopes/error-y.png' | relative_url }}) |
| (c) Convergencia en y: $$y=y_d=-0.1824$$ m (curvas superpuestas) | (d) Error en y: 0 |
| [![Convergencia z]({{ '/assets/img/simulink/scopes/convergencia-z.png' | relative_url }})]({{ '/assets/img/simulink/scopes/convergencia-z.png' | relative_url }}) | [![Error z]({{ '/assets/img/simulink/scopes/error-z.png' | relative_url }})]({{ '/assets/img/simulink/scopes/error-z.png' | relative_url }}) |
| (e) Convergencia en z: $$z=z_d=0.7227$$ m | (f) Error en z: $$\approx1.9\times10^{-15}$$ m |

**Figura 3.** Señales de los *Scopes* con el manipulador en reposo. La posición coincide con la referencia hasta la precisión de punto flotante ($$10^{-15}$$ m), lo que confirma la consistencia entre la condición inicial del integrador y el punto $$P_0$$ del planificador.

### 8.2 Respuesta durante una entrega (réplica numérica del lazo)

[![Convergencia durante una entrega]({{ '/assets/img/simulink/scopes/replica-entrega-manzana.png' | relative_url }})]({{ '/assets/img/simulink/scopes/replica-entrega-manzana.png' | relative_url }})

**Figura 4.** Las mismas seis señales durante la entrega de la manzana, obtenidas con la réplica del lazo en Python (misma ley de control, integración de Euler y paso de 8 ms). El error máximo es de 2.2 mm en x, 5.5 mm en y y 6.2 mm en z, en los tramos de mayor aceleración, y se anula en los intervalos de permanencia y en HOME. Corresponde a las duraciones de la v11; en la v12 los tramos duran 1.5 veces más y el error máximo de la entrega baja a 3.8 mm.

{: .note }
> Una componente del error transitorio se debe a que $$\dot X_d$$ se obtiene con bloques *Derivative* (diferencia regresiva de una señal discreta), lo que introduce un retardo de un periodo de muestreo. Con $$K_x=K_y=K_z=1$$, el error se corrige en menos de un segundo. Ganancias mayores lo reducen, a costa de velocidades articulares más elevadas.
