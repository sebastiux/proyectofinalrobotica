---
layout: default
title: Cinemática y control
nav_order: 4
math: true
---

# Modelo cinemático y control del UR15

Esta sección presenta el modelo matemático que comparten el modelo de Simulink y la demostración de cinemática inversa:

- la cinemática directa;
- el jacobiano aumentado;
- la ley de control cinemático;
- la cinemática inversa: método geométrico en forma cerrada con dos orientaciones y método diferencial.

La implementación se encuentra en [`UR15_proyecto/`](https://github.com/sebastiux/proyectofinalrobotica/tree/main/UR15_proyecto).

---

## 1. Parámetros de Denavit–Hartenberg

Se adopta la convención de Denavit–Hartenberg estándar con los parámetros publicados por Universal Robots para el UR15.

**Tabla 1.** Parámetros de Denavit–Hartenberg del UR15.

| $$i$$ | $$\theta_i$$ | $$d_i$$ [m] | $$a_i$$ [m] | $$\alpha_i$$ |
|:--:|:--:|--:|--:|:--:|
| 1 | $$q_1$$ | 0.2186 | 0 | $$\pi/2$$ |
| 2 | $$q_2$$ | 0 | −0.6475 | 0 |
| 3 | $$q_3$$ | 0 | −0.5164 | 0 |
| 4 | $$q_4$$ | 0.1824 | 0 | $$\pi/2$$ |
| 5 | $$q_5$$ | 0.1361 | 0 | $$-\pi/2$$ |
| 6 | $$q_6$$ | 0.1434 | 0 | 0 |

La estructura cinemática coincide con la del UR3 empleado como referencia en el curso; la adaptación consiste exclusivamente en sustituir $$d_1, a_2, a_3, d_4, d_5, d_6$$.

## 2. Cinemática directa

La transformación homogénea entre eslabones consecutivos es

$$
{}^{i-1}T_i=\begin{bmatrix}
\cos\theta_i & -\sin\theta_i\cos\alpha_i & \sin\theta_i\sin\alpha_i & a_i\cos\theta_i\\
\sin\theta_i & \cos\theta_i\cos\alpha_i & -\cos\theta_i\sin\alpha_i & a_i\sin\theta_i\\
0 & \sin\alpha_i & \cos\alpha_i & d_i\\
0&0&0&1
\end{bmatrix},
\qquad
{}^{0}T_6=\prod_{i=1}^{6}{}^{i-1}T_i=\begin{bmatrix}R & p\\ 0 & 1\end{bmatrix},
$$

donde $$R=[\,n\;o\;a\,]\in SO(3)$$ es la orientación de la brida y $$p\in\mathbb{R}^3$$ su posición. El modelo se implementa en `cd_UR15.m` y en el bloque *Cinemática directa UR15* de Simulink, que realimenta $$X=p(q)$$ al controlador.

La postura de referencia es $$q_0=[0,\,-90,\,-90,\,-90,\,90,\,180]^\circ$$, con la brida en $$p_0=(0.6525,\,-0.1824,\,0.7227)$$ m y el eje de aproximación vertical descendente.

## 3. Jacobiano aumentado

El jacobiano de posición $$J_p=\partial p/\partial q\in\mathbb{R}^{3\times6}$$ se obtuvo por derivación simbólica de $$p(q)$$. A modo de ejemplo,

$$
\frac{\partial z}{\partial q_2}=a_2\cos q_2+a_3\cos(q_2+q_3)+d_5\sin(q_2+q_3+q_4)-d_6\sin q_5\cos(q_2+q_3+q_4).
$$

Se verifican $$\partial p/\partial q_6=0$$ (la sexta articulación no desplaza la brida) y $$\partial z/\partial q_1=0$$.

La tarea exige, además, mantener el eje de aproximación vertical. Para la geometría del UR15 esa restricción se expresa como una restricción lineal sobre tres combinaciones articulares, que se incorporan como filas de orientación:

$$
\sigma = J_o\,q=\begin{bmatrix}q_2+q_3+q_4\\ q_5\\ q_6\end{bmatrix},
\qquad
J_o=\begin{bmatrix}0&1&1&1&0&0\\0&0&0&0&1&0\\0&0&0&0&0&1\end{bmatrix},
\qquad
J_a=\begin{bmatrix}J_p\\ J_o\end{bmatrix}\in\mathbb{R}^{6\times6}.
$$

## 4. Ley de control cinemático

Se emplea control de velocidad resuelto [Whitney, 1969] con prealimentación:

$$
\dot q = J_a^{+}\begin{bmatrix}\dot X_d - K\,(X-X_d)\\ -K_o\,(\sigma-\sigma_d)\end{bmatrix},
\qquad K=\mathrm{diag}(K_x,K_y,K_z),\quad K_o=1,
$$

donde $$J_a^{+}$$ denota la pseudoinversa de Moore–Penrose.

Si $$J_a$$ es de rango completo y $$\dot X_d$$ es exacta, la dinámica del error de posición $$e=X_d-X$$ resulta $$\dot e=-Ke$$, de convergencia exponencial con constante de tiempo $$1/K$$. El término de prealimentación permite un seguimiento con error del orden de milímetros con ganancias bajas ($$K=1$$). La integración $$q=\int\dot q\,dt$$ parte de la condición inicial $$q_0$$.

### 4.1 Selección de la rama de la muñeca

La restricción de orientación admite dos soluciones geométricamente distintas para la muñeca, y la ley de control converge a la especificada por $$\sigma_d$$.

**Tabla 2.** Ramas de la muñeca y efecto en la tarea de entrega.

| | $$\sigma_d$$ | Posición de la muñeca | Efecto en la entrega |
|:--|:--|:--|:--|
| Configuración inicial | $$[-\pi/2,\ -\pi/2,\ 0]$$ | Distal a la brida, hacia el operador | Interferencia del antebrazo con el brazo del operador |
| **Configuración final** | $$[-3\pi/2,\ \pi/2,\ \pi]$$ | Plegada hacia la base | Distancia mínima eje–operador de 11.6 cm |

Ambas ramas producen la **misma matriz de orientación** de la brida en los puntos de sujeción. Se verificó que los ejes de la herramienta coinciden, por lo que la geometría de agarre no se altera. El análisis se presenta en [Trayectorias]({{ '/04-trayectorias-ia/' | relative_url }}#4-iteración-guiada-por-pruebas-en-robodk).

## 5. Cinemática inversa

La cinemática inversa (CI) resuelve el problema opuesto a la cinemática directa: **dada una pose deseada de la brida $$(R,p)$$, encontrar los ángulos $$q$$ que la producen**.

En el proyecto se emplean dos métodos complementarios:

**Tabla 3.** Métodos de cinemática inversa implementados.

| Método | Tipo | Qué entrega | Dónde se usa |
|:--|:--|:--|:--|
| **Geométrico en forma cerrada** (`ci_UR15.m`) | Analítico | Los seis ángulos de una pose, en un solo cálculo | Bloque *Cinemática inversa UR15* de Simulink, `entrega_CI_UR15.m` y `ci_dos_orientaciones_UR15.m` |
| **Diferencial** (control de velocidad resuelto, sección 4) | Numérico, iterativo | La velocidad articular $$\dot q$$ que acerca la brida a la pose; los ángulos se obtienen por integración | Bloque *Control Cinemático* de Simulink (mueve al robot) |

El método geométrico satisface el requisito de **CI geométrica con al menos dos orientaciones**. El método diferencial es el que ejecuta el movimiento en Simulink. El bloque *Cinemática inversa UR15* compara ambos en cada paso (sección 5.5). El método de Levenberg–Marquardt, opcional en la especificación, no se implementó.

### 5.1 Método geométrico: idea general

El UR15 tiene tres ejes de muñeca, y la geometría permite **desacoplar** el problema. Primero se ubica el centro de la muñeca, que depende solo de $$p$$ y del eje de aproximación $$a$$. Después se resuelve el resto en un orden en que cada ángulo depende únicamente de los ya calculados.

| Paso | Ángulo | De dónde sale |
|:--:|:--|:--|
| 1 | $$q_1$$ | Vista superior: dirección del centro de la muñeca $$p-d_6\,a$$, corregida por el desfase lateral $$d_4$$ |
| 2 | $$q_5$$ | Componente del eje de aproximación $$a$$ perpendicular al plano del brazo |
| 3 | $$q_6$$ | Componentes de $$n$$ y $$o$$ (giro de la herramienta sobre su eje), divididas entre $$\sin q_5$$ |
| 4 | $$q_2+q_3+q_4$$ | Inclinación total del brazo en su plano vertical, a partir de $$a$$ |
| 5 | $$q_2,\ q_3$$ | Subproblema planar de dos eslabones ($$a_2, a_3$$), resuelto con la ley de cosenos en forma `atan2` |
| 6 | $$q_4$$ | Diferencia: $$q_4=(q_2+q_3+q_4)-(q_2+q_3)$$ |

### 5.2 Selección de la solución

Para una misma pose existen hasta **ocho soluciones**: dos para el hombro, dos para la muñeca y dos para el codo. `ci_UR15` selecciona siempre la misma combinación, fijando el signo de cada raíz cuadrada:

**Tabla 4.** Rama elegida en cada articulación.

| Elección en el código | Rama | Motivo |
|:--|:--|:--|
| `q1 = ... - atan2(-d4, +sqrt(r2))` | Hombro: raíz positiva | Es la rama que contiene la postura HOME del proyecto |
| `S5 = +sqrt(...)`, es decir $$q_5>0$$ | **Muñeca plegada hacia la base** | Es la misma rama del control en Simulink ($$\sigma_d=[-3\pi/2,\ \pi/2,\ \pi]$$); la otra rama interfería con el brazo del operador |
| `q2 = atan2(B,A) - atan2(C, +sqrt(...))` | **Codo arriba** | Mantiene el antebrazo por encima de la superficie de trabajo |

Al final, todos los ángulos se normalizan a $$[-\pi,\pi]$$ con $$\operatorname{atan2}(\sin,\cos)$$. Si se proporciona la solución anterior `q_prev`, se elige el ángulo equivalente más cercano: así la trayectoria no presenta saltos de $$2\pi$$. La función también detecta las poses fuera de alcance (raíz de un número negativo) y la singularidad de muñeca ($$\sin q_5\approx 0$$).

<details markdown="1" open>
<summary><strong>Código completo:</strong> <code>ci_UR15.m</code></summary>

```matlab
function q = ci_UR15(R, p, q_prev)
% Cinemática inversa geométrica del UR15 (tu método, en forma de función)
%   R      : matriz de rotación deseada 3x3 = [n o a]
%   p      : posición deseada de la brida [x y z] en metros (respecto a la base)
%   q_prev : (opcional) solución anterior [rad]; elige el ángulo equivalente
%            más cercano para que la trayectoria no dé vueltas de 360°
%   q      : ángulos articulares [rad], vector columna 6x1

%% Parámetros de DH del UR15
d1=0.2186; d4=0.1824; d5=0.1361; d6=0.1434;
a2=-0.6475; a3=-0.5164;

%% Pose deseada
nx=R(1,1); ox=R(1,2); ax=R(1,3); px=p(1);
ny=R(2,1); oy=R(2,2); ay=R(2,3); py=p(2);
nz=R(3,1); oz=R(3,2); az=R(3,3); pz=p(3);

%% Solución de CI
r2 = (px-ax*d6)^2 + (py-ay*d6)^2 - d4^2;
if r2 < 0, error('ci_UR15: posición fuera del alcance (q1)'); end
q1=atan2(py-ay*d6,px-ax*d6)-atan2(-d4, +sqrt(r2));

S5=+sqrt((-sin(q1)*nx + cos(q1)*ny)^2 + (-sin(q1)*ox + cos(q1)*oy)^2);
if S5 < 1e-6, error('ci_UR15: singularidad de muñeca (q5 = 0)'); end
q5=atan2(S5,sin(q1)*ax-cos(q1)*ay);
q6=atan2(((-sin(q1)*ox + cos(q1)*oy)/(S5)),((sin(q1)*nx - cos(q1)*ny)/(S5)));

q234=atan2((-az/S5),(-(cos(q1)*ax + sin(q1)*ay)/(S5)));
B1= (cos(q1)*px + sin(q1)*py - d5*sin(q234) + d6*cos(q234)*S5);
B2= (pz - d1 + d5*cos(q234)+d6*sin(q234)*S5);
A= -2*B2*a2;
B=  2*B1*a2;
C= +B1^2 + B2^2 + a2^2 - a3^2;
if A^2 + B^2 - C^2 < 0, error('ci_UR15: posición fuera del alcance (q2)'); end
q2=atan2(B,A) - atan2(C, +sqrt(A^2 + B^2 - C^2));
q23=atan2((B2-a2*sin(q2))/(a3),(B1-a2*cos(q2))/a3);
q3=q23-q2;
q4=q234-q23;

%% Normaliza a [-pi, pi] (sustituye los +-2*pi manuales)
q = atan2(sin([q1;q2;q3;q4;q5;q6]), cos([q1;q2;q3;q4;q5;q6]));

%% Continuidad con la solución anterior
if nargin > 2 && ~isempty(q_prev)
    q_prev = q_prev(:);
    dq = q - q_prev;
    q  = q_prev + atan2(sin(dq), cos(dq));
end
```

</details>

### 5.3 Orientaciones empleadas

La orientación deseada se expresa con la matriz $$R=[\,n\;o\;a\,]$$. Sus columnas son los ejes de la herramienta escritos en el marco de la base; el más importante es $$a$$, la dirección en que apunta la pinza.

**Tabla 5.** Orientaciones de la herramienta.

| | Matriz $$R$$ | Eje de aproximación $$a$$ | Uso |
|:--|:--|:--|:--|
| **R1**: pinza hacia abajo | $$\begin{bmatrix}0&1&0\\1&0&0\\0&0&-1\end{bmatrix}$$ | $$(0,0,-1)$$ | Sujeción de frutas y botella, retirada, trayectoria perturbada |
| **R2**: inclinada 45° hacia la mano | $$\begin{bmatrix}-\tfrac{\sqrt2}{2}&0&\tfrac{\sqrt2}{2}\\0&1&0\\-\tfrac{\sqrt2}{2}&0&-\tfrac{\sqrt2}{2}\end{bmatrix}$$ | $$(0.71,\,0,\,-0.71)$$ | Entrega de la fruta en la palma |
| **R(q)**: orientación actual | $$R$$ de la cinemática directa de $$q$$ | Hacia abajo, con el giro que impone $$q_1$$ | Bloque *Cinemática inversa UR15* de Simulink |

- **Por qué R2 está inclinada y no horizontal.** Con la pinza horizontal apuntando al operador (+y), la muñeca quedaba bajo la brida, a 3.7 cm de los dedos. Girar la herramienta sobre su eje no lo corrige, porque solo cambia $$q_6$$. La inclinación de 45° hacia +x sube la muñeca y lleva la holgura a 13 cm.
- **Por qué el bloque de Simulink usa R(q).** El control cinemático mantiene la pinza hacia abajo mediante $$\sigma$$, pero su giro sobre el eje vertical acompaña a $$q_1$$. Con R(q), la CI geométrica resuelve exactamente la misma pose que alcanza el control, y la comparación entre ambos métodos es directa.

### 5.4 Verificación con dos orientaciones: `ci_dos_orientaciones_UR15.m`

Este script resuelve **el mismo punto** con R1 y con R2, comprueba cada solución con la cinemática directa y mueve el robot en RoboDK:

```matlab
p  = [0.60, 0.10, 0.45];   % punto deseado de la brida [m]
R  = {R1, R2};
for k = 1:2
    q = ci_UR15(R{k}, p);                 % cinemática inversa geométrica
    T = cd_UR15(q);                       % comprobación con cinemática directa
    fprintf('  error posición    = %.2e m\n', norm(T(1:3,4).' - p));
    fprintf('  error orientación = %.2e\n',   norm(T(1:3,1:3) - R{k}, 'fro'));
    robot.MoveJ(rad2deg(q.'));
end
```

**Tabla 6.** Resultados para $$p=(0.60,\ 0.10,\ 0.45)$$ m.

| Orientación | $$q$$ [°] | Error de posición | Error de orientación |
|:--|:--|--:|--:|
| R1 | [26.91, −90.50, −121.37, −58.13, 90.00, −153.09] | 5.3·10⁻¹⁶ m | 1.2·10⁻¹⁵ |
| R2 | [32.36, −94.01, −136.92, 1.12, 67.76, 114.13] | 2.7·10⁻¹⁶ m | 5.5·10⁻¹⁶ |

El mismo punto requiere configuraciones distintas según la orientación: R2 inclina la muñeca ($$q_4$$ pasa de −58° a 1° y $$q_5$$ de 90° a 68°). En ambos casos, la cinemática directa reproduce la pose con error de redondeo numérico.

### 5.5 Uso en las tareas y en Simulink

**Ciclos de interacción con CI (`entrega_CI_UR15.m`).** Cada punto de paso se resuelve con la orientación que le corresponde: R1 para tomar y R2 para entregar. La solución del punto anterior se pasa como `q_prev`:

```matlab
Rw = {R1, R1, R1, R1, R2, R2, R2, R1};            % orientación de cada punto de paso
Q(:,1) = Q_home;
for k = 2:size(P,1)-1
    Q(:,k) = ci_UR15(Rw{k}, P(k,:), Q(:,k-1));    % CI geométrica, continua con el punto anterior
end
```

Entre puntos de paso hay dos opciones:

- **Perfil quíntico articular** entre las soluciones de la CI.
- **Recta cartesiana con CI en cada paso** (`metodo = 2`, cuando la orientación no cambia):

```matlab
q = ci_UR15(Ra, Pa + (Pb - Pa)*s, q_prev);       % línea recta cartesiana + CI
```

**Bloque *Cinemática inversa UR15* (Simulink).** El bloque contiene la CI geométrica escrita en su propio código (función local `ci_geometrica`). En cada paso la evalúa con **R1** y con **R2** sobre la posición deseada, y la compara con la **CI diferencial** del control (los ángulos del integrador). El resultado aparece en un *Display* de 3×7: fila 1 = método 1 con R1, fila 2 = método 1 con R2, fila 3 = método 2.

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

**Tabla 7.** Lectura del *Display* del bloque.

| Condición | Fila 1 (geométrica, R1) | Fila 2 (geométrica, R2) | Fila 3 (diferencial) |
|:--|:--|:--|:--|
| Robot en HOME | $$[0,\ -90,\ -90,\ -90,\ 90,\ 180]^\circ$$; error de CD ≈ 0 mm | $$[0,\ -86.2,\ -109.2,\ -29.6,\ 90,\ 90]^\circ$$; error de CD ≈ 0 mm | Igual a la fila 1; diferencia 0° |
| Durante una entrega | Solución con la pinza vertical | Solución con la pinza inclinada | Diferencia ≈ 1°, por el error de seguimiento de milímetros |

{: .note }
> **En resumen:** la CI geométrica calcula los ángulos de una pose de forma directa; la CI diferencial llega a ellos poco a poco, integrando el jacobiano. El proyecto implementa ambas y verifica en línea que producen la misma configuración.
