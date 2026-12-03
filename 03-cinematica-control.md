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
- la solución geométrica de la cinemática inversa con dos orientaciones.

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

## 5. Cinemática inversa geométrica

`ci_UR15(R, p, q_prev)` obtiene la solución en forma cerrada a partir de la pose deseada $$(R,p)$$:

1. $$q_1$$ a partir del centro de la muñeca, $$p-d_6\,a$$, y del desplazamiento lateral $$d_4$$.
2. $$q_5$$ a partir de $$\sin q_5=\sqrt{(-s_1n_x+c_1n_y)^2+(-s_1o_x+c_1o_y)^2}$$ y $$\cos q_5=s_1a_x-c_1a_y$$.
3. $$q_6$$ a partir de las componentes de $$n$$ y $$o$$ normalizadas por $$\sin q_5$$.
4. $$q_2+q_3+q_4$$ a partir de la componente vertical de $$a$$.
5. $$q_2$$ y $$q_3$$ resolviendo el subproblema planar de dos eslabones ($$a_2,a_3$$).
6. $$q_4=(q_2+q_3+q_4)-(q_2+q_3)$$.

Los ángulos se normalizan con $$\operatorname{atan2}(\sin,\cos)$$. Cuando se proporciona la solución previa, se selecciona el representante angular más cercano, lo que garantiza continuidad en trayectorias muestreadas. La función detecta puntos fuera del espacio de trabajo y la singularidad de muñeca ($$\sin q_5\approx0$$).

### 5.1 Orientaciones evaluadas

**Tabla 3.** Orientaciones de la herramienta empleadas en la demostración de cinemática inversa.

| | Matriz de rotación | Eje de aproximación $$a$$ | Uso |
|:--|:--|:--|:--|
| **R1** | $$\begin{bmatrix}0&1&0\\1&0&0\\0&0&-1\end{bmatrix}$$ | $$(0,0,-1)$$: vertical descendente | Sujeción de objetos, retirada y botella |
| **R2** | $$\begin{bmatrix}-\tfrac{\sqrt2}{2}&0&\tfrac{\sqrt2}{2}\\0&1&0\\-\tfrac{\sqrt2}{2}&0&-\tfrac{\sqrt2}{2}\end{bmatrix}$$ | $$(0.71,0,-0.71)$$: inclinado 45° hacia la mano | Entrega en la palma |

- `ci_dos_orientaciones_UR15.m` resuelve el punto $$p=(0.60,0.10,0.45)$$ con R1 y R2, valida cada solución con la cinemática directa (error ≈ $$10^{-15}$$) y la ejecuta en RoboDK.
- `entrega_CI_UR15.m` aplica la cinemática inversa en los cinco ciclos de interacción: sujeción con R1 y entrega con R2.

{: .note }
> La primera versión de R2 empleaba un eje de aproximación horizontal hacia el operador (+y). En esa postura la muñeca quedaba bajo la brida, a 3.7 cm de los dedos del operador. Una rotación de la herramienta sobre su propio eje no modifica esta condición, porque solo altera $$q_6$$. La inclinación de 45° hacia +x reubica la muñeca por encima y por detrás de la brida: la holgura con el operador sube a 13 cm y la holgura con el escritorio es de 10 cm.
