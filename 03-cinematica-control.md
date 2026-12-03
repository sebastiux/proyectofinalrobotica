---
layout: default
title: Cinemática y control
nav_order: 4
math: true
---

# Cinemática y control del UR15

Esta página resume el modelo que usan el Simulink y la demo de cinemática inversa. El código completo está en [`UR15_proyecto/`](https://github.com/sebastiux/proyectofinalrobotica/tree/main/UR15_proyecto).

---

## 1) Parámetros de Denavit–Hartenberg

Parámetros DH estándar del UR15, tomados de la tabla oficial de Universal Robots:

| Articulación | $$\theta_i$$ | $$d_i$$ [m] | $$a_i$$ [m] | $$\alpha_i$$ |
|:--:|:--:|--:|--:|:--:|
| 1 | $$q_1$$ | 0.2186 | 0 | $$\pi/2$$ |
| 2 | $$q_2$$ | 0 | −0.6475 | 0 |
| 3 | $$q_3$$ | 0 | −0.5164 | 0 |
| 4 | $$q_4$$ | 0.1824 | 0 | $$\pi/2$$ |
| 5 | $$q_5$$ | 0.1361 | 0 | $$-\pi/2$$ |
| 6 | $$q_6$$ | 0.1434 | 0 | 0 |

Respecto al UR3 original del curso solo cambian $$d_1, a_2, a_3, d_4, d_5, d_6$$: la estructura de las ecuaciones es la misma.

## 2) Cinemática directa

Cada articulación aporta una matriz homogénea

$$
{}^{i-1}T_i=\begin{bmatrix}
\cos\theta_i & -\sin\theta_i\cos\alpha_i & \sin\theta_i\sin\alpha_i & a_i\cos\theta_i\\
\sin\theta_i & \cos\theta_i\cos\alpha_i & -\cos\theta_i\sin\alpha_i & a_i\sin\theta_i\\
0 & \sin\alpha_i & \cos\alpha_i & d_i\\
0&0&0&1
\end{bmatrix},
\qquad
{}^{0}T_6={}^{0}T_1\,{}^{1}T_2\cdots{}^{5}T_6=\begin{bmatrix}R & p\\ 0 & 1\end{bmatrix}
$$

donde $$R=[\,n\;o\;a\,]$$ es la orientación de la brida y $$p$$ su posición. La implementa `cd_UR15.m` en MATLAB y el subsistema **Cinemática directa UR15** en Simulink, que devuelve $$x, y, z$$ al lazo de control.

**HOME** del proyecto: $$q_0=[0,\,-90,\,-90,\,-90,\,90,\,180]^\circ$$, con la brida en $$p_0=(0.6525,\,-0.1824,\,0.7227)$$ m y la pinza hacia abajo.

## 3) Jacobiano

El jacobiano de posición $$J_p\in\mathbb{R}^{3\times6}$$ se obtuvo **simbólicamente**: se derivó cada componente de $$p(q)$$ respecto a cada $$q_i$$ y se simplificó. Por ejemplo:

$$
\frac{\partial z}{\partial q_2}=a_2\cos q_2+a_3\cos(q_2+q_3)+d_5\sin(q_2+q_3+q_4)-d_6\sin q_5\cos(q_2+q_3+q_4)
$$

La sexta articulación no mueve la brida ($$\partial p/\partial q_6=0$$) y la primera no cambia su altura ($$\partial z/\partial q_1=0$$).

Además de llegar a un punto, la pinza debe **apuntar hacia abajo** todo el tiempo. Para el UR15 eso se cumple con tres combinaciones de articulaciones, que se agregan como filas de orientación:

$$
\sigma = J_o\,q=\begin{bmatrix}q_2+q_3+q_4\\ q_5\\ q_6\end{bmatrix},
\qquad
J_o=\begin{bmatrix}0&1&1&1&0&0\\0&0&0&0&1&0\\0&0&0&0&0&1\end{bmatrix},
\qquad
J_a=\begin{bmatrix}J_p\\ J_o\end{bmatrix}\in\mathbb{R}^{6\times6}
$$

## 4) Control cinemático

La ley de control lleva la brida a la posición deseada $$X_d(t)$$ y mantiene la orientación $$\sigma_d$$:

$$
\dot q = J_a^{+}\begin{bmatrix}\dot X_d - K\,(X-X_d)\\ -K_o\,(\sigma-\sigma_d)\end{bmatrix},
\qquad K=\mathrm{diag}(K_x,K_y,K_z),\quad K_o=1
$$

- $$\dot X_d$$ es la **prealimentación**: con ella el robot sigue la trayectoria con error de milímetros aunque $$K$$ sea pequeña.
- $$-K(X-X_d)$$ corrige el error acumulado: con $$\dot X_d$$ exacta, el error de posición decae como $$e^{-Kt}$$.
- $$J_a^{+}$$ es la pseudoinversa (`pinv`), que se comporta bien cerca de las singularidades.
- Un integrador convierte $$\dot q$$ en $$q$$; su condición inicial es HOME.

### Elección de la rama de la muñeca

La pinza apunta hacia abajo con dos combinaciones distintas de la muñeca, y la ley de control se queda en la que se le pida con $$\sigma_d$$:

| | $$\sigma_d=[q_2{+}q_3{+}q_4,\;q_5,\;q_6]$$ | Dónde queda la muñeca | Resultado |
|:--|:--|:--|:--|
| Versión inicial | $$[-\pi/2,\;-\pi/2,\;0]$$ | Más allá de la brida, hacia la persona | El antebrazo tocaba el brazo de la persona al entregar |
| **Versión final** | $$[-3\pi/2,\;\pi/2,\;\pi]$$ | Plegada hacia el robot | 11.6 cm de holgura en la entrega |

Las dos ramas dan **exactamente la misma orientación** de la pinza: se comprobó que la rotación de la brida en las posiciones de agarre es idéntica, así que los dedos sujetan las frutas igual. El análisis está en [Trayectorias]({{ '/04-trayectorias-ia/' | relative_url }}#paso-4-iterar-con-cada-prueba-en-robodk).

## 5) Cinemática inversa geométrica

`ci_UR15(R, p, q_prev)` resuelve las seis articulaciones a partir de la pose deseada $$(R, p)$$, en forma cerrada:

1. **$$q_1$$** con el centro de la muñeca $$p - d_6\,a$$ y el desfase lateral $$d_4$$.
2. **$$q_5$$** con $$\sin q_5=\sqrt{(-s_1n_x+c_1n_y)^2+(-s_1o_x+c_1o_y)^2}$$ y $$\cos q_5=s_1a_x-c_1a_y$$.
3. **$$q_6$$** con las componentes de $$n$$ y $$o$$ divididas entre $$\sin q_5$$.
4. **$$q_2+q_3+q_4$$** con la componente vertical de $$a$$.
5. **$$q_2$$ y $$q_3$$** resolviendo el brazo planar de dos eslabones ($$a_2, a_3$$).
6. **$$q_4$$** $$=(q_2+q_3+q_4)-(q_2+q_3)$$.

Después normaliza cada ángulo con `atan2(sin, cos)` y, si recibe la solución anterior, elige el ángulo equivalente más cercano para que la trayectoria no dé vueltas de 360°. Detecta los casos fuera de alcance y la singularidad de muñeca ($$\sin q_5\approx0$$).

### Dos orientaciones

| | Matriz | Eje de aproximación $$a$$ | Uso |
|:--|:--|:--|:--|
| **R1** | $$\begin{bmatrix}0&1&0\\1&0&0\\0&0&-1\end{bmatrix}$$ | $$(0,0,-1)$$: pinza hacia abajo | Tomar frutas y botella, basura, vodka |
| **R2** | $$\begin{bmatrix}-\tfrac{\sqrt2}{2}&0&\tfrac{\sqrt2}{2}\\0&1&0\\-\tfrac{\sqrt2}{2}&0&-\tfrac{\sqrt2}{2}\end{bmatrix}$$ | $$(0.71,0,-0.71)$$: inclinada 45° hacia la mano | Entregar la fruta en la mano |

`ci_dos_orientaciones_UR15.m` resuelve el mismo punto $$p=(0.60, 0.10, 0.45)$$ con R1 y R2, verifica con la cinemática directa (error ≈ $$10^{-15}$$) y mueve el robot a cada solución.

`entrega_CI_UR15.m` usa la CI en los cinco comandos de voz: toma con R1, entrega con R2 y resuelve la CI en cada waypoint (y en cada paso, cuando la trayectoria es cartesiana).

{: .note }
> La primera R2 era **horizontal** y apuntaba a la persona (+y). En esa pose la muñeca quedaba debajo de la brida, justo frente a los dedos de la persona (3.7 cm del eje). Girar la pinza sobre su eje no ayuda, porque solo cambia $$q_6$$. Inclinarla 45° hacia +x deja la muñeca arriba y atrás: 13 cm de holgura con la persona y 10 cm con el escritorio.
