---
english: 676d2179b2f0
---

# Pose4 = SE(2)×ℝ

Implementación: `strataslam_core/include/strataslam/geometry/pose4.hpp`, pruebas en
`strataslam_core/test/pose4_test.cpp`. La notación sigue a Solà, Deray, Atchuthan, *A micro Lie theory
for state estimation in robotics* (arXiv:1812.01537): perturbación por la derecha $X \oplus \xi = X \exp(\xi)$,
$\mathrm{Ad}_X$, jacobianos por la izquierda y por la derecha $J_l$, $J_r$.

## Grupo

$X = (\theta, t)$, $\theta \in (-\pi, \pi]$, $t \in \mathbb{R}^3$. Actúa sobre los puntos como $x' = R_z(\theta)\,x + t$; como matriz es
la transformación de SE(3) con rotación $R_z(\theta)$.

- $X_1 X_2 = (\theta_1 + \theta_2,\; R_z(\theta_1)\,t_2 + t_1)$ (con el ángulo llevado de nuevo a su intervalo)
- $X^{-1} = (-\theta,\; -R_z(-\theta)\,t)$

## Álgebra, exp y log

$\xi = (\varphi, \rho) \in \mathbb{R}^4$, $\rho = (\rho_x, \rho_y, \rho_z)$. Se escribe $\rho_{xy} = (\rho_x, \rho_y)$.

$$
\exp(\xi) = \bigl(\varphi,\; (V(\varphi)\,\rho_{xy},\; \rho_z)\bigr) \qquad
V(\varphi) = \frac{1}{\varphi} \begin{bmatrix} \sin\varphi & -(1 - \cos\varphi) \\ 1 - \cos\varphi & \sin\varphi \end{bmatrix} \qquad V(0) = I
$$

$$
\log(X) = \bigl(\theta,\; (V(\theta)^{-1}\,t_{xy},\; t_z)\bigr) \qquad
V(\theta)^{-1} = \begin{bmatrix} c & \theta/2 \\ -\theta/2 & c \end{bmatrix} \qquad c = \frac{\theta}{2}\cot\frac{\theta}{2}
$$

$V^{-1}$ se obtiene de $\det V = 2(1 - \cos\varphi)/\varphi^2$. Cálculo numérico:

- $1 - \cos\varphi$ se evalúa como $2\sin^2(\varphi/2)$ (sin cancelación).
- Para $|\varphi| < 10^{-5}$ se usan los desarrollos de segundo orden: $\sin\varphi/\varphi \approx 1 - \varphi^2/6$,
  ${(1 - \cos\varphi)}/\varphi \approx \varphi/2 - \varphi^3/24$, $c \approx 1 - \varphi^2/12 - \varphi^4/720$.
- $\log(\exp(\xi)) = \xi$ se cumple para $|\varphi| < \pi$. $V$ no es periódica en $\varphi$, así que para $|\varphi| \ge \pi$ el par
  $\exp/\log$ devuelve el representante con $\varphi \in (-\pi, \pi]$, como es habitual en SE(2).

## Adjunta

$X \exp(\xi)\,X^{-1} = \exp(\mathrm{Ad}_X\,\xi)$. Con $J = \begin{bmatrix} 0 & -1 \\ 1 & 0 \end{bmatrix}$ y $R = R_z(\theta)|_{2\times 2}$:

$$
\mathrm{Ad}_X = \begin{bmatrix} 1 & 0 & 0 \\ -J\,t_{xy} & R & 0 \\ 0 & 0 & 1 \end{bmatrix} \qquad -J\,t_{xy} = (t_y, -t_x)
$$

## Jacobianos

$J_l(\xi) = \int_0^1 \mathrm{Ad}_{\exp(s\xi)}\,ds$ ($\exp(\xi + \delta) \approx \exp(J_l\,\delta)\exp(\xi)$) y $J_r(\xi) = J_l(-\xi)$
($\exp(\xi + \delta) \approx \exp(\xi)\exp(J_r\,\delta)$). Al evaluar la integral:

$$
J_l = \begin{bmatrix} 1 & 0 & 0 & 0 \\ \rho_x d + \rho_y e & a & -b & 0 \\ \rho_y d - \rho_x e & b & a & 0 \\ 0 & 0 & 0 & 1 \end{bmatrix}
$$

$$
a = \frac{\sin\varphi}{\varphi} \qquad b = \frac{1 - \cos\varphi}{\varphi} \qquad d = \frac{\varphi - \sin\varphi}{\varphi^2} \qquad e = \frac{1 - \cos\varphi}{\varphi^2}
$$

$$
J_l^{-1} = \begin{bmatrix} 1 & 0 & 0 \\ -V^{-1} q & V^{-1} & 0 \\ 0 & 0 & 1 \end{bmatrix}
$$

donde $q$ es la primera columna de $J_l$, por debajo de su 1.

$d$ y $e$ usan series (hasta los términos en $\varphi^5$ / $\varphi^4$) por debajo de $|\varphi| < 10^{-2}$, donde la forma cerrada perdería
cifras por cancelación. Relaciones comprobadas en las pruebas: $J_l = \mathrm{Ad}_{\exp\xi}\,J_r$, $J_r(\xi) = J_l(-\xi)$,
$J J^{-1} = I$, y los dos jacobianos contra diferencias finitas centradas.

## Integración con GTSAM

`Pose4` deriva de `gtsam::LieGroup<Pose4, 4>` y especializa `gtsam::traits<Pose4>`.
`retract(ξ) = X·exp(ξ)`, `localCoordinates(Y) = log(X⁻¹Y)`; `Expmap(ξ, H)` devuelve $J_r(\xi)$ y
`Logmap(X, H)` devuelve $J_r^{-1}(\log X)$, como espera el mecanismo de cartas de GTSAM.

## Conversión desde SE(3)

`Pose4::FromPose3` devuelve $\theta = \operatorname{atan2}(R_{10}, R_{00})$ si tanto |alabeo| como |cabeceo| (convención ZYX) están por
debajo del umbral (2° por defecto); si no, un error: el marco no está alineado con la gravedad.
