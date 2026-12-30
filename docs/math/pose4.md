# Pose4 = SE(2)×ℝ

Implementation: `strataslam_core/include/strataslam/geometry/pose4.hpp`, tests in
`strataslam_core/test/pose4_test.cpp`. Notation follows Solà, Deray, Atchuthan, *A micro Lie theory
for state estimation in robotics* (arXiv:1812.01537): right-perturbation $X \oplus \xi = X \exp(\xi)$,
$\mathrm{Ad}_X$, left/right Jacobians $J_l$, $J_r$.

## Group

$X = (\theta, t)$, $\theta \in (-\pi, \pi]$, $t \in \mathbb{R}^3$. It acts on points as $x' = R_z(\theta)\,x + t$; as a matrix it is
the SE(3) transform with rotation $R_z(\theta)$.

- $X_1 X_2 = (\theta_1 + \theta_2,\; R_z(\theta_1)\,t_2 + t_1)$ (angle re-wrapped)
- $X^{-1} = (-\theta,\; -R_z(-\theta)\,t)$

## Algebra, exp and log

$\xi = (\varphi, \rho) \in \mathbb{R}^4$, $\rho = (\rho_x, \rho_y, \rho_z)$. Write $\rho_{xy} = (\rho_x, \rho_y)$.

$$
\exp(\xi) = \bigl(\varphi,\; (V(\varphi)\,\rho_{xy},\; \rho_z)\bigr) \qquad
V(\varphi) = \frac{1}{\varphi} \begin{bmatrix} \sin\varphi & -(1 - \cos\varphi) \\ 1 - \cos\varphi & \sin\varphi \end{bmatrix} \qquad V(0) = I
$$

$$
\log(X) = \bigl(\theta,\; (V(\theta)^{-1}\,t_{xy},\; t_z)\bigr) \qquad
V(\theta)^{-1} = \begin{bmatrix} c & \theta/2 \\ -\theta/2 & c \end{bmatrix} \qquad c = \frac{\theta}{2}\cot\frac{\theta}{2}
$$

$V^{-1}$ follows from $\det V = 2(1 - \cos\varphi)/\varphi^2$. Numerics:

- $1 - \cos\varphi$ is evaluated as $2\sin^2(\varphi/2)$ (no cancellation).
- For $|\varphi| < 10^{-5}$ the second-order expansions are used: $\sin\varphi/\varphi \approx 1 - \varphi^2/6$,
  ${(1 - \cos\varphi)}/\varphi \approx \varphi/2 - \varphi^3/24$, $c \approx 1 - \varphi^2/12 - \varphi^4/720$.
- $\log(\exp(\xi)) = \xi$ holds for $|\varphi| < \pi$. $V$ is not periodic in $\varphi$, so for $|\varphi| \ge \pi$ the pair
  $\exp/\log$ returns the representative with $\varphi \in (-\pi, \pi]$, as usual for SE(2).

## Adjoint

$X \exp(\xi)\,X^{-1} = \exp(\mathrm{Ad}_X\,\xi)$. With $J = \begin{bmatrix} 0 & -1 \\ 1 & 0 \end{bmatrix}$ and $R = R_z(\theta)|_{2\times 2}$:

$$
\mathrm{Ad}_X = \begin{bmatrix} 1 & 0 & 0 \\ -J\,t_{xy} & R & 0 \\ 0 & 0 & 1 \end{bmatrix} \qquad -J\,t_{xy} = (t_y, -t_x)
$$

## Jacobians

$J_l(\xi) = \int_0^1 \mathrm{Ad}_{\exp(s\xi)}\,ds$ ($\exp(\xi + \delta) \approx \exp(J_l\,\delta)\exp(\xi)$) and $J_r(\xi) = J_l(-\xi)$
($\exp(\xi + \delta) \approx \exp(\xi)\exp(J_r\,\delta)$). Evaluating the integral:

$$
J_l = \begin{bmatrix} 1 & 0 & 0 & 0 \\ \rho_x d + \rho_y e & a & -b & 0 \\ \rho_y d - \rho_x e & b & a & 0 \\ 0 & 0 & 0 & 1 \end{bmatrix}
$$

$$
a = \frac{\sin\varphi}{\varphi} \qquad b = \frac{1 - \cos\varphi}{\varphi} \qquad d = \frac{\varphi - \sin\varphi}{\varphi^2} \qquad e = \frac{1 - \cos\varphi}{\varphi^2}
$$

$$
J_l^{-1} = \begin{bmatrix} 1 & 0 & 0 \\ -V^{-1} q & V^{-1} & 0 \\ 0 & 0 & 1 \end{bmatrix}
$$

where $q$ is the first column of $J_l$ below its 1.

$d$ and $e$ use series (to $\varphi^5$ / $\varphi^4$ terms) below $|\varphi| < 10^{-2}$, where the closed form would lose
digits to cancellation. Relations verified in tests: $J_l = \mathrm{Ad}_{\exp\xi}\,J_r$, $J_r(\xi) = J_l(-\xi)$,
$J J^{-1} = I$, and both against central finite differences.

## GTSAM integration

`Pose4` derives from `gtsam::LieGroup<Pose4, 4>` and specialises `gtsam::traits<Pose4>`.
`retract(ξ) = X·exp(ξ)`, `localCoordinates(Y) = log(X⁻¹Y)`; `Expmap(ξ, H)` returns $J_r(\xi)$ and
`Logmap(X, H)` returns $J_r^{-1}(\log X)$, as GTSAM's chart machinery expects.

## Conversion from SE(3)

`Pose4::FromPose3` returns $\theta = \operatorname{atan2}(R_{10}, R_{00})$ if both |roll| and |pitch| (ZYX convention) are
below the threshold (default 2°), otherwise an error: the frame is not gravity-aligned.
