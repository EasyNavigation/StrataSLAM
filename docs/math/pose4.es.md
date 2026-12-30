---
english: cacc7cdeabd6
---

# Pose4 = SE(2)×ℝ

Implementación: `strataslam_core/include/strataslam/geometry/pose4.hpp`, pruebas en
`strataslam_core/test/pose4_test.cpp`. La notación sigue a Solà, Deray, Atchuthan, *A micro Lie theory
for state estimation in robotics* (arXiv:1812.01537): perturbación por la derecha `X ⊕ ξ = X·exp(ξ)`,
`Ad_X`, jacobianos por la izquierda y por la derecha `J_l`, `J_r`.

## Grupo

`X = (θ, t)`, `θ ∈ (−π, π]`, `t ∈ ℝ³`. Actúa sobre los puntos como `x' = R_z(θ)x + t`; como matriz es
la transformación de SE(3) con rotación `R_z(θ)`.

- `X₁X₂ = (θ₁+θ₂, R_z(θ₁)t₂ + t₁)` (con el ángulo llevado de nuevo a su intervalo)
- `X⁻¹ = (−θ, −R_z(−θ)t)`

## Álgebra, exp y log

`ξ = (φ, ρ) ∈ ℝ⁴`, `ρ = (ρx, ρy, ρz)`. Se escribe `ρ_xy = (ρx, ρy)`.

```
exp(ξ) = (φ, ( V(φ)ρ_xy , ρz ))
V(φ)   = (1/φ) [[ sin φ,  −(1−cos φ) ],
                [ 1−cos φ,   sin φ   ]]        V(0) = I
log(X) = (θ, ( V(θ)⁻¹ t_xy , t_z ))
V(θ)⁻¹ = [[ c, θ/2 ], [ −θ/2, c ]],   c = (θ/2)·cot(θ/2)
```

`V⁻¹` se obtiene de `det V = 2(1−cos φ)/φ²`. Cálculo numérico:

- `1−cos φ` se evalúa como `2 sin²(φ/2)` (sin cancelación).
- Para `|φ| < 1e-5` se usan los desarrollos de segundo orden: `sin φ/φ ≈ 1 − φ²/6`,
  `(1−cos φ)/φ ≈ φ/2 − φ³/24`, `c ≈ 1 − φ²/12 − φ⁴/720`.
- `log(exp(ξ)) = ξ` se cumple para `|φ| < π`. `V` no es periódica en φ, así que para `|φ| ≥ π` el par
  `exp`/`log` devuelve el representante con `φ ∈ (−π, π]`, como es habitual en SE(2).

## Adjunta

`X exp(ξ) X⁻¹ = exp(Ad_X ξ)`. Con `J = [[0, −1], [1, 0]]` y `R = R_z(θ)|_{2×2}`:

```
Ad_X = [[ 1,        0,  0 ],
        [ −J t_xy,  R,  0 ],      (−J t_xy = (t_y, −t_x))
        [ 0,        0,  1 ]]
```

## Jacobianos

`J_l(ξ) = ∫₀¹ Ad_{exp(sξ)} ds` (`exp(ξ+δ) ≈ exp(J_l δ)·exp(ξ)`) y `J_r(ξ) = J_l(−ξ)`
(`exp(ξ+δ) ≈ exp(ξ)·exp(J_r δ)`). Al evaluar la integral:

```
J_l = [[ 1,                    0,   0,  0 ],
       [ ρx·d + ρy·e,          a,  −b,  0 ],
       [ ρy·d − ρx·e,          b,   a,  0 ],
       [ 0,                    0,   0,  1 ]]

a = sin φ/φ,  b = (1−cos φ)/φ,  d = (φ − sin φ)/φ²,  e = (1−cos φ)/φ²
J_l⁻¹ = [[ 1, 0, 0 ], [ −V⁻¹ q, V⁻¹, 0 ], [ 0, 0, 1 ]]      q = primera columna, por debajo del 1
```

`d` y `e` usan series (hasta los términos en φ⁵ / φ⁴) por debajo de `|φ| < 1e-2`, donde la forma cerrada perdería
cifras por cancelación. Relaciones comprobadas en las pruebas: `J_l = Ad_{exp ξ} J_r`, `J_r(ξ) = J_l(−ξ)`,
`J J⁻¹ = I`, y los dos jacobianos contra diferencias finitas centradas.

## Integración con GTSAM

`Pose4` deriva de `gtsam::LieGroup<Pose4, 4>` y especializa `gtsam::traits<Pose4>`.
`retract(ξ) = X·exp(ξ)`, `localCoordinates(Y) = log(X⁻¹Y)`; `Expmap(ξ, H)` devuelve `J_r(ξ)` y
`Logmap(X, H)` devuelve `J_r⁻¹(log X)`, como espera el mecanismo de cartas de GTSAM.

## Conversión desde SE(3)

`Pose4::FromPose3` devuelve `θ = atan2(R₁₀, R₀₀)` si tanto |alabeo| como |cabeceo| (convención ZYX) están por
debajo del umbral (2° por defecto); si no, un error: el marco no está alineado con la gravedad.
