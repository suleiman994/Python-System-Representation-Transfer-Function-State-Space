# ملخص عربي سريع

## نفس النظام بثلاث طرق

```text
Differential Equation
Transfer Function
State Space
```

## Mass-Spring-Damper

```text
m*x_ddot + c*x_dot + k*x = F
```

```text
G(s) = X(s)/F(s) = 1/(m*s^2 + c*s + k)
```

```text
A =
[ 0        1
 -k/m    -c/m ]
```

## Poles

```text
Roots of denominator
=
Eigenvalues of A
```

في Minimal Realization.

## Stability

```text
All pole real parts negative
→ asymptotically stable
```

## DC Gain

```text
G(0) = 1/k
```

## Frequency Response

```text
G(j*omega)
```

يعطي Magnitude وPhase.

## أهم فكرة

الـPlant نفسها لا تتغير، لكن كل Representation تظهر معلومات مختلفة.

الشرح الكامل والأسئلة مع الإجابات موجودة داخل README.
