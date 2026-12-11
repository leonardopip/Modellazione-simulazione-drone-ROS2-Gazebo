# Controllore
## Schema motori
| **Motore zero** | **Motore uno** | **Motore due** | **Motore tre** |
|:---:|:---:|:---:|:---:|
| counter-clock wise | counter-clock wise | clock wise | clock wise |
| <img src="../images/motore_zero.gif" width="200"> | <img src="../images/motore_uno.gif" width="200"> | <img src="../images/motore_due.gif" width="200"> | <img src="../images/motore_tre.gif" width="200"> |

## Schema dinamico 
Data una configurazione del drone a $X$ rispetto al suo sistema di riferimento baricentrico, con braccio del motore lungo $L$ posizionato ad un angolo $\gamma$ rispetto alla direzione perpendicolare al corpo, definisco dunque:

- Constante: A, considerata in prima fase uguale a tutti e quattro i motori: 
    $$
    A = L \space cos(\gamma)
    $$

- Constante: B, considerata in prima fase uguale a tutti e quattro i motori:
    $$
    B = L \space cos(\gamma)
    $$

- Constante: k come la constante del motore
- Constante: b come la constante dovuta all'atrito tra aria e rotori, generatrice dell'imbardata
--- 
### Forze e momenti

- Spinta 
    $$
        T = k \space \left(w_0^2+w_1^2+w_2^2+w_3^2\right)
    $$

- Coppia di roll 
    $$
        \tau_{\theta_x} = A \cdot k \space \left[\left(w_1^2+w_2^2\right)- \left(w_3^2+w_0^2\right)\right]
    $$
- Coppia di pitch 
    $$
        \tau_{\theta_y} = B \cdot k \space \left[\left(w_1^2+w_3^2\right)- \left(w_2^2+w_0^2\right)\right]
    $$

- Coppia di yaw 
    $$
        \tau_{\theta_z} =  b \space \left[-\left(w_0^2+w_1^2\right)+ \left(w_2^2+w_0^3\right)\right]
    $$

Dato che il sistema dinamico di un quadricottero con 6-DoF, attuato tramite quattro motori indipendenti è definito come sottoattuato. Definisco come input di controllo $\left(T, \tau_{\theta_x}, \tau_{\theta_y}, \tau_{\theta_z}\right)^{T}$

$$
\begin{pmatrix}
T \\
\tau_{\theta_x} \\
\tau_{\theta_y} \\
\tau_{\theta_z}
\end{pmatrix}
=
\begin{pmatrix}
k & k & k & k \\
-k\space A & k\space A & k\space A & -k\space A \\
-k\space B & k\space B & -k\space B & k\space B \\
-b & -b & b & b
\end{pmatrix}
\begin{pmatrix}
\omega_0^2 \\
\omega_1^2 \\
\omega_2^2 \\
\omega_3^2
\end{pmatrix}
$$
---
---

## Controllo
Seguendo la proposta di Lee sul controllo geometrico di un quadricottero nel SE(3)
```
@inproceedings{Lee2010GeometricTC,
  title={Geometric Tracking Control of a Quadrotor UAV on SE(3)},
  author={Lee, Taeyoung and Leok, Melvin and McClamroch, N. Harris},
  booktitle={49th IEEE Conference on Decision and Control (CDC)},
  year={2010},
  doi={10.1109/CDC.2010.5717652}
}
```

>>> inserisci formule

### Guadagni 
Dal risultato della linearizzazione del modello simulink volendo ottenere una risposta del secondo ordine con smorzamento unitario.
Partendo dall'anello esterno di controllo sulla posizione cartesiana inizio definendo che oltre allo smorzamento unitario, si pretende un tempo di risposta inferiore a determinati secondi, dalla qua viene poi definita la velocità natuarale del sistema.

#### Anello di posizione
Definita la velocità naturale di controllo si ottiene da 
``` 
INSERIRE FORMULE
```

che il $K_p = \omega_n^2$ e $K_d = 2\zeta \omega_n - \frac{\beta}{m}$ 


#### Anello di assetto
L'anello di controllo dell'assetto essendo interno all'anello di controllo sulla posizione deve essere tra le 6 e le 10 volte piu veloce dell'anello esterno.
Si dimostra che
```
INSERISCI FORMULE
```

$$
K_r = \omega_{attitude}^2 \\
K_{\Omega} = 2\zeta\omega - \frac{d}{I}
$$
