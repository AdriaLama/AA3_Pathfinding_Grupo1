# Benchmark TSP (banderas) - aa3_flags

Compilacion: DEBUG (los tiempos estan inflados; repite en Release para la memoria).

5 instancias por K (semilla 2024): origen, destino y K banderas aleatorios y alcanzables; las banderas de K son las primeras K de la lista de cada instancia. Tiempos = media de las instancias. Matriz = coste de calcular las distancias con A*; Fuerza bruta y Vecino = solo resolver el orden.

| K | K! | Inst. | Matriz A* (us) | Fuerza bruta (us) | Vecino cercano (us) | Coste optimo | Coste vecino | Vecino/optimo (media) | Vecino/optimo (max) | Fuerza bruta > 16 ms |
|---|---|---|---|---|---|---|---|---|---|---|
| 1 | 1 | 5 | 735.7 | 1.8 | 0.63 | 72.05 | 72.05 | 1.000 | 1.000 | no |
| 2 | 2 | 5 | 1618.7 | 3.5 | 1.06 | 91.05 | 91.22 | 1.002 | 1.008 | no |
| 3 | 6 | 5 | 2820.7 | 4.2 | 1.56 | 111.13 | 112.93 | 1.014 | 1.062 | no |
| 4 | 24 | 5 | 4798.7 | 12.4 | 2.09 | 140.42 | 149.30 | 1.057 | 1.147 | no |
| 5 | 120 | 5 | 6305.6 | 50.8 | 2.35 | 155.82 | 166.32 | 1.072 | 1.174 | no |
| 6 | 720 | 5 | 8224.9 | 306.2 | 2.68 | 162.46 | 183.79 | 1.130 | 1.179 | no |
| 7 | 5040 | 5 | 10570.4 | 2322.9 | 2.94 | 170.14 | 195.58 | 1.152 | 1.205 | no |
| 8 | 40320 | 5 | 13704.1 | 17466.0 | 3.33 | 181.69 | 203.49 | 1.120 | 1.162 | si |
| 9 | 362880 | 5 | 17796.7 | 170095.8 | 3.49 | 192.89 | 216.19 | 1.119 | 1.158 | si |
| 10 | 3628800 | 1 | 21377.0 | 1635075.3 | 5.75 | 210.65 | 230.51 | 1.094 | 1.094 | si |
| 11 | 39916800 | - | - | no medida (>2 s estimado) | - | - | - | - | - | si |
| 12 | 479001600 | - | - | no medida (>2 s estimado) | - | - | - | - | - | si |

- Primera K en la que la fuerza bruta (solo resolver) supera los 16 ms: **K = 8**.
- Primera K en la que matriz + fuerza bruta supera los 16 ms: **K = 8**.
