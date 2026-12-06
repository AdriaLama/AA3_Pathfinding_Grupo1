# Benchmark de pathfinding - aa3_maze

20 parejas origen/destino (semilla 2024, distancia octil >= 20 casillas, todas con camino). Tiempo = media de 20 ejecuciones por pareja, sin registrar la exploracion.

| Algoritmo | Nodos min | Nodos max | Nodos media | Tiempo min (us) | Tiempo max (us) | Tiempo media (us) | Coste min | Coste max | Coste media |
|---|---|---|---|---|---|---|---|---|---|
| BFS | 789 | 3120 | 2260.1 | 601.9 | 2216.3 | 1540.0 | 30.66 | 191.64 | 106.06 |
| Dijkstra | 716 | 3117 | 2259.9 | 842.9 | 3368.3 | 2462.2 | 30.66 | 191.64 | 105.93 |
| Greedy | 62 | 1711 | 685.9 | 194.0 | 1849.2 | 885.8 | 35.73 | 268.65 | 145.37 |
| A* | 127 | 2894 | 1490.0 | 315.6 | 4138.6 | 2182.1 | 30.66 | 191.64 | 105.93 |

## Optimalidad (respecto al coste de Dijkstra)

| Algoritmo | Parejas no optimas | Sobrecoste medio (solo no optimas) | Sobrecoste max |
|---|---|---|---|
| BFS | 1 / 20 | 1.7 % | 1.7 % |
| Dijkstra | 0 / 20 | 0.0 % | 0.0 % |
| Greedy | 20 / 20 | 35.5 % | 77.1 % |
| A* | 0 / 20 | 0.0 % | 0.0 % |

## Parejas (origen -> destino, en casillas)

1. (38,12) -> (57,2)
2. (63,13) -> (2,6)
3. (46,30) -> (2,28)
4. (8,1) -> (58,48)
5. (9,38) -> (63,61)
6. (1,28) -> (49,14)
7. (24,16) -> (52,6)
8. (26,61) -> (13,16)
9. (16,18) -> (40,49)
10. (30,51) -> (45,34)
11. (18,56) -> (26,18)
12. (61,50) -> (30,48)
13. (47,26) -> (22,4)
14. (9,38) -> (38,53)
15. (2,57) -> (58,12)
16. (58,32) -> (54,57)
17. (61,16) -> (46,55)
18. (9,1) -> (60,35)
19. (36,33) -> (4,59)
20. (18,15) -> (63,4)
