# Benchmark de pathfinding - aa3_utrap

20 parejas origen/destino (semilla 2024, distancia octil >= 20 casillas, todas con camino). Tiempo = media de 20 ejecuciones por pareja, sin registrar la exploracion.

| Algoritmo | Nodos min | Nodos max | Nodos media | Tiempo min (us) | Tiempo max (us) | Tiempo media (us) | Coste min | Coste max | Coste media |
|---|---|---|---|---|---|---|---|---|---|
| BFS | 1002 | 4005 | 2584.5 | 702.8 | 2404.2 | 1589.4 | 23.14 | 78.25 | 46.07 |
| Dijkstra | 984 | 3986 | 2602.4 | 1065.9 | 4452.6 | 2855.3 | 23.14 | 78.25 | 46.07 |
| Greedy | 18 | 270 | 57.5 | 137.0 | 451.0 | 208.8 | 23.14 | 88.98 | 48.63 |
| A* | 18 | 1119 | 204.9 | 140.1 | 1977.6 | 442.2 | 23.14 | 78.25 | 46.07 |

## Optimalidad (respecto al coste de Dijkstra)

| Algoritmo | Parejas no optimas | Sobrecoste medio (solo no optimas) | Sobrecoste max |
|---|---|---|---|
| BFS | 0 / 20 | 0.0 % | 0.0 % |
| Dijkstra | 0 / 20 | 0.0 % | 0.0 % |
| Greedy | 6 / 20 | 14.7 % | 34.8 % |
| A* | 0 / 20 | 0.0 % | 0.0 % |

## Parejas (origen -> destino, en casillas)

1. (38,12) -> (57,2)
2. (63,13) -> (2,6)
3. (8,1) -> (58,48)
4. (9,38) -> (63,61)
5. (1,28) -> (49,14)
6. (24,16) -> (52,6)
7. (26,61) -> (13,16)
8. (16,18) -> (40,49)
9. (30,51) -> (45,34)
10. (43,18) -> (40,47)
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
