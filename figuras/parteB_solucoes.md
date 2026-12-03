### Parte B — múltiplas soluções para a pose acima da vaga do palete

| ramo (sinais q2, q4, q6) | q (°) | erro pos. (mm) | erro ori. (°) | ‖q − q_home‖ (°) |
|---|---|---|---|---|
| (1, 1, 1) | -26 90 66 82 -87 114 73 | 1.2e-03 | 2.4e-04 | 250 |
| (1, 1, -1) | -26 50 117 82 45 -75 -93 | 1.3e-03 | 2.4e-04 | 246 |
| (1, -1, 1) | -38 40 -40 -82 26 67 99 | 1.3e-03 | 2.2e-04 | 134 |
| (1, -1, -1) | -30 46 -55 -82 -142 -72 -89 | 1.5e-03 | 2.7e-04 | 192 |
| (-1, 1, 1) | 143 -41 -41 82 -152 68 98 | 1.6e-03 | 2.7e-04 | 311 |
| (-1, 1, -1) | 95 -38 34 82 -22 -66 -48 | 1.4e-03 | 2.3e-04 | 232 |
| (-1, -1, 1) | 85 -45 -127 -82 -37 71 142 | 1.2e-03 | 2.1e-04 | 241 |
| (-1, -1, -1) | 75 -73 -86 -82 106 -96 -21 | 1.2e-03 | 2.4e-04 | 219 |

Note que |q4| é igual em todos os ramos: a distância ombro–punho só depende de q4. Sem ramo pedido, o código fica com a solução mais próxima do repouso: (1, -1, 1).
