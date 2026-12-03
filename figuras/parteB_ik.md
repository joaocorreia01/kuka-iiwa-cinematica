### Parte B — ida e volta da IK

| variante | N | sucesso | erro máx. posição (mm) | erro máx. orientação (°) | iterações (média) | tempo médio (ms) |
|---|---|---|---|---|---|---|
| livre (semente no repouso) | 200 | 100.0% | 4.98e-03 | 2.86e-04 | 155 (mediana 37, máx. 3221) | 42 |
| mesmo ramo de q_i | 200 | 96.0% | 4.94e-03 | 2.86e-04 | 320 (mediana 80, máx. 4443) | 161 |

Sucesso = erro < 0.01 mm e < 0.01° e solução dentro dos limites.

Casos de erro (a IK não devolve q inválido em silêncio):

| pose pedida (ferramenta para baixo) | resultado |
|---|---|
| 1 m à frente (fora do alcance) | IKErro → inalcançável: centro do punho a 1.0022 m do ombro (máx. 0.82 m) |
| encostado no ombro (exigiria |q4| > 120°) | IKErro → limite de junta: punho a 0.3199 m do ombro exigiria |q4| > 120° |
| acima da vaga do palete (alcançável) | solução, ramo (-1, -1, 1), 226 iterações |

- falha (mesmo ramo de q_i): ramo indisponível: nenhuma solução no ramo (-1, 1, -1) dentro dos limites após 40 sementes
- falha (mesmo ramo de q_i): ramo indisponível: nenhuma solução no ramo (-1, -1, -1) dentro dos limites após 40 sementes
- falha (mesmo ramo de q_i): ramo indisponível: nenhuma solução no ramo (1, 1, -1) dentro dos limites após 40 sementes