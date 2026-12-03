# Diário de IA

## Ferramentas

| Ferramenta | Usada para |
|---|---|
| Claude (Anthropic), pelo app do Claude | gerar a estrutura do código (cinemática, cenários, testes), o relatório e explicar o código |

## O que a IA sozinha não conseguiu fazer

- **Rodar o MuJoCo.** O ambiente da IA não conseguiu instalar o simulador; ela testou o código só com uma imitação cinemática, sem dinâmica. A validação da FK, a comparação da jacobiana com o `mj_jacSite` e todos os dados dos cenários saíram da minha máquina.
- **Prever o comportamento dinâmico.** Os dois problemas abaixo (episódios 1 e 2) só apareceram no simulador real.

## Episódio 1 — ganho do servo de velocidade da J3

| Campo | |
|---|---|
| Objetivo | conferir se os servos de velocidade seguem o comando |
| Pedido | pedi à IA uma forma de comparar q̇ comandado × medido |
| O que veio | ganhos kv escolhidos pela IA sem rodar a dinâmica (J3: kv = 150) e um script de comparação |
| Estava correto? | parcialmente |
| Como verifiquei | rodei o script no CSV do cenário 1: seis juntas seguiram o comando, mas a J3 ficou com erro de ~0,13 °/s em patamar durante as rampas de aceleração |
| Intervenção | a causa é o acoplamento inercial: a compensação `qfrc_bias` cobre gravidade e Coriolis, mas não M(q)·q̈. Se for isso, o erro é torque/kv, então dobrar o kv deveria cortá-lo pela metade. Mudei kv para 300 e o erro caiu para ~0,07 °/s. |
| Evidência | `figuras/verificacao_servo_kv150.png` × `figuras/verificacao_servo_kv300.png` |

## Episódio 2 — pseudo-inversa na singularidade (cenário 2)

| Campo | |
|---|---|
| Objetivo | descrever no relatório o que a pseudo-inversa faz perto de q4 = 0 |
| Pedido | discussão dos resultados do cenário 2 |
| O que veio | texto dizendo que o escalonamento mantém q̇ dentro do limite de velocidade |
| Estava correto? | não |
| Como verifiquei | nos CSVs do MuJoCo: q4 troca de sinal quase a cada passo entre t = 2,52 s e 3,20 s (vibra em ±0,15°). O comando respeitou os limites (J4 = 75 °/s, J6 = 56 °/s), mas o medido chegou a 171 °/s na J4 e 414 °/s na J6, 3× o limite |
| Intervenção | reescrevi o parágrafo do cenário 2: saturar o comando não basta, porque as inversões bruscas geram trancos inerciais que os servos não seguram. Com DLS isso não acontece. |
| Evidência | saída de `verifica_cenario2.py` e `verifica_cmd.py`; `figuras/verificacao_servo_cenario2_pinv.png` |

## Episódio 3 — convenção da cinemática direta

| Campo | |
|---|---|
| Objetivo | cinemática direta como pedida na disciplina |
| Pedido | gerar a FK do iiwa |
| O que veio | FK por produto de exponenciais |
| Estava correto? | sim numericamente, mas inadequado: eu queria DH, a convenção usada em aula |
| Como verifiquei | pedi a troca para DH clássico e rodei de novo a Parte A: erro máximo de 7×10⁻¹³ mm e 4×10⁻¹⁴° contra o MuJoCo, sem offset nem sinal trocado |
| Intervenção | troquei para DH clássico; a jacobiana passou a ser calculada pelos frames DH (z_{i−1} × (p_e − o_{i−1})) e continuou batendo com o `mj_jacSite` |
| Evidência | tabela DH no relatório; `figuras/parteA_fk.md` |