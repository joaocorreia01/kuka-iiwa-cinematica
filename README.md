# KUKA LBR iiwa 14: cinemática e controle de velocidade (MuJoCo)

ECOM062 · Projeto 2. Mesmo robô e mesma célula do Projeto 1 (esteira → palete), agora com:

- cinemática direta por Denavit–Hartenberg clássico, validada contra o MuJoCo;
- cinemática inversa numérica (DLS) com escolha de ramo e tratamento de pose inalcançável;
- jacobiana geométrica, singularidades, manipulabilidade (mapa de w e elipsoides);
- três cenários com as juntas **em modo de velocidade**, comandadas por resolved-rate em malha fechada.

O relatório (tabelas, figuras e discussão) é o [RELATORIO.md](RELATORIO.md), gerado por `rodar_tudo.py`. O diário de IA está em [IA.md](IA.md).

- **Simulador:** MuJoCo ≥ 3.1 (testado com a versão que aparece no topo do RELATORIO.md)
- **Robô:** `kuka_iiwa_14` do [MuJoCo Menagerie](https://github.com/google-deepmind/mujoco_menagerie) (BSD-3), com os atuadores trocados por servos de velocidade

## Instalar

```bash
python -m venv .venv
source .venv/bin/activate          # Windows: .venv\Scripts\activate
pip install -r requirements.txt
```

## Rodar

Sempre a partir da **raiz do repositório** (os scripts são módulos: `python -m pasta.script`).

**Tudo de uma vez, sem janelas** (gera `figuras/` e `RELATORIO.md`, alguns minutos):

```bash
python rodar_tudo.py
```

**Cada parte separada:**

| Parte | Comando | Saída em `figuras/` |
|---|---|---|
| A · FK × simulador | `python -m testes.test_fk_simulador` | `parteA_fk.md` |
| B · ida e volta da IK (N = 200) | `python -m testes.test_ik_ida_volta 200` | `parteB_ik.md` |
| B · as 8 soluções de uma pose | `python -m analise.ik_solucoes [--viewer]` | `parteB_solucoes.md`, `parteB_solucoes_ik.png` |
| C · jacobiana × diferenças finitas e × MuJoCo | `python -m testes.test_jacobiana` | `parteC_jacobiana.md` |
| C · singularidades | `python -m analise.singularidades [--viewer]` | `parteC_singularidades.md` |
| C · mapa de w e elipsoides | `python -m analise.mapa_w` | `parteC_mapa_w.png`, `parteC_elipsoides.png` |
| D · cenário 1 (reta) | `python -m cenarios.cenario1_reta [--viewer] [--mostrar]` | `cenario1_reta.png/.csv` |
| D · cenário 2 (pinv × DLS) | `python -m cenarios.cenario2_singularidade [--viewer] [--mostrar]` | `cenario2_*.png/.csv` |
| D · cenário 3 (espaço nulo) | `python -m cenarios.cenario3_paletizacao [--viewer] [--mostrar]` | `cenario3_*.png/.csv` |

- `--viewer` abre o MuJoCo e roda em tempo real (a esfera azul é o alvo x_d(t)).
- `--mostrar` abre a figura de comparação no fim.
- No macOS, troque `python` por `mjpython` quando usar `--viewer`.

## Organização

```
cinematica/   modelo.py (tabela DH, limites), lie.py (log de SO(3), erro de orientação),
              fk.py (fkine), ik.py (ikine), jacobiana.py, manipulabilidade.py
cenarios/     controle.py (resolved-rate, pinv/DLS, limites, espaço nulo), trajetorias.py,
              executar.py (laço com o simulador e registro), graficos.py, cenario1..3
simulacao/    cena.xml (célula), iiwa14_velocidade.xml (robô com servos de velocidade),
              assets/ (malhas do Menagerie), sim.py (interface com o MuJoCo)
testes/       FK × simulador, IK ida e volta, jacobiana × diferenças finitas
analise/      singularidades, mapa de w e elipsoides, soluções múltiplas da IK
figuras/      PNG + CSV + tabelas .md gerados
```

## Convenções

- FK: Denavit–Hartenberg clássico (A_i = Rot_z(q_i)·Trans_z(d_i)·Trans_x(a_i)·Rot_x(α_i)). Frame {0} = base, frame {7} = site `attachment_site` (flange).
- J: geométrica 6×7, linhas [v; ω], na base, ponto = flange, a partir dos frames DH (mesma convenção de `mj_jacSite`).
- Ângulos internamente em radianos; tabelas e gráficos em graus.
- Limites de posição e velocidade: catálogo KUKA LBR iiwa 14 R820 (`cinematica/modelo.py`).
