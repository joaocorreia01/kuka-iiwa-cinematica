# Relatório — cinemática e controle de velocidade do KUKA LBR iiwa 14

ECOM062 · Projeto 2 · gerado por `rodar_tudo.py` em {{DATA}} · MuJoCo {{VERSAO_MUJOCO}}

Robô e célula do Projeto 1: KUKA LBR iiwa 14 R820 (7 juntas de revolução, 14 kg, 820 mm até o centro do punho) entre uma esteira e um palete. Todas as tabelas e gráficos abaixo foram gerados pelos scripts do repositório; os dados dos cenários são os **medidos no simulador**.

## 1. Modelo e convenções

- **Cinemática direta:** Denavit–Hartenberg **clássico** (Spong; Siciliano et al., cap. 2): A_i = Rot_z(θ_i)·Trans_z(d_i)·Trans_x(a_i)·Rot_x(α_i), com θ_i = q_i, e T(q) = A_1···A_7.
- **Referenciais:** {0} = base do robô; {7} = site `attachment_site` (face da flange). Com a tabela abaixo, o frame {7} coincide em posição **e** orientação com o site do MuJoCo, sem transformação extra de ferramenta.
- **Tabela DH**, obtida do `iiwa14.xml` (em q = 0 o braço fica esticado para cima):

| i | a_i (m) | α_i | d_i (m) | θ_i | eixo da junta em q = 0 |
|---|---|---|---|---|---|
| 1 | 0 | −90° | 0,360 | q1 | z (base) |
| 2 | 0 | +90° | 0 | q2 | +y (ombro) |
| 3 | 0 | +90° | 0,420 | q3 | z |
| 4 | 0 | −90° | 0 | q4 | −y (cotovelo) |
| 5 | 0 | −90° | 0,400 | q5 | z |
| 6 | 0 | +90° | 0 | q6 | +y (punho) |
| 7 | 0 | 0 | 0,126 | q7 | z (flange) |

Nenhuma junta precisa de offset em θ nem de sinal trocado em relação ao MuJoCo. Todos os a_i são zero: os eixos consecutivos se cruzam, o que dá a estrutura S-R-S — ombro esférico (J1–J3 se cruzam em z = 0,36 m), cotovelo J4, punho esférico (J5–J7 se cruzam em z = 1,18 m). d7 = 0,081 + 0,045 m (centro do punho até a face da flange).

- **Jacobiana:** geométrica, 6×7, linhas [v; ω], escrita na base, ponto de referência = flange. Calculada dos frames DH: para cada junta de revolução, J_v,i = z_{i−1} × (p_e − o_{i−1}) e J_ω,i = z_{i−1} (Siciliano, eq. 3.30). É a convenção do `mj_jacSite`.
- **Erro de pose:** e = [p_d − p ; log(R_d Rᵀ)] (m e rad).
- **Limites (catálogo KUKA):** posição ±170° (J1, J3, J5), ±120° (J2, J4, J6), ±175° (J7); velocidade 85, 85, 100, 75, 130, 135, 135 °/s.

## 2. Parte A — cinemática direta validada no simulador

{{PARTE_A}}
Os erros ficam no nível do arredondamento numérico porque a tabela DH reproduz exatamente a geometria do arquivo que o MuJoCo carrega.

## 3. Parte B — cinemática inversa

**Método:** numérico, DLS iterativo (Δq = Jᵀ(JJᵀ + λ²I)⁻¹e, λ só cresce perto de singularidade), com projeção nos limites de junta a cada passo e várias sementes se não convergir.

**Redundância e escolha da solução:** com 7 juntas e 6 coordenadas, cada pose tem infinitas soluções (o cotovelo gira em torno da reta ombro–punho) e até 8 ramos discretos, dados pelos sinais de q2, q4 e q6 (o "Status" da KUKA). O código escolhe: (1) o ramo pedido; (2) dentro dele, a solução mais próxima de uma configuração de referência, puxando q para ela no **espaço nulo exato** de J (não altera a pose em 1ª ordem).

**Pose inalcançável e limite de junta:** antes de iterar, o código calcula a distância d entre o ombro e o centro do punho, que só depende de q4 (d² = a² + b² + 2ab·cos q4, com a = 0,42 m, b = 0,40 m). Se d > 0,82 m, lança `IKErro("inalcançável")`; se d < 0,41 m, `IKErro("limite de junta")` (exigiria |q4| > 120°). Se não convergir, lança `IKErro("não convergiu")` com o melhor erro obtido. Nunca devolve um q inválido em silêncio.

{{PARTE_B}}
{{PARTE_B_SOLUCOES}}
Figura: `figuras/parteB_solucoes_ik.png`.

## 4. Parte C — cinemática diferencial

{{PARTE_C_J}}
{{PARTE_C_SING}}
**Interpretação:** na fronteira (q4 = 0) o braço está todo esticado: a ferramenta pode se mover em qualquer direção tangente à "casca" do alcance, mas não consegue se afastar do ombro (a direção radial "some"). Nas internas, dois pares de eixos ficam alinhados (J1 com J3 e J5 com J7, ou um alinhamento mais um giro de 90°): a redundância (7ª junta) compensa um alinhamento, mas não dois.

{{PARTE_C_W}}
Figuras: `figuras/parteC_mapa_w.png` (as duas singularidades aparecem como vales de w = 0 nas retas q4 = 0 e q2 = 0) e `figuras/parteC_elipsoides.png` (o elipsoide achata na direção radial à medida que o cotovelo estica).

## 5. Parte D — controle de velocidade

**Lei de controle (resolved-rate em malha fechada):** q̇ = J†(q)(ẋ_d + K e), K = diag(4, 4, 4, 4, 4, 4) s⁻¹. A pose x usada na realimentação é a **medida no simulador**. J† = pseudo-inversa, ou DLS com λ² = λ_max²(1 − (σ_min/ε)²) quando σ_min < ε (ε = λ_max = 0,04), e λ = 0 longe da singularidade.

**Juntas em modo de velocidade:** os atuadores do iiwa no Menagerie são servos de posição; em `simulacao/iiwa14_velocidade.xml` foram trocados por servos de velocidade (τ = kv(q̇_cmd − q̇), com `ctrlrange` = limite de velocidade do catálogo e `forcerange` = torque máximo). A gravidade é compensada com `qfrc_applied = qfrc_bias`, como faz o controlador da KUKA. Essa compensação cobre gravidade e Coriolis, mas não os termos de inércia M(q)·q̈: quando as outras juntas aceleram, sobra em cada junta um torque de acoplamento que o servo corrige com erro de velocidade ≈ torque/kv. Comparando q̇ comandado × medido no cenário 1, a J3 (velocidade muito baixa) mostrava esse erro em patamar durante as rampas; com kv da J3 dobrado (150 → 300) o erro caiu pela metade (~0,13 → ~0,07 °/s), confirmando a causa (`figuras/verificacao_servo_kv150.png` × `verificacao_servo_kv300.png`).

**Limites:** (1) posição: se a junta está a menos de 2° do limite e o comando a empurra para fora, o comando dessa junta vira zero; (2) velocidade: se algum |q̇_i| passa do limite, o vetor q̇ inteiro é dividido pelo mesmo fator (a ferramenta mantém a direção e fica mais lenta; o termo K e recupera o atraso). O atuador ainda satura no `ctrlrange` como última proteção. Isso limita o **comando**; o cenário 2 mostra que não garante o limite na velocidade **medida**.

{{CENARIOS}}

**Cenário 1 — reta a velocidade controlada** (`cenario1_reta.png`). Passe de 0,50 m em y na frente do robô, a 0,10 m/s com rampas de 0,2 m/s², ferramenta para baixo. σ_min fica praticamente constante ao longo da reta, longe de zero: J† é bem condicionada, as velocidades de junta ficam muito abaixo dos limites e o erro de posição fica abaixo de 1 mm. O pequeno erro nas rampas vem da resposta do servo e do acoplamento inercial entre as juntas (ver acima) e é corrigido pelo termo K e.

**Cenário 2 — passagem pela singularidade de fronteira** (`cenario2_pinv.png`, `cenario2_dls.png`, `cenario2_comparacao.png`, `verificacao_servo_cenario2_pinv.png`). O braço se estende à frente e o alvo passa 1 cm além do alcance. Com a **pseudo-inversa**, o cotovelo estica até q4 = 0 em t ≈ 2,5 s e fica preso em cima da singularidade por cerca de 0,7 s: q4 troca de sinal quase a cada passo de simulação (oscila em ±0,15°), porque perto de σ_min = 0 o termo 1/σ_min inverte o comando a cada instante, e todas as juntas vibram nessa janela. O q̇ calculado pela pseudo-inversa chega a 10⁶ °/s; depois do escalonamento, **nenhuma junta é comandada acima do limite** (J4, a junta que define o escalonamento, fica exatamente em 75 °/s). Mesmo assim, os valores **medidos** chegam a 171 °/s na J4 (228% do limite) e 414 °/s na J6 (306%), embora a J6 tenha sido comandada a no máximo 56 °/s: as inversões bruscas de sentido geram trancos inerciais que os servos, com torque limitado, não conseguem segurar. Ou seja, **saturar o comando não basta para respeitar o limite de velocidade quando a pseudo-inversa vibra na singularidade.** Com **DLS**, o cotovelo para em q4 ≈ −0,4° sem cruzar zero, as velocidades medidas ficam no limite (pior caso: J4 a 102%) e o movimento é suave; o preço é rastrear pior perto da singularidade, porque o termo λ² "desobedece" à direção radial. É o compromisso clássico entre exatidão e velocidades fisicamente possíveis.

**Cenário 3 — transferência esteira → palete usando a redundância** (`cenario3_sem_nulo.png`, `cenario3_com_nulo.png`, `cenario3_comparacao.png`). Arco em torno da base, 6 s, ferramenta para baixo girando junto com a base, começando com o cotovelo torcido (J6 perto do limite). O termo (I − J†J)k₀∇H, com H = −½Σ(q_i/q_max,i)², usa só a direção que não mexe a ferramenta: no simulador vê-se o cotovelo girar sozinho enquanto a ferramenta segue o arco. O erro de rastreamento fica igual e as juntas terminam bem mais longe dos limites. **O que revelou sobre o robô:** a primeira tentativa foi usar o espaço nulo para maximizar w, mas, na pose de partida, percorrendo todo o giro possível do cotovelo, w do iiwa varia só ~3% (0,088 a 0,090): w é dominado por q4 (a distância ombro–punho), que a redundância não muda. Por isso o objetivo secundário útil aqui é afastar as juntas dos limites, não aumentar w — inclusive w termina um pouco menor com o espaço nulo. Esse cenário exige controle de velocidade porque a otimização no espaço nulo só existe no nível de q̇: em posição, a IK devolveria uma solução, mas não "como chegar a ela" mantendo a ferramenta no caminho.

## 6. Limitações e o que faria diferente

- A IK numérica, quando o ramo é imposto, às vezes não acha a solução que existe (ver taxa da variante "mesmo ramo"). Uma IK analítica S-R-S, parametrizada pelo ângulo do cotovelo, resolveria isso de forma exata.
- O tratamento de limite de posição para a junta bruscamente; um ganho que reduz q̇ continuamente perto do limite deixaria o movimento mais suave.
- O limite de velocidade é imposto só no comando. Para garantir o limite na junta real perto de singularidades, seria preciso evitar a vibração na origem (DLS, ou desacelerar a tarefa quando σ_min cai), e não apenas saturar q̇.
- λ_max e ε do DLS foram escolhidos por tentativa; seria melhor escolhê-los a partir do erro máximo tolerado perto da singularidade.