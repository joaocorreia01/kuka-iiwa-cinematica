"""Pequenas funções comuns aos testes e análises."""
from pathlib import Path

RAIZ = Path(__file__).resolve().parent
FIGURAS = RAIZ / "figuras"
FIGURAS.mkdir(exist_ok=True)


def tabela_md(cabecalho, linhas):
    """Tabela em Markdown (lista de listas de strings/números)."""
    fmt = lambda x: f"{x:.4g}" if isinstance(x, float) else str(x)
    out = ["| " + " | ".join(cabecalho) + " |", "|" + "---|" * len(cabecalho)]
    out += ["| " + " | ".join(fmt(c) for c in l) + " |" for l in linhas]
    return "\n".join(out) + "\n"


def salvar_md(nome, texto):
    caminho = FIGURAS / nome
    caminho.write_text(texto, encoding="utf-8")
    return caminho
