"""Teste dos módulos novos com dados sintéticos (não usa código original).

Executar: ``python3 teste_avaliacao_orcamento.py`` nesta pasta.
O caso Ross-Heidecke confere contra os valores que constam dos outputs
salvos no notebook original (lidos, não executados): galpão padrão
econômico, idade aparente 30/60 anos, reparos simples, CUB R$ 1.101,36,
área 2.575 m², BDI 18,35% -> reprodução R$ 3.356.408,37, krh 48,81%,
fração restante 60,95%, reedição R$ 2.045.730,90.
"""

from __future__ import annotations

import numpy as np
import pandas as pd

from curva_abc import curva_abc, extrair_pesos_planilha, plotar_curva_abc, resumo_abc
from curva_s_normal import curva_s_normal, distribuir_valor_curva_s
from inflacao_insumos_sinapi import comparar_bases_insumos, converter_preco_br
from ross_heidecke import (
    avaliar_metodo_evolutivo,
    coeficiente_ross_heidecke,
    tabela_idade_referencial,
    tabela_ross_heidecke,
)


def testar_ross_heidecke() -> None:
    resultado = avaliar_metodo_evolutivo(
        "galpao",  # sem acento/caixa de propósito
        "padrao economico",
        idade_aparente_anos=30,
        area_equivalente_m2=2575.0,
        custo_unitario_basico=1101.36,
        estado_conservacao="e",
        bdi=0.1835,
    )
    assert resultado.idade_referencial_anos == 60
    assert abs(resultado.custo_reproducao - 3_356_408.37) < 0.01
    assert abs(resultado.coeficiente_ross - 0.375) < 1e-12
    assert abs(resultado.coeficiente_ross_heidecke - 0.4881) < 5e-5
    assert abs(resultado.fracao_valor_restante - 0.6095) < 5e-5
    assert abs(resultado.custo_reedicao - 2_045_730.90) < 0.05
    # Segundo output salvo no notebook: 75% da idade, reparos simples -> 71,85%.
    assert abs(coeficiente_ross_heidecke(0.75, "Necessitando de reparos simples") - 0.7185) < 5e-5
    # Extremos e tabela vetorizada com colunas rotuladas por estado.
    assert coeficiente_ross_heidecke(0.0, "a") == 0.0
    assert coeficiente_ross_heidecke(1.0, "i") == 1.0
    tabela = tabela_ross_heidecke()
    assert tabela.shape == (50, 8) and list(tabela.columns) == list("abcdefgh")
    assert tabela.loc[1.0].eq(1.0).all()
    assert len(tabela_idade_referencial()) == 23
    try:
        coeficiente_ross_heidecke(1.2, "c")
    except ValueError:
        pass
    else:
        raise AssertionError("xp > 1 deveria ser erro sem limitar_idade")
    print(
        "Ross-Heidecke OK: reprodução R$ {:,.2f}, krh {:.2%}, "
        "restante {:.2%}, reedição R$ {:,.2f}".format(
            resultado.custo_reproducao,
            resultado.coeficiente_ross_heidecke,
            resultado.fracao_valor_restante,
            resultado.custo_reedicao,
        )
    )


def testar_inflacao_insumos() -> None:
    antiga = pd.DataFrame(
        {
            "CODIGO  ": [1, 2, 3, 4, "TOTAL DE INSUMOS : 4"],
            "DESCRICAO DO INSUMO": ["CIMENTO", "AREIA", "ACO", "TINTA", None],
            "UNIDADE": ["KG", "M3", "KG", "L", None],
            "  PRECO MEDIANO R$": ["1,00", "100,00", "10,00", "50,00", None],
        }
    )
    nova = pd.DataFrame(
        {
            "CODIGO": [1, 2, 3, 5, "TOTAL DE INSUMOS : 4"],
            "DESCRICAO DO INSUMO": ["CIMENTO", "AREIA LAVADA", "ACO", "CAL", None],
            "UNIDADE": ["KG", "M3", "KG", "KG", None],
            "PRECO MEDIANO R$": [1.50, 100.0, np.nan, 2.0, None],  # já numérico
        }
    )
    resultado = comparar_bases_insumos(antiga, nova, meses_entre=12)
    assert resultado.resumo["incluidos"] == 1  # código 5
    assert resultado.resumo["desativados"] == 1  # código 4
    assert resultado.resumo["linhas_descartadas_antiga"] == 1  # linha TOTAL
    assert resultado.resumo["comuns_sem_preco_valido"] == 1  # código 3 sem preço
    assert resultado.resumo["comuns_com_reajuste"] == 2
    assert resultado.resumo["comuns_descricao_alterada"] == 1  # AREIA -> AREIA LAVADA
    # Fatores 1,5 e 1,0: geométrica = sqrt(1,5)-1; mediana dos reajustes = 25%.
    assert abs(resultado.resumo["reajuste_medio_geometrico"] - (np.sqrt(1.5) - 1)) < 1e-12
    assert abs(resultado.resumo["reajuste_mediano"] - 0.25) < 1e-12
    assert abs(
        resultado.resumo["reajuste_medio_geometrico_anualizado"]
        - resultado.resumo["reajuste_medio_geometrico"]
    ) < 1e-12  # 12 meses: anualizado = período
    precos = converter_preco_br(pd.Series(["1.234,56", "0,50", "lixo"]))
    assert precos.iloc[0] == 1234.56 and precos.iloc[1] == 0.5 and np.isnan(precos.iloc[2])
    duplicada = pd.concat([antiga.iloc[:2], antiga.iloc[:1]], ignore_index=True)
    try:
        comparar_bases_insumos(duplicada, nova)
    except ValueError:
        pass
    else:
        raise AssertionError("código duplicado deveria ser erro")
    print(
        "Inflação de insumos OK: geométrica {:.2%}, mediana {:.2%}, "
        "incluídos/desativados {}/{}".format(
            resultado.resumo["reajuste_medio_geometrico"],
            resultado.resumo["reajuste_mediano"],
            resultado.resumo["incluidos"],
            resultado.resumo["desativados"],
        )
    )


def testar_curva_abc() -> None:
    # Fora de ordem de propósito: 50, 30, 10, 10 (soma 100).
    tabela = curva_abc([10, 50, 10, 30], ["c", "a", "d", "b"])
    assert list(tabela["rotulo"]) == ["a", "b", "c", "d"]
    # Critério valor 80/95: A fecha em 80% exatos; os dois itens de 10% são B.
    assert list(tabela["classe"]) == ["A", "A", "B", "B"]
    resumo = resumo_abc(tabela)
    assert abs(resumo["valor_acumulado_20pct_itens"] - 0.40) < 1e-12  # interpola 0->50%
    assert abs(resumo["fracao_itens_para_80pct_valor"] - 0.50) < 1e-12
    por_itens = curva_abc(np.arange(100, 0, -1), criterio="itens")
    assert (por_itens["classe"] == "A").sum() == 20
    assert (por_itens["classe"] == "B").sum() == 30
    planilha = pd.DataFrame(
        [["Curva ABC", None], ["Item", "Peso"], ["x", "50,0%"], ["y", "30%"], ["z", None]]
    )
    pesos = extrair_pesos_planilha(planilha)
    assert np.allclose(pesos, [0.625, 0.375])  # renormaliza 50/80 e 30/80
    fig, _ = plotar_curva_abc(tabela)
    fig.savefig("/tmp/curva_abc_teste.png", dpi=60)
    print(
        "Curva ABC OK: 20% dos itens = {:.0%} do valor; "
        "80% do valor em {:.0%} dos itens".format(
            resumo["valor_acumulado_20pct_itens"],
            resumo["fracao_itens_para_80pct_valor"],
        )
    )


def testar_curva_s() -> None:
    tabela = curva_s_normal(12)
    assert abs(tabela["fracao_periodo"].sum() - 1.0) < 1e-12
    assert abs(tabela["fracao_acumulada"].iloc[-1] - 1.0) < 1e-12
    assert tabela["fracao_acumulada"].is_monotonic_increasing
    # Sino centrado, pico no meio; assimetria leve e declarada: a cauda
    # esquerda cai no 1º período, então ele carrega mais que o último.
    fracoes = tabela["fracao_periodo"].to_numpy()
    assert fracoes[0] > fracoes[-1]
    assert np.allclose(fracoes, fracoes[::-1], atol=0.01)
    assert fracoes.argmax() in (5, 6)
    valores = distribuir_valor_curva_s(1_200_000.0, 12)
    assert abs(valores["valor_acumulado"].iloc[-1] - 1_200_000.0) < 1e-6
    assert curva_s_normal(1)["fracao_periodo"].iloc[0] == 1.0
    try:
        curva_s_normal(0)
    except ValueError:
        pass
    else:
        raise AssertionError("n=0 deveria ser erro")
    print(
        "Curva S normal OK: 12 períodos, pico {:.2%} no período {}, "
        "acumulado final {:.0%}".format(fracoes.max(), int(fracoes.argmax()) + 1, 1.0)
    )


if __name__ == "__main__":
    testar_ross_heidecke()
    testar_inflacao_insumos()
    testar_curva_abc()
    testar_curva_s()
    print("Todos os testes sintéticos passaram.")
