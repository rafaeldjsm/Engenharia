"""Número de Reynolds e regime de escoamento (de ``Mec_Flu/regime_escoamento.ipynb``).

Origem técnica declarada: definição padrão ``Re = rho*V*D/mu = V*D/nu`` e a
classificação por faixas usada no notebook (laminar até 2000, transição até
4000, turbulento acima). Atenção: parte da literatura usa 2300 como limite
laminar em tubos; por isso os limiares são parâmetros, com os valores do
notebook como padrão.

O notebook lia os dados de uma planilha externa via Colab/gspread com
biblioteca de autenticação antiga e escrevia o resultado de volta. Aqui ficam
só as funções puras de cálculo e o parsing de números em formato brasileiro,
sem rede, sem credenciais e sem o identificador da planilha.
"""
from __future__ import annotations

import re
from typing import Dict, Union

import numpy as np

ArrayLike = Union[float, np.ndarray]


def parse_numero_br(texto: str) -> float:
    """Converte número em formato brasileiro (``1.994,02``) para ``float``.

    Regras declaradas: havendo vírgula, ela é o separador decimal e os
    pontos são separadores de milhar. Sem vírgula, um único ponto é decimal
    (``0.001003``); vários pontos são milhares (``1.234.567``). Aceita sinal
    e notação científica com vírgula (``1,5e-3``). Texto vazio ou inválido
    levanta ``ValueError`` — o notebook quebrava sem mensagem nesses casos.
    """
    s = str(texto).strip().replace(" ", "").replace("\u00a0", "")
    if not s:
        raise ValueError("texto vazio não é número")
    if "," in s:
        s = s.replace(".", "").replace(",", ".")
    elif s.count(".") > 1:
        s = s.replace(".", "")
    if not re.fullmatch(r"[+-]?(\d+\.?\d*|\.\d+)([eE][+-]?\d+)?", s):
        raise ValueError(f"número inválido: {texto!r}")
    return float(s)


def _positivos(**valores: ArrayLike) -> None:
    for nome, valor in valores.items():
        if np.any(np.asarray(valor, dtype=float) <= 0):
            raise ValueError(f"{nome} deve ser positivo")


def reynolds(massa_especifica: ArrayLike, velocidade: ArrayLike,
             diametro: ArrayLike, viscosidade_dinamica: ArrayLike) -> np.ndarray:
    """``Re = rho*V*D/mu`` (SI: kg/m3, m/s, m, Pa.s). Vetorizável."""
    _positivos(massa_especifica=massa_especifica, velocidade=velocidade,
               diametro=diametro, viscosidade_dinamica=viscosidade_dinamica)
    return (np.asarray(massa_especifica, dtype=float)
            * np.asarray(velocidade, dtype=float)
            * np.asarray(diametro, dtype=float)
            / np.asarray(viscosidade_dinamica, dtype=float))


def reynolds_cinematica(velocidade: ArrayLike, diametro: ArrayLike,
                        viscosidade_cinematica: ArrayLike) -> np.ndarray:
    """``Re = V*D/nu`` com ``nu`` em m2/s. Vetorizável."""
    _positivos(velocidade=velocidade, diametro=diametro,
               viscosidade_cinematica=viscosidade_cinematica)
    return (np.asarray(velocidade, dtype=float)
            * np.asarray(diametro, dtype=float)
            / np.asarray(viscosidade_cinematica, dtype=float))


def velocidade_media(vazao: ArrayLike, diametro: ArrayLike) -> np.ndarray:
    """Velocidade média em tubo circular: ``V = 4Q/(pi D^2)``."""
    _positivos(vazao=vazao, diametro=diametro)
    return 4.0 * np.asarray(vazao, dtype=float) / (
        np.pi * np.asarray(diametro, dtype=float) ** 2)


def classificar(re: float, limite_laminar: float = 2000.0,
                limite_transicao: float = 4000.0) -> str:
    """Regime pelo Re, com os limiares do notebook como padrão.

    ``Re <= limite_laminar``: laminar; até ``limite_transicao``: transição;
    acima: turbulento.
    """
    if not 0 < limite_laminar < limite_transicao:
        raise ValueError("exige-se 0 < limite_laminar < limite_transicao")
    if re <= 0:
        raise ValueError("Re deve ser positivo")
    if re <= limite_laminar:
        return "Regime Laminar"
    if re <= limite_transicao:
        return "Regime de Transição"
    return "Regime Turbulento"


def analisar(massa_especifica: float, velocidade: float, diametro: float,
             viscosidade_dinamica: float, **limiares: float) -> Dict[str, object]:
    """Atalho: devolve ``{"reynolds": ..., "regime": ...}`` para um caso."""
    re = float(reynolds(massa_especifica, velocidade, diametro,
                        viscosidade_dinamica))
    return {"reynolds": re, "regime": classificar(re, **limiares)}
