"""Volumes de terraplenagem sobre TIN e grade (de ``TERRAPLENAGEM/``).

Origem técnica declarada: o notebook original só visualizava o MDT (nuvem de
pontos, triangulação com máscara de arestas longas, superfície 3D e curvas de
nível) e não calculava volume algum — apesar do nome, nem grade ele usava.
Aqui implementa-se o cálculo padrão que faltava, pelo método dos prismas
triangulares: sobre cada triângulo do TIN a superfície é linear, logo o
volume assinado entre ela e um plano de referência é exatamente
``área_xy * média das alturas nos vértices``. Quando as alturas têm sinais
mistos, o triângulo é recortado pela linha de cota zero (interpolação
linear) para separar corte de aterro sem aproximação.

Convenções: ``h = z_terreno - z_referência``; ``h > 0`` é material acima do
plano, ou seja, **corte** (escavação); ``h < 0`` é **aterro** (preenchimento).
Volumes de corte e aterro são devolvidos como magnitudes positivas e
``saldo = corte - aterro`` (positivo = sobra de material escavado, sem
considerar empolamento/compactação, que são fatores do projeto).

A triangulação em si não é reimplementada: recebe-se ``triangulos`` (índices
``(K, 3)``), que pode vir de ``matplotlib.tri``/``scipy.spatial.Delaunay``.
"""
from __future__ import annotations

from typing import Dict, List, Tuple

import numpy as np

PontoH = Tuple[float, float, float]  # (x, y, h)


def areas_triangulos_xy(pontos_xy: np.ndarray,
                        triangulos: np.ndarray) -> np.ndarray:
    """Áreas projetadas (positivas) dos triângulos, vetorizado."""
    pontos = np.asarray(pontos_xy, dtype=float)
    tri = np.asarray(triangulos, dtype=int)
    a, b, c = pontos[tri[:, 0]], pontos[tri[:, 1]], pontos[tri[:, 2]]
    cruz = (b[:, 0] - a[:, 0]) * (c[:, 1] - a[:, 1]) \
        - (b[:, 1] - a[:, 1]) * (c[:, 0] - a[:, 0])
    return np.abs(cruz) / 2.0


def mascara_arestas_longas(pontos_xy: np.ndarray, triangulos: np.ndarray,
                           comprimento_maximo: float) -> np.ndarray:
    """``True`` nos triângulos com alguma aresta maior que o limite.

    É a máscara do notebook (lá com limite de 25 m e laço em Python); aqui
    vetorizada, no mesmo formato esperado por ``Triangulation.set_mask``.
    Serve para descartar triângulos espúrios fora da área levantada — mas
    não substitui um contorno (boundary) do levantamento.
    """
    if comprimento_maximo <= 0:
        raise ValueError("comprimento_maximo deve ser positivo")
    pontos = np.asarray(pontos_xy, dtype=float)
    tri = np.asarray(triangulos, dtype=int)
    vertices = pontos[tri]  # (K, 3, 2)
    arestas = np.stack([vertices[:, 1] - vertices[:, 0],
                        vertices[:, 2] - vertices[:, 1],
                        vertices[:, 0] - vertices[:, 2]], axis=1)
    comprimentos = np.linalg.norm(arestas, axis=2)
    return np.any(comprimentos > comprimento_maximo, axis=1)


def volume_prisma_triangular(area_xy: float, h1: float, h2: float,
                             h3: float) -> float:
    """Volume assinado do prisma triangular: ``área * (h1+h2+h3)/3``."""
    return area_xy * (h1 + h2 + h3) / 3.0


def _recortar(poligono: List[PontoH], manter_positivo: bool) -> List[PontoH]:
    """Recorta o polígono pelo semiplano h>=0 (ou h<=0), interpolando h=0."""
    saida: List[PontoH] = []
    if not poligono:
        return saida

    def dentro(p: PontoH) -> bool:
        return p[2] >= 0.0 if manter_positivo else p[2] <= 0.0

    anterior = poligono[-1]
    for atual in poligono:
        if dentro(atual) != dentro(anterior):
            t = anterior[2] / (anterior[2] - atual[2])
            saida.append((anterior[0] + t * (atual[0] - anterior[0]),
                          anterior[1] + t * (atual[1] - anterior[1]), 0.0))
        if dentro(atual):
            saida.append(atual)
        anterior = atual
    return saida


def _volume_poligono(poligono: List[PontoH]) -> float:
    """Magnitude do volume sob um polígono plano em h (leque de triângulos)."""
    if len(poligono) < 3:
        return 0.0
    total = 0.0
    x0, y0, h0 = poligono[0]
    for (x1, y1, h1), (x2, y2, h2) in zip(poligono[1:-1], poligono[2:]):
        area_assinada = ((x1 - x0) * (y2 - y0) - (x2 - x0) * (y1 - y0)) / 2.0
        total += area_assinada * (h0 + h1 + h2) / 3.0
    return abs(total)


def volumes_tin_alturas(pontos_xy: np.ndarray, triangulos: np.ndarray,
                        alturas: np.ndarray) -> Dict[str, float]:
    """Corte/aterro/saldo exatos para alturas ``h`` nos vértices do TIN.

    Triângulos de sinal único são somados vetorizados; os mistos (que cruzam
    a cota zero) são recortados um a um — em geral são poucos.
    """
    pontos = np.asarray(pontos_xy, dtype=float)
    tri = np.asarray(triangulos, dtype=int)
    h = np.asarray(alturas, dtype=float)
    if pontos.ndim != 2 or pontos.shape[1] != 2 or h.shape != (pontos.shape[0],):
        raise ValueError("pontos_xy (N,2) e alturas (N,) são exigidos")
    if tri.ndim != 2 or tri.shape[1] != 3:
        raise ValueError("triangulos deve ter forma (K, 3)")
    areas = areas_triangulos_xy(pontos, tri)
    h_tri = h[tri]  # (K, 3)
    volumes = areas * h_tri.mean(axis=1)
    so_corte = np.all(h_tri >= 0, axis=1)
    so_aterro = np.all(h_tri <= 0, axis=1)
    corte = float(volumes[so_corte].sum())
    aterro = float(-volumes[so_aterro].sum())
    for k in np.flatnonzero(~(so_corte | so_aterro)):
        poligono = [(float(pontos[i, 0]), float(pontos[i, 1]), float(h[i]))
                    for i in tri[k]]
        corte += _volume_poligono(_recortar(poligono, True))
        aterro += _volume_poligono(_recortar(poligono, False))
    return {"corte": corte, "aterro": aterro, "saldo": corte - aterro}


def volumes_tin_plano(pontos_xyz: np.ndarray, triangulos: np.ndarray,
                      cota_referencia: float) -> Dict[str, float]:
    """Corte/aterro do terreno (TIN) em relação a um plano horizontal."""
    pontos = np.asarray(pontos_xyz, dtype=float)
    if pontos.ndim != 2 or pontos.shape[1] != 3:
        raise ValueError("pontos_xyz deve ter forma (N, 3)")
    return volumes_tin_alturas(pontos[:, :2], triangulos,
                               pontos[:, 2] - cota_referencia)


def volumes_entre_superficies(pontos_xy: np.ndarray, triangulos: np.ndarray,
                              z_terreno: np.ndarray,
                              z_projeto: np.ndarray) -> Dict[str, float]:
    """Corte/aterro entre duas superfícies sobre o mesmo TIN.

    ``h = z_terreno - z_projeto`` nos vértices (interpolação linear dentro
    de cada triângulo, como no método dos prismas).
    """
    return volumes_tin_alturas(pontos_xy, triangulos,
                               np.asarray(z_terreno, dtype=float)
                               - np.asarray(z_projeto, dtype=float))


def volumes_grade(cotas: np.ndarray, dx: float, dy: float,
                  cota_referencia: float) -> Dict[str, float]:
    """Corte/aterro de uma grade regular de cotas em relação a um plano.

    ``cotas`` tem forma ``(linhas, colunas)`` com espaçamentos ``dx`` (colunas)
    e ``dy`` (linhas). Cada célula é dividida em dois triângulos pela diagonal
    principal e somada pelo método dos prismas — declarar a diagonal importa
    quando a célula cruza a cota zero; para células de sinal único o resultado
    independe dela. É o método da grade que o nome do notebook sugeria.
    """
    z = np.asarray(cotas, dtype=float)
    if z.ndim != 2 or min(z.shape) < 2 or dx <= 0 or dy <= 0:
        raise ValueError("cotas (m,n) com m,n>=2 e dx,dy > 0 são exigidos")
    linhas, colunas = z.shape
    xs, ys = np.meshgrid(np.arange(colunas) * dx, np.arange(linhas) * dy)
    pontos = np.column_stack([xs.ravel(), ys.ravel()])
    base = np.arange((linhas - 1) * (colunas - 1)).reshape(linhas - 1, colunas - 1)
    # índice do canto superior esquerdo de cada célula na grade achatada
    canto = (base // (colunas - 1)) * colunas + base % (colunas - 1)
    a = canto.ravel()
    b, c, d = a + 1, a + colunas, a + colunas + 1
    triangulos = np.vstack([np.column_stack([a, b, d]),
                            np.column_stack([a, d, c])])
    return volumes_tin_alturas(pontos, triangulos, z.ravel() - cota_referencia)
