"""Tratriz e trajetórias de veículo articulado (de ``Geometria_Estradas/``).

Origem técnica declarada: a tratriz clássica (curva do ponto arrastado por
uma barra de comprimento constante) e o modelo cinemático usual de
varredura veicular (swept path): o centro do eixo dianteiro segue a
trajetória-guia e o centro do eixo traseiro é arrastado mantendo a distância
entre eixos, projetando-se sobre a reta que o liga ao eixo dianteiro. Os
cantos da carroceria são obtidos por translação/rotação rígida no referencial
do veículo; o pino-rei fica a uma distância declarada à frente do eixo
traseiro do cavalo, e o semirreboque repete o mesmo arrasto a partir do pino.

Sem ``turtle``: tudo é função pura sobre arrays ``(x, y)`` em metros, o que
permite testar numericamente e gerar o script de AutoCAD como texto.

Correções/ressalvas em relação aos originais (por leitura):
1. Diferenças de rumo usam normalização para (-pi, pi]; os originais
   comparavam ângulos absolutos em [0, 360), o que falha ao cruzar 0/360
   (ex.: de 350 para 10 graus a diferença é 20, não 340).
2. Nos originais o ponto-guia é o centro do eixo dianteiro e os pontos
   laterais dianteiros são cantos a ``balanco_dianteiro`` à frente dele
   (rotulados como rodas); aqui os nomes dizem isso explicitamente.
3. O raio mínimo ``L/sin(estercamento)`` é o raio do centro do eixo
   dianteiro; o do eixo traseiro é ``L/tan(estercamento)``. Ambos expostos.
4. Nada executa na importação (os scripts originais desenhavam e escreviam
   arquivo ao serem importados) e não há ``eval`` de coordenadas.
"""
from __future__ import annotations

import math
from typing import Dict, Mapping

import numpy as np


def tratriz_y(x: np.ndarray, comprimento_barra: float) -> np.ndarray:
    """Tratriz analítica: ``y(x)`` para ``0 < x <= a`` (a = barra).

    ``y = a*ln((a + sqrt(a^2 - x^2))/x) - sqrt(a^2 - x^2)``, com ``y(a)=0``
    e assíntota ``x -> 0``. É a curva do ponto arrastado quando o guia sobe
    pelo eixo ``y`` a partir da origem e o ponto parte de ``(a, 0)``.
    """
    if comprimento_barra <= 0:
        raise ValueError("comprimento_barra deve ser positivo")
    x = np.asarray(x, dtype=float)
    if np.any((x <= 0) | (x > comprimento_barra)):
        raise ValueError("x deve estar em (0, comprimento_barra]")
    g = np.sqrt(comprimento_barra**2 - x**2)
    return comprimento_barra * np.log((comprimento_barra + g) / x) - g


def diferenca_angular(angulo_final: float, angulo_inicial: float) -> float:
    """Menor diferença assinada ``final - inicial`` em (-pi, pi] radianos."""
    return (angulo_final - angulo_inicial + math.pi) % (2.0 * math.pi) - math.pi


def passo_seguidor(lider: np.ndarray, seguidor: np.ndarray,
                   distancia: float) -> np.ndarray:
    """Nova posição do seguidor arrastado pelo líder (projeção exata).

    Coloca o seguidor sobre a reta líder-seguidor, a ``distancia`` do líder,
    do lado em que ele já estava. É o passo elementar da tratriz discreta:
    com passos pequenos do líder, aproxima a tratriz contínua.
    """
    if distancia <= 0:
        raise ValueError("distancia deve ser positiva")
    lider = np.asarray(lider, dtype=float)
    vetor = np.asarray(seguidor, dtype=float) - lider
    norma = float(np.linalg.norm(vetor))
    if norma == 0.0:
        raise ValueError("líder e seguidor coincidentes: direção indefinida")
    return lider + distancia * vetor / norma


def simular_seguidor(trajetoria_lider: np.ndarray, seguidor_inicial: np.ndarray,
                     distancia: float) -> np.ndarray:
    """Arrasto ao longo de uma poligonal do líder; devolve (M, 2).

    A primeira linha é ``seguidor_inicial``; cada passo seguinte aplica
    :func:`passo_seguidor`. O laço é necessariamente sequencial (cada posição
    depende da anterior); recomenda-se discretizar o líder em passos bem
    menores que ``distancia``.
    """
    lider = np.asarray(trajetoria_lider, dtype=float)
    if lider.ndim != 2 or lider.shape[1] != 2 or lider.shape[0] < 1:
        raise ValueError("trajetoria_lider deve ter forma (M, 2)")
    saida = np.empty_like(lider)
    saida[0] = np.asarray(seguidor_inicial, dtype=float)
    for i in range(1, lider.shape[0]):
        saida[i] = passo_seguidor(lider[i], saida[i - 1], distancia)
    return saida


def _referencial(rumo_rad: float) -> tuple[np.ndarray, np.ndarray]:
    """Vetores unitários longitudinal (frente) e lateral esquerdo."""
    frente = np.array([math.cos(rumo_rad), math.sin(rumo_rad)])
    esquerda = np.array([-math.sin(rumo_rad), math.cos(rumo_rad)])
    return frente, esquerda


def cantos_veiculo(centro_eixo_dianteiro: np.ndarray, rumo_rad: float,
                   distancia_eixos: float, largura: float,
                   balanco_dianteiro: float, balanco_traseiro: float,
                   largura_traseira: float | None = None) -> Dict[str, np.ndarray]:
    """Pontos notáveis de um veículo rígido num instante.

    ``balanco_dianteiro`` é a distância do eixo dianteiro à frente da
    carroceria e ``balanco_traseiro`` a do eixo traseiro à traseira.
    Devolve centro do eixo traseiro e os quatro cantos (dianteiro/traseiro,
    esquerdo/direito, com esquerdo positivo no referencial do rumo).
    """
    if min(distancia_eixos, largura, balanco_dianteiro, balanco_traseiro) < 0 \
            or distancia_eixos == 0 or largura == 0:
        raise ValueError("distancia_eixos e largura positivos; balanços >= 0")
    largura_traseira = largura if largura_traseira is None else largura_traseira
    frente, esquerda = _referencial(rumo_rad)
    dianteiro = np.asarray(centro_eixo_dianteiro, dtype=float)
    traseiro = dianteiro - distancia_eixos * frente
    frente_carroceria = dianteiro + balanco_dianteiro * frente
    traseira_carroceria = traseiro - balanco_traseiro * frente
    return {
        "eixo_dianteiro": dianteiro,
        "eixo_traseiro": traseiro,
        "canto_dianteiro_esquerdo": frente_carroceria + largura / 2 * esquerda,
        "canto_dianteiro_direito": frente_carroceria - largura / 2 * esquerda,
        "canto_traseiro_esquerdo": traseira_carroceria + largura_traseira / 2 * esquerda,
        "canto_traseiro_direito": traseira_carroceria - largura_traseira / 2 * esquerda,
    }


def trajetorias_cantos(trajetoria_eixo_dianteiro: np.ndarray,
                       trajetoria_eixo_traseiro: np.ndarray, largura: float,
                       balanco_dianteiro: float, balanco_traseiro: float,
                       largura_traseira: float | None = None) -> Dict[str, np.ndarray]:
    """Cantos ao longo do tempo, vetorizado sobre os instantes.

    O rumo em cada instante é o da reta eixo traseiro -> eixo dianteiro
    (o veículo é rígido; é esse o rumo que os originais impunham aos cantos).
    """
    dianteiro = np.asarray(trajetoria_eixo_dianteiro, dtype=float)
    traseiro = np.asarray(trajetoria_eixo_traseiro, dtype=float)
    if dianteiro.shape != traseiro.shape or dianteiro.ndim != 2 \
            or dianteiro.shape[1] != 2:
        raise ValueError("trajetórias devem ter a mesma forma (M, 2)")
    eixo = dianteiro - traseiro
    norma = np.linalg.norm(eixo, axis=1, keepdims=True)
    if np.any(norma == 0):
        raise ValueError("eixos coincidentes em algum instante")
    frente = eixo / norma
    esquerda = np.column_stack([-frente[:, 1], frente[:, 0]])
    largura_traseira = largura if largura_traseira is None else largura_traseira
    frente_carroceria = dianteiro + balanco_dianteiro * frente
    traseira_carroceria = traseiro - balanco_traseiro * frente
    return {
        "eixo_dianteiro": dianteiro,
        "eixo_traseiro": traseiro,
        "canto_dianteiro_esquerdo": frente_carroceria + largura / 2 * esquerda,
        "canto_dianteiro_direito": frente_carroceria - largura / 2 * esquerda,
        "canto_traseiro_esquerdo": traseira_carroceria + largura_traseira / 2 * esquerda,
        "canto_traseiro_direito": traseira_carroceria - largura_traseira / 2 * esquerda,
    }


def ponto_pino_rei(centro_eixo_traseiro: np.ndarray, rumo_rad: float,
                   afastamento_a_frente: float) -> np.ndarray:
    """Pino-rei a ``afastamento_a_frente`` do eixo traseiro (positivo = frente)."""
    frente, _ = _referencial(rumo_rad)
    return np.asarray(centro_eixo_traseiro, dtype=float) \
        + afastamento_a_frente * frente


def trajetoria_pino_rei(trajetoria_eixo_dianteiro: np.ndarray,
                        trajetoria_eixo_traseiro: np.ndarray,
                        afastamento_a_frente: float) -> np.ndarray:
    """Pino-rei ao longo do tempo (vetorizado), rumo pelo eixo do cavalo."""
    dianteiro = np.asarray(trajetoria_eixo_dianteiro, dtype=float)
    traseiro = np.asarray(trajetoria_eixo_traseiro, dtype=float)
    eixo = dianteiro - traseiro
    norma = np.linalg.norm(eixo, axis=1, keepdims=True)
    if np.any(norma == 0):
        raise ValueError("eixos coincidentes em algum instante")
    return traseiro + afastamento_a_frente * eixo / norma


def raio_minimo_eixo_dianteiro(distancia_eixos: float,
                               estercamento_max_rad: float) -> float:
    """Raio de giro do centro do eixo dianteiro: ``L/sin(estercamento)``."""
    if distancia_eixos <= 0 or not 0 < estercamento_max_rad < math.pi / 2:
        raise ValueError("exige-se L > 0 e estercamento em (0, pi/2)")
    return distancia_eixos / math.sin(estercamento_max_rad)


def raio_minimo_eixo_traseiro(distancia_eixos: float,
                              estercamento_max_rad: float) -> float:
    """Raio de giro do centro do eixo traseiro: ``L/tan(estercamento)``."""
    if distancia_eixos <= 0 or not 0 < estercamento_max_rad < math.pi / 2:
        raise ValueError("exige-se L > 0 e estercamento em (0, pi/2)")
    return distancia_eixos / math.tan(estercamento_max_rad)


def raio_traseiro_em_curva(raio_dianteiro: float, distancia_eixos: float) -> float:
    """Raio estacionário do eixo traseiro: ``sqrt(R^2 - L^2)`` (off-tracking)."""
    if raio_dianteiro <= distancia_eixos:
        raise ValueError("raio_dianteiro deve superar distancia_eixos")
    return math.sqrt(raio_dianteiro**2 - distancia_eixos**2)


def angulo_articulacao(rumo_trator_rad: float, rumo_reboque_rad: float) -> float:
    """Articulação assinada reboque menos trator, em (-pi, pi]."""
    return diferenca_angular(rumo_reboque_rad, rumo_trator_rad)


def extensao_transversal(pontos: np.ndarray, rumo_referencia_rad: float) -> float:
    """Largura varrida perpendicular ao rumo de referência (máx - mín)."""
    pontos = np.asarray(pontos, dtype=float)
    _, esquerda = _referencial(rumo_referencia_rad)
    projecoes = pontos @ esquerda
    return float(projecoes.max() - projecoes.min())


def gerar_scr_autocad(trajetorias: Mapping[str, np.ndarray],
                      cores: Mapping[str, int] | None = None) -> str:
    """Texto de script ``.scr`` do AutoCAD com uma ``_PLINE`` por trajetória.

    Reproduz o formato do ``trajetorias.scr`` original (``OSNAP OFF``,
    ``_COLOR n``, ``_PLINE``, coordenadas ``x,y`` com 3 casas, linha em
    branco ao fim de cada polilinha), mas devolve o texto em vez de escrever
    arquivo — quem chama decide onde gravar. Cores padrão: 1, 2, 3, ...
    """
    linhas = ["OSNAP OFF"]
    for indice, (nome, pontos) in enumerate(trajetorias.items(), start=1):
        pontos = np.asarray(pontos, dtype=float)
        if pontos.ndim != 2 or pontos.shape[1] != 2 or pontos.shape[0] < 2:
            raise ValueError(f"trajetória {nome!r} deve ter forma (M, 2), M >= 2")
        cor = indice if cores is None else cores[nome]
        linhas.append(f"_COLOR {cor}")
        linhas.append("_PLINE")
        linhas.extend(f"{x:.3f},{y:.3f}" for x, y in pontos)
        linhas.append("")
    return "\n".join(linhas) + "\n"
