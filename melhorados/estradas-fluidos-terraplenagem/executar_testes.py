"""Testes dos módulos novos, só com valores conhecidos/sintéticos.

Executa apenas o código novo desta pasta (nenhum código original do repo).
Rode com:  python3 executar_testes.py
"""
import math

import numpy as np

import curvas_s
import regime_escoamento as re_
import terraplenagem_volumes as tv
import tratriz_veiculos as tr


def perto(a, b, tol=1e-9):
    assert abs(a - b) <= tol, f"{a} != {b}"


# --- Curvas S -------------------------------------------------------------
n = 18
perto(float(curvas_s.trapezio_acumulada(0, n)), 0.0)
perto(float(curvas_s.trapezio_acumulada(6, n)), 2 / 9)    # fim da mobilização
perto(float(curvas_s.trapezio_acumulada(15, n)), 8 / 9)   # fim do patamar
perto(float(curvas_s.trapezio_acumulada(18, n)), 1.0)
perto(float(curvas_s.trapezio_densidade(9, n)), 4 / (3 * 18))
# integral numérica fina da densidade = 1
t = np.linspace(0, n, 180001)
perto(np.trapz(curvas_s.trapezio_densidade(t, n), t), 1.0, 1e-6)
perto(float(curvas_s.normal_acumulada(0, n)), 0.0)
perto(float(curvas_s.normal_acumulada(9, n)), 0.5)
perto(float(curvas_s.normal_acumulada(18, n)), 1.0)
perto(float(curvas_s.padrao_acumulada(0, n, 45, 2.15)), 0.0)
perto(float(curvas_s.padrao_acumulada(18, n, 45, 2.15)), 1.0)
# valor conferido à mão: 1-(1-0,5**log10(50))**2
perto(float(curvas_s.padrao_acumulada(9, n, 50, 2.0)),
      1 - (1 - 0.5 ** math.log10(50)) ** 2, 1e-12)
perto(float(curvas_s.logistica_acumulada(9, n)), 0.5)
for metodo in ("trapezio", "normal", "padrao", "logistica"):
    curva = curvas_s.curva_periodos(n, metodo)
    perto(curva["mensal"].sum(), 1.0)
    assert np.all(curva["mensal"] >= 0)
print("curvas_s: trapézio 2/9 e 8/9, normal/logística 0,5 no meio, "
      "mensais somam 1 nos 4 métodos; padrão(I=45,S=2.15) no mês 9 =",
      round(float(curvas_s.padrao_acumulada(9, n, 45, 2.15)), 4))

# --- Reynolds -------------------------------------------------------------
perto(re_.parse_numero_br("1.994,02"), 1994.02)
perto(re_.parse_numero_br("0,001003"), 0.001003)
perto(re_.parse_numero_br("1.234.567"), 1234567.0)
# valores lidos no notebook (rho, V, D, mu) reproduzem o 1.994,02 da planilha
resultado = re_.analisar(1000.0, 0.05, 0.04, 0.001003)
perto(resultado["reynolds"], 1994.0179, 1e-3)
assert resultado["regime"] == "Regime Laminar"  # limiar 2000 do notebook
assert re_.classificar(2000) == "Regime Laminar"
assert re_.classificar(4000) == "Regime de Transição"
assert re_.classificar(4000.1) == "Regime Turbulento"
perto(float(re_.velocidade_media(math.pi / 4, 1.0)), 1.0)  # Q=A -> V=1
perto(float(re_.reynolds_cinematica(1.0, 0.1, 1e-6)), 100000.0)
print("regime_escoamento: Re =", round(resultado["reynolds"], 2),
      "->", resultado["regime"])

# --- Tratriz e veículos ---------------------------------------------------
perto(float(tr.tratriz_y(np.array([2.0]), 2.0)[0]), 0.0)
# discreta vs analítica: guia sobe pelo eixo y, seguidor parte de (a, 0)
a = 10.0
guia = np.column_stack([np.zeros(20001), np.linspace(0, 30, 20001)])
seguidor = tr.simular_seguidor(guia, np.array([a, 0.0]), a)
# em cada instante, (x, y) discreto deve satisfazer y = tratriz_y(x)
x_meio = seguidor[10000, 0]
erro = abs(seguidor[10000, 1] - float(tr.tratriz_y(np.array([x_meio]), a)[0]))
assert erro < 0.01, erro
# reta: seguidor atrás do líder permanece atrás, à distância exata
reta = np.column_stack([np.linspace(0, 50, 501), np.zeros(501)])
atr = tr.simular_seguidor(reta, np.array([-4.2, 0.0]), 4.2)
perto(atr[-1, 0], 50 - 4.2, 1e-9); perto(atr[-1, 1], 0.0, 1e-12)
# curva estacionária 6-8-10: eixo dianteiro em R=10, L=6 -> traseiro em R=8
ang = np.linspace(0, 4 * math.pi, 40001)
circulo = np.column_stack([10 * np.cos(ang), 10 * np.sin(ang)])
tras = tr.simular_seguidor(circulo, np.array([10.0, -6.0]), 6.0)
raio_tras = np.linalg.norm(tras[-1])
perto(raio_tras, 8.0, 0.01)
perto(tr.raio_traseiro_em_curva(10.0, 6.0), 8.0)
perto(tr.raio_minimo_eixo_traseiro(4.2, math.radians(25)),
      4.2 / math.tan(math.radians(25)), 1e-12)
# cantos: rumo leste, largura 2, balanços 1 e 1, L=4
cantos = tr.cantos_veiculo(np.array([4.0, 0.0]), 0.0, 4.0, 2.0, 1.0, 1.0)
assert np.allclose(cantos["eixo_traseiro"], [0, 0])
assert np.allclose(cantos["canto_dianteiro_esquerdo"], [5, 1])
assert np.allclose(cantos["canto_traseiro_direito"], [-1, -1])
# diferença angular cruzando 0/360: de 350 para 10 graus = +20 graus
perto(math.degrees(tr.diferenca_angular(math.radians(10),
                                        math.radians(350))), 20.0, 1e-9)
scr = tr.gerar_scr_autocad({"eixo": reta[::100]})
assert scr.startswith("OSNAP OFF\n_COLOR 1\n_PLINE\n0.000,0.000\n")
print(f"tratriz: erro discreta-vs-analítica no meio = {erro:.2e} m; "
      f"raio traseiro em curva = {raio_tras:.3f} m (teórico 8)")

# --- Terraplenagem --------------------------------------------------------
# triângulo unitário, h = x - 0,5: corte = 1/48, aterro = 5/48 (à mão)
pontos = np.array([[0.0, 0.0], [1.0, 0.0], [0.0, 1.0]])
tri = np.array([[0, 1, 2]])
vol = tv.volumes_tin_alturas(pontos, tri, np.array([-0.5, 0.5, -0.5]))
perto(vol["corte"], 1 / 48, 1e-12)
perto(vol["aterro"], 5 / 48, 1e-12)
perto(vol["saldo"], -1 / 12, 1e-12)
# plano constante 2 m acima da referência numa grade 10x10 m: corte = 200 m3
grade = np.full((3, 3), 12.0)
vol_g = tv.volumes_grade(grade, dx=5.0, dy=5.0, cota_referencia=10.0)
perto(vol_g["corte"], 200.0); perto(vol_g["aterro"], 0.0)
# grade inclinada simétrica em torno da referência: saldo zero, corte=aterro
grade2 = np.array([[9.0, 10.0, 11.0]] * 3)
vol_g2 = tv.volumes_grade(grade2, dx=5.0, dy=5.0, cota_referencia=10.0)
perto(vol_g2["saldo"], 0.0, 1e-9); perto(vol_g2["corte"], vol_g2["aterro"], 1e-9)
# máscara de arestas longas
assert tv.mascara_arestas_longas(pontos, tri, 0.5)[0]
assert not tv.mascara_arestas_longas(pontos, tri, 2.0)[0]
print(f"terraplenagem: corte={vol['corte']:.6f} (1/48), "
      f"aterro={vol['aterro']:.6f} (5/48); grade plana corte=200 m3; "
      f"grade simétrica corte=aterro={vol_g2['corte']:.3f} m3")

print("TODOS OS TESTES PASSARAM")
