# Estradas, fluidos e terraplenagem — análise e módulos melhorados

Origem: repo `Engenharia` de Rafael, clonado em `/tmp/Engenharia_clone`, lido
apenas como texto/JSON (nenhum código, notebook ou script original foi
executado). Os módulos desta pasta são reimplementações novas das ideias
técnicas padrão, documentadas em português, com funções puras, docstrings e
type hints; não copiam trechos longos dos originais.

| Arquivo original | Módulo novo |
|---|---|
| `Curvas_S.ipynb` | `curvas_s.py` |
| `Geometria_Estradas/Tractrix_3ex.ipynb`, `tractrix.py`, `tractrix_cm.py`, `tractrix_sm.py`, `trajetorias.scr` | `tratriz_veiculos.py` |
| `Mec_Flu/regime_escoamento.ipynb` | `regime_escoamento.py` |
| `TERRAPLENAGEM/Terraplenagem Grid.ipynb` | `terraplenagem_volumes.py` |
| — | `executar_testes.py` (testa só o código novo) |

## 1. `Curvas_S.ipynb` (raiz, 10 células)

**Conteúdo.** Três modelos de curva de agregação de custos de obra, com
referências no próprio notebook (Shtub et al., 1994; Mattos, 2010; Lara,
1996): (a) trapézio de custos — mobilização linear no primeiro terço do
prazo, patamar de metade do prazo, desmobilização linear no sexto final,
patamar `4/(3N)`; (b) normal acumulada com `z` de −2,3 a +2,3 ao longo do
prazo; (c) curva S padrão teórica `1 − (1 − (n/N)^log(I))^S`, com tabela de
Lara para os pares (I, S) utilizáveis. Exemplo com N = 18 meses, I = 45,
S = 2,15, e gráfico comparativo dos três métodos. É material didático de
planejamento, bem referenciado.

**Estado / problemas evidentes por leitura.**

1. A integral do trapézio é calculada com atraso de um período (o extremo
   usado é `y[t-1]`, não `y[t]`; no mês 1 o acumulado sai 0) e depois
   renormalizada para fechar em 100%, o que mascara o deslocamento.
2. A normal é normalizada só pelo valor final: começa em ≈1% em vez de 0.
3. Os custos mensais dos métodos normal e padrão incluem o termo espúrio
   `acumulada[0] − acumulada[-1]` (≈ −1), escondido pelo recorte do gráfico;
   os meses plotados ficam deslocados em relação aos valores.
4. Prazo 18 fixo numa chamada (`ft2(x, 18)`) apesar de `n` ser parâmetro
   editável do formulário Colab; anotação de parâmetro com erro de digitação
   (`#@param spr`).
5. Sem validação de domínio: `t > N` na curva padrão gera potência de número
   negativo com expoente não inteiro; I ≤ 1 gera expoente ≤ 0.

**Recomendação.** Substituir o cálculo por `curvas_s.py` (integral analítica
exata do trapézio — 2/9 do custo ao fim da mobilização, 8/9 ao fim do
patamar —, normal e logística normalizadas nos dois extremos, incrementos
por `numpy.diff`, validações de domínio) e manter o notebook só como
apresentação/gráficos sobre essas funções. A logística normalizada foi
acrescentada como quarto método padrão.

## 2. `Geometria_Estradas/`

### 2.1 `Tractrix_3ex.ipynb` (3 células de código, sem texto)

**Conteúdo.** Três exemplos com `turtle`: (1) tratriz pura — ponto arrastado
por barra de 50 unidades enquanto o guia sobe; (2) cavalo mecânico sozinho
fazendo curva de 180° (largura 2,49 m, entre-eixos 4 m, esterçamento máximo
25°, passo 0,5 m), traçando eixos e laterais; (3) o mesmo com semirreboque
(entre-eixos do reboque 6 m), com uma distância mínima guia–eixo traseiro do
reboque derivada de um esterçamento máximo da articulação de 15°.

**Estado.** Protótipo visual: a primeira versão da função de arrasto calcula
o rumo com `atan` e correção manual de quadrante (frágil); os pontos laterais
dianteiros são rotulados "roda direita/esquerda" mas ficam à frente do
ponto-guia, ou seja, são cantos da carroceria com balanço dianteiro, e os
sinais esquerdo/direito não batem com as posições iniciais. Sem funções
reutilizáveis nem saída numérica.

### 2.2 `tractrix.py` (biblioteca, 2,3 KB)

**Conteúdo.** Versão amadurecida do arrasto: `tract0` usa o rumo direto ao
líder (`towards`) e projeta o seguidor à distância da barra — é exatamente o
passo discreto da tratriz; `tract1` posiciona os quatro cantos a partir dos
centros dos eixos; `pino_rei` coloca o pino à frente do eixo traseiro do
cavalo; `transf_ang` normaliza ângulos. O bloco principal compara a tratriz
discreta com a analítica `y = a·ln((a+√(a²−x²))/x) − √(a²−x²)` — ótima ideia
de verificação, só visual.

**Estado.** É o núcleo bom do conjunto, mas acoplado a objetos `turtle`
(estado mutável, desenho junto com cálculo), sem testes numéricos.

### 2.3 `tractrix_cm.py` (cavalo mecânico, 2,2 KB)

**Conteúdo.** Trajetória de curva de 82° com raio mínimo
`rmin = entre-eixos/sin(esterçamento)` e passo angular de corda
`2·asin(dx/2rmin)`, com rampa de entrada e acomodação final de rumo.

**Estado / problemas.** Executa ao importar (sem `if __name__`); a rampa
compara e incrementa o *incremento de rumo por passo* como se fosse ângulo
de esterçamento (conceitos distintos — o efeito é uma entrada em curva mais
suave, mas não é o esterçamento); a comparação de rumos em [0°, 360°) falha
ao cruzar 0/360 (curva que atravessa o norte gira quase uma volta a mais);
o laço final de acomodação só trata um sinal de erro. O `rmin` usado é o
raio do centro do eixo dianteiro — correto para o ponto-guia, mas convém
declarar, pois o raio do eixo traseiro é `L/tan(esterçamento)`.

### 2.4 `tractrix_sm.py` (semirreboque, 9,6 KB)

**Conteúdo.** O mais completo: cria os 12 pontos notáveis (cavalo +
semirreboque, dimensões padrão declaradas: entre-eixos 4,2 m, balanços
1,45/0,71 m, reboque 2,6 m de largura, pino 0,35 m à frente do eixo traseiro,
entre-eixos do reboque 8,1 m), trajetórias em reta e curva com raio inicial
desejado, verificação de articulação máxima, sequência de manobra
(reta 20 m, curva 90°, −180°, 90°) e exportação das 12 trajetórias como
script `.scr` de AutoCAD. Há ainda um bloco desligado (`if False`) para
seguir coordenadas de arquivo.

**Estado / problemas.** Executa tudo ao importar, inclusive escrever
`trajetorias.scr`; o raio inicial pedido na manobra (9 m) é menor que o
mínimo pelo esterçamento (4,2/sin 25° ≈ 9,94 m) e é silenciosamente
substituído; o critério de articulação máxima
(`distância guia–traseira do reboque > √(d₁₇² + d_reboque²)`) corresponde a
uma articulação de 90° entre os eixos, diferente dos 15° do notebook — um
dos dois não expressa a intenção; `traj_reta` quebra com passo fracionário
(`range(comp//dx)` com float); o bloco desligado usa `eval` nas coordenadas
do arquivo, desempacota 13 itens em 12 variáveis e anexa variável possivelmente
velha à lista. As dimensões padrão diferem das do notebook/cm sem registro
de qual veículo é qual.

### 2.5 `trajetorias.scr` (47 KB, 3.241 linhas)

**Conteúdo.** Saída gerada pelo `tractrix_sm.py`: `OSNAP OFF` e 12
polilinhas `_PLINE` coloridas (cores 1–12), coordenadas com 3 casas — as
trajetórias dos 12 pontos notáveis da manobra descrita acima.

**Estado.** Artefato gerado versionado junto do código, sem registro dos
parâmetros que o produziram além do próprio script.

**Recomendação (conjunto).** Usar `tratriz_veiculos.py`: tratriz analítica,
arrasto discreto sobre arrays (mesma projeção exata do `tract0`), cantos
vetorizados ao longo do tempo, pino-rei, raios mínimos dianteiro/traseiro,
off-tracking estacionário `√(R²−L²)`, ângulo de articulação com diferença
angular normalizada para (−π, π] (corrige o cruzamento 0/360) e geração do
`.scr` como texto devolvido ao chamador. Ficam de fora, de propósito, a
rampa de entrada em curva e o critério de articulação máxima, até se decidir
qual modelo de esterçamento/articulação vale (15° do notebook × 90°
implícitos no `sm`). O `.scr` pode sair do repo e ser regenerado.

## 3. `Mec_Flu/regime_escoamento.ipynb` (8 células)

**Conteúdo.** Teste de integração Colab ↔ Google Sheets: lê quatro valores
de uma planilha (na ordem presumida ρ = 1000 kg/m³, V = 0,05 m/s,
D = 0,04 m, μ = 0,001003 Pa·s — os rótulos não estão no notebook), converte
o formato brasileiro, calcula `Re = ρVD/μ = 1994,02` e escreve de volta o
valor e o regime (laminar ≤ 2000, transição ≤ 4000, turbulento acima).

**Estado / problemas.** Depende de autenticação interativa do Colab e de
biblioteca antiga (`oauth2client`); o identificador da planilha está exposto
no notebook (não reproduzido aqui); o parsing quebra com célula vazia ou
notação científica e é ambíguo para valores como `1.003`; sobrescreve
células fixas sem conferir o que havia; os limiares 2000/4000 são uma
convenção (parte da literatura usa 2300 para o limite laminar em tubos) e
não estão declarados como escolha.

**Recomendação.** Manter só o cálculo: `regime_escoamento.py` traz
`reynolds`, `reynolds_cinematica` (`VD/ν`), `velocidade_media` a partir da
vazão, classificação com limiares parametrizáveis (padrão = os do notebook)
e parsing brasileiro robusto e documentado. Se a integração com planilha
voltar a ser necessária, refazê-la com autenticação atual e sem identificador
no código.

## 4. `TERRAPLENAGEM/Terraplenagem Grid.ipynb` (956 KB, 1 célula útil + 6 vazias)

**Conteúdo.** Visualização de MDT: lê nuvem de pontos `nuvempts.txt`
(x, y, z), plota os pontos, triangula (TIN via `matplotlib.tri`), mascara
triângulos com aresta maior que 25 m, plota malha, superfície 3D e curvas de
nível de 900 a 940 m.

**Estado / problemas.** Apesar do nome ("Grid") e da pasta, não há grade nem
cálculo de volume de terraplenagem; o arquivo de pontos não está no repo,
logo o notebook não é reproduzível; cotas das curvas de nível fixas no
código; um gráfico é plotado duas vezes seguidas; o comentário "preciso
filtrar triângulos de área maior" ficou sem implementação; 6 células vazias;
o peso do arquivo é quase todo saída gráfica embutida.

**Recomendação.** Separar visualização de cálculo. `terraplenagem_volumes.py`
implementa o que faltava pelo método dos prismas triangulares: volume
assinado exato por triângulo (`área_xy × média das alturas`), recorte pela
linha de cota zero nos triângulos mistos para separar corte de aterro sem
aproximação, volumes contra plano horizontal ou entre duas superfícies no
mesmo TIN, método da grade regular (célula dividida em dois triângulos,
diagonal declarada) e a máscara de arestas longas vetorizada. A triangulação
continua vindo de fora (índices `(K, 3)`), e empolamento/compactação ficam
como fatores do projeto, fora do módulo. Para o MDT, versionar a nuvem de
pontos (ou uma amostra) e derivar os níveis das curvas dos dados.

## Testes (só código novo, valores conhecidos/sintéticos)

`python3 executar_testes.py` — todos passaram:

- **Curvas S:** trapézio acumulado 2/9 no mês 6 e 8/9 no mês 15 (N = 18),
  integral numérica da densidade = 1; normal e logística = 0,5 no meio do
  prazo e 0/1 nos extremos; mensais somam 1 nos quatro métodos; curva padrão
  (I = 45, S = 2,15) no mês 9 = 0,5607.
- **Reynolds:** parsing de `1.994,02` e `0,001003`; os valores do notebook
  reproduzem Re = 1994,02 → Regime Laminar (limiar 2000); fronteiras
  2000/4000 conferidas; `V = 4Q/(πD²)` e `Re = VD/ν` com valores fechados.
- **Tratriz/veículos:** tratriz discreta × analítica com erro de 6,4×10⁻⁴ m
  no ponto médio do teste; em curva estacionária R = 10 m com L = 6 m o eixo
  traseiro converge para 7,999 m (teórico √(10²−6²) = 8 m); cantos e
  diferença angular cruzando 0/360 (+20° de 350° para 10°) conferidos;
  formato do `.scr` conferido.
- **Terraplenagem:** triângulo unitário com `h = x − 0,5` dá corte = 1/48 e
  aterro = 5/48 m³ (valores calculados à mão), saldo −1/12; grade plana 2 m
  acima da referência em 10×10 m dá corte = 200 m³; grade simétrica dá
  corte = aterro = 25 m³ e saldo zero.
