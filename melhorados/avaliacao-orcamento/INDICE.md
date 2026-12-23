# Avaliação de imóveis e orçamento — índice e melhorias

Rodada de 22/12/2026 sobre `Avaliacao de Imoveis/` e `ORCAMENTO/` do
repositório Engenharia de Rafael (clone em `/tmp/Engenharia_clone`).
Método: **leitura apenas** — células dos notebooks lidas como JSON,
CSVs e `curvasn.py` lidos como texto. Nenhum código, notebook ou
script original foi executado. O `.XLS` antigo não foi aberto (só
metadados do arquivo e os outputs salvos no notebook que o lia); os
PNGs foram inventariados por dimensão e pelo uso que o notebook faz
deles, sem OCR.

Destinos vivos já existentes (não duplicados aqui):

- RegLin consolidado: [`../../reglin/`](../../reglin/) (notebook
  melhorado + análise) e ferramenta web
  [`../../reglin-web/`](../../reglin-web/).
- Orçamento/orchard e Engenharia de Orçamento:
  [`../../orchard/`](../../orchard/) e
  [`../../engenh-orca/`](../../engenh-orca/) (ABC, explosão, HH,
  curva S de cronograma e importação SINAPI moderna do ZIP/XLSX
  oficial da Caixa).

O que esta pasta acrescenta é só o que **não** estava coberto:
Ross-Heidecke (explicitamente fora do RegLin consolidado), comparação
de inflação de insumos entre competências, curva ABC avulsa a partir
de planilha de pesos e curva S normal paramétrica.

## `Avaliacao de Imoveis/`

### `Depreciacao_ross_heidecke.ipynb` (435 KB, 10 células)

Método evolutivo: teoria de Ross (idade), Heidecke (estado de
conservação, tabela a–i) e Ross-Heidecke em markdown com fórmulas;
widgets do Colab para grupo (barraco/casa/galpão/cobertura/escritório),
padrão construtivo, idade aparente, CUB, área e BDI; cálculo do custo
de reprodução, coeficientes e custo de reedição; segunda via por
percentual de idade; tabela/heatmap de `krh` por percentual de idade
(2–100%) × estado. Tabela de idade referencial/valor residual
embutida no código (23 combinações), igual à de `idade_ref.csv`.
Outputs salvos conferem: galpão econômico, 30/60 anos, reparos
simples, CUB R$ 1.101,36, 2.575 m², BDI 18,35% → reprodução
R$ 3.356.408,37, `krh` 48,81%, reedição R$ 2.045.730,90.

Estado: funcional no Colab, mas preso a widgets e estado global;
heatmap final com colunas rotuladas `1.0, 1.5, ..., 4.5` (sem
correspondência com os estados); imagens ligadas pela branch
`master` enquanto o restante do repo usa `main`; citação IBAPE/SP
2019 truncada no fim. Duplicação: nenhuma com o RegLin (ficou fora
de propósito). **Recomendação: referenciar consolidado** —
[`ross_heidecke.py`](ross_heidecke.py) nesta pasta (funções puras,
tabela vetorizada com colunas por estado, correções declaradas no
cabeçalho); notebook original como histórico.

### `RegLinMV_bootstrap_ibape.ipynb` (1,83 MB, 59 células)

Programa completo de avaliação por regressão linear múltipla com
transformação de variáveis (NBR 14653 partes 1 e 2): upload de
planilha, Box-Cox por máxima verossimilhança e por otimização (melhor
R² / menor amplitude do IC), diagnósticos (linearidade, normalidade,
homocedasticidade, Durbin-Watson com tabela `DW.csv`, correlação,
Predictive Power Score, resíduos studentizados, alavancagem/Cook,
PCA), corpo `rglmv` com busca de modelos, IC de 80%, bootstrap
percentil (coeficientes, R², média, testes de normalidade da
reamostragem) e ajuste não linear alternativo com bootstrap próprio.

Estado: monolítico, interativo (`input`, upload), ~97% similar ao
`RegLinMV_conab.ipynb` (análise anterior em
[`../../reglin/analise_reglin_2026-12-21.md`](../../reglin/analise_reglin_2026-12-21.md)).
**Recomendação: referenciar consolidado** (`../../reglin/` +
`../../reglin-web/`); manter histórico. Nada a melhorar aqui sem
duplicar o já feito.

### `RegLinMV_conab.ipynb` (1,87 MB, 58 células)

Mesma espinha do anterior; diferenças por leitura: instruções e
widgets de escolha de outliers e de transformações candidatas no
início, sem a célula de Predictive Power Score. É a versão de uso na
Conab (avaliando na última linha da planilha).

Estado e duplicação: idem acima. **Recomendação: referenciar
consolidado**; manter histórico.

### `DW.csv` (126 KB, 4.910 linhas)

Tabela de valores críticos de Durbin-Watson: `T` de 6 a 2000, `K` de
2 a 21, limites `dl`/`dh` com vírgula decimal entre aspas. Os dois
notebooks RegLin a buscam por URL raw do GitHub em tempo de execução
(dependência de rede e da branch `main`).

**Recomendação: manter histórico.** Se um dia o RegLin precisar dela
offline, embutir como dado versionado junto ao consolidado — não
recriar aqui.

### `Dados.csv` (1,9 KB, 26 dados + avaliando)

Amostra de apartamentos: andar, unidades por andar, área privativa,
WC, fatores de depreciação do edifício e da unidade, pavimentos,
elevadores, posição no terreno e valor total; última linha é o
avaliando (valor 0). Codificação cp1252, decimais com vírgula. É o
exemplo de entrada no formato que os notebooks RegLin esperam.

**Recomendação: manter histórico** (exemplo didático; o consolidado
já tem exemplo sintético próprio).

### `Dados2.csv` (421 B, 25 linhas)

Subconjunto do anterior só com área privativa, WC e valor total, sem
a linha do avaliando e com uma linha a menos — provável exemplo
reduzido de regressão simples. UTF-8.

**Recomendação: manter histórico.**

### `idade_ref.csv` (928 B, 23 linhas)

Tabela grupo × padrão com idade referencial e valor residual — a
mesma embutida no notebook Ross-Heidecke. cp1252, com uma coluna sem
nome entre "Padrão" e os valores (o código do padrão, ex.: `3.1`,
fica na coluna "Padrão" e o rótulo na coluna vazia).

**Recomendação: referenciar consolidado** — a tabela vive em
`ross_heidecke.py` (`tabela_idade_referencial()`); CSV como histórico.

### `ec_hr.png` (154 KB, 1114×1217) e `vr_ir.png` (39 KB, 737×704)

Imagens das tabelas de estado de conservação (Heidecke) e de idade
referencial/valor residual, embutidas no markdown do notebook
Ross-Heidecke via URL raw da branch `master`.

**Recomendação: manter histórico.** As tabelas já estão em texto no
módulo novo; se o notebook for republicado, trocar `master` por
`main` nos links.

## `ORCAMENTO/`

### `InsuSINAPI.ipynb` (23 KB, 6 células)

Exploração inicial da base SINAPI DF out/2020 desonerada: lê o `.XLS`,
promove a linha 5 a cabeçalho, converte o preço mediano de string
brasileira para float e acrescenta coluna `QTD` com inteiros
aleatórios 0–10 (sem semente) — esboço de simulação de quantidades,
sem cálculo de orçamento. Outputs mostram 5.280 insumos e os avisos
de `SettingWithCopyWarning`; a linha `TOTAL DE INSUMOS` permanece na
tabela.

Estado: rascunho superado. Duplicação: leitura SINAPI moderna já
vive em `../../engenh-orca/sinapi_core.js`. **Recomendação: manter
histórico**; a conversão de preço robusta entrou em
[`inflacao_insumos_sinapi.py`](inflacao_insumos_sinapi.py).

### `SINAPI_Preco_Ref_Insumos_DF_102020_Desonerado.XLS` (984 KB)

Base oficial antiga em formato Excel binário (CDFV2), DF, out/2020,
desonerado. Não aberta nesta rodada; conteúdo conhecido pelos
outputs do `InsuSINAPI.ipynb` (código, descrição, unidade, origem do
preço, preço mediano; 5.280 insumos).

**Recomendação: manter histórico.** Para uso atual, importar o
pacote mensal vigente da Caixa pela ferramenta de
`../../engenh-orca/`; não vale converter nem redistribuir a base
antiga.

### `_SINAPI_Relatório_Família_de_Insumos_2021_10.csv` (777 KB, 5.200 linhas)

Famílias de insumos SINAPI out/2021: código representativo, código,
descrição, unidade de cálculo, coeficiente, categoria (330
representativos, 4.870 representados), macro classe (material 4.589,
mão de obra 219, equipamento 385, serviços terceiros 5, outros 2) e
vínculo. Nenhum notebook da área o referencia — está órfão no repo.

Duplicação: parcial e declarada — `../../engenh-orca/SINAPI.md`
registra que famílias/coeficientes são arquivo separado do ZIP
mensal e ainda não são importados. **Recomendação: melhorar depois**
(importar o arquivo de famílias da competência vigente na ferramenta
web, se Rafael quiser o metadado); este CSV de 2021 fica como
histórico, não como fonte.

### `compara_inflacao_insumos.ipynb` (67 KB, 7 células)

Compara SINAPI PB mai/2020 × out/2021: insumos incluídos,
desativados e comuns por código, reajuste de preço dos comuns,
histograma com a média e os maiores reajustes (quantil 99,9%).
**Não reproduzível como está**: os dois `.XLS` da PB que ele lê não
estão no repositório. Problemas evidentes por leitura: linha
`TOTAL DE INSUMOS` dentro das listas de incluídos/desativados
(visível nos outputs), colunas da base antiga forçadas a partir da
nova, conversão de preço que assume string, `merge`+`dropna`
silencioso, "média de inflação" aritmética dominada pelos extremos e
insumos renomeados com o mesmo código tratados como inflação pura.

Duplicação: nenhuma — a ferramenta web importa uma competência por
vez; comparar duas era o buraco. **Recomendação: referenciar
consolidado** — [`inflacao_insumos_sinapi.py`](inflacao_insumos_sinapi.py)
(funções puras sobre DataFrames já lidos, média geométrica/mediana/
quantis, descrição/unidade alterada sinalizadas, correções
declaradas no cabeçalho); notebook como histórico.

### `curvasn.ipynb` (1,5 KB, 2 células) e `curvasn.py` (400 B)

A mesma função `cvsn(n)` duplicada em notebook e módulo: curva S de
desembolso pela CDF normal (média 0,5, desvio 0,2 do prazo),
renormalizada para acumular 100%. Sem validação (`n=0` divide por
zero), loop Python sobre os períodos.

Duplicação: a curva S de HH por cronograma já vive em
`../../engenh-orca/`; a forma paramétrica normal, não.
**Recomendação: referenciar consolidado** —
[`curva_s_normal.py`](curva_s_normal.py) (vetorizado, media/desvio
parâmetros, assimetria das caudas declarada); originais como
histórico, um dos dois poderia sair do repo por duplicação literal.

### `graph_curvaABC.ipynb` (54 KB, 2 células)

Gráfico de curva ABC a partir de planilha enviada no Colab: localiza
a coluna `Peso`, acumula, marca 20% dos itens e 80% do custo por
interpolação e pinta as faixas A (até 20% dos itens), B (20–50%) e C
(restante). Assume pesos já ordenados do maior para o menor e em
percentual; `dropna` derruba linha por vazio em qualquer coluna à
direita; quebra com poucos itens (`x[x > 20][0]`).

Duplicação: ABC do orçamento montado (serviços/insumos/mão de obra,
classes por valor 80/95, Pareto em SVG) já vive em
`../../engenh-orca/`. O uso avulso — planilha de pesos solta em
Python — e o critério por fração de itens, não.
**Recomendação: referenciar consolidado** —
[`curva_abc.py`](curva_abc.py) (ordena sempre, detecta escala,
critério `valor`/`itens` explícito, extração da coluna `Peso` e
gráfico); notebook como histórico.

## Módulos novos nesta pasta

| Arquivo | Origem (leitura) | O que entrega |
|---|---|---|
| `ross_heidecke.py` | `Depreciacao_ross_heidecke.ipynb`, `idade_ref.csv` | `kr`/`kh`/`krh`, método evolutivo completo, tabela idade referencial e tabela `krh` vetorizada |
| `inflacao_insumos_sinapi.py` | `compara_inflacao_insumos.ipynb`, `InsuSINAPI.ipynb` | incluídos/desativados/comuns entre duas bases, reajuste por insumo, resumo geométrico/mediana/quantis, anualização |
| `curva_abc.py` | `graph_curvaABC.ipynb` | ABC por valor (80/95) ou por itens (20/50), marcas 20%/80%, extração de planilha `Peso`, gráfico Pareto |
| `curva_s_normal.py` | `curvasn.ipynb`/`curvasn.py` | curva S normal paramétrica e distribuição de valor por período |
| `teste_avaliacao_orcamento.py` | — | teste sintético dos quatro módulos |

Convenções: português, docstrings e type hints, funções puras (sem
ler arquivo, sem widget, sem estado global), pandas/numpy vetorizados
onde eficiente, correções só as evidentes por leitura e declaradas no
cabeçalho de cada módulo. Retornos/reajustes sempre em média
geométrica, nunca aritmética.

Teste executado (só código novo, dados sintéticos):
`python3 teste_avaliacao_orcamento.py` — passou. Destaques:
Ross-Heidecke reproduz os outputs salvos do notebook original
(reprodução R$ 3.356.408,37; `krh` 48,81%; reedição
R$ 2.045.730,90; e 71,85% no segundo exemplo); inflação com fatores
1,5 e 1,0 dá geométrica 22,47% e mediana 25,00%, com linha `TOTAL`
descartada e código duplicado como erro; ABC de [50, 30, 10, 10] dá
20% dos itens = 40% do valor e 80% do valor em 50% dos itens; curva
S de 12 períodos soma 100% com pico de 16,25% no período 7.

## Decisões que ficam para Rafael

1. Ross-Heidecke merece notebook/web próprio (como o RegLin) ou o
   módulo Python basta?
2. Inflação de insumos: ponderar o resumo pelo peso de cada insumo
   num orçamento (índice da obra) ou manter a distribuição entre
   insumos (leitura de mercado)? Hoje é a segunda, declarada.
3. Importar famílias/coeficientes SINAPI vigentes na ferramenta web
   (o CSV órfão de 2021 sugere que o interesse existia)?
4. Curva S: manter a assimetria do original (cauda esquerda no
   primeiro período) ou adotar versão simétrica truncada nos dois
   lados? Hoje a semântica original foi preservada e declarada.
