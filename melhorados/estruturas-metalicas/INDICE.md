# Estruturas metálicas — índice e mapa (Engenharia × engenharia-de-orcamento)

Análise **por leitura** em 22/12/2026, sem executar nenhum código original
(notebooks, planilhas ou fórmulas). Fontes comparadas:

- `rafaeldjsm/Engenharia`, pasta `estruturas_metalicas/`, clone local em
  `/tmp/Engenharia_clone` (clone raso, 1 commit visível: `dd4f692`,
  2026-12-22, "README de organização e documentação" — sem histórico para
  datar as versões dos arquivos).
- Trabalho já feito em `~/workspace/your_files/github/engenh-orca/notebooks/`
  (preparação local do futuro repo `engenharia-de-orcamento`, ainda não
  publicado): originais recuperados do Drive, versões melhoradas e testes.

Método: tamanho, SHA-256 (prefixo de 16 hex abaixo), contagem de células,
hash do código normalizado e interseção de hashes de fonte célula a célula;
cabeçalhos/contagens dos CSV; estrutura interna (abas, dimensões, fórmulas
contadas, metadados) dos XLSX/ODS lida do XML, sem recalcular.

## Conclusão em uma frase

Os dois notebooks do Engenharia são da **mesma linhagem** dos originais do
Drive já melhorados — o do Ue é **idêntico no código**; o de Estruturas de
Aço 3 é uma **versão distinta** (não idêntica) do mesmo notebook. Portanto:
**não duplicar os melhorados dentro do Engenharia nem recopiar os originais
para o orçamento**; o Engenharia fica como arquivo histórico + dados +
imagens, com README apontando para os melhorados no
`engenharia-de-orcamento`. Das tabelas, só `TabMomDist.csv` vale trazer
(cópia documentada); as imagens ficam onde estão, com links a corrigir.

## 1. Notebooks — evidência de semelhança/diferença

### 1.1 Dimensionamento de seção Ue — mesma versão, só o selo do Colab

| Arquivo | Bytes | SHA-256 (16) | Células (código/markdown) |
|---|---:|---|---|
| Engenharia `Dimensionamento_secao_Ue.ipynb` | 60.085 | `2e74ec5eae5cef9b` | 21 (17/4) |
| Drive `dimensionamento_secao_ue_original.ipynb` | 44.990 | `5a5b0baea5dd7810` | 20 (17/3) |
| `dimensionamento_secao_ue_melhorado.ipynb` | 48.477 | `0049afe0e75a7980` | 17 (9/8) |

- Hash do código normalizado **idêntico** nos dois originais:
  `1bc5c330ecf99bd0`; 16.885 caracteres de código nos dois; outputs com o
  mesmo tamanho serializado (12.464 caracteres).
- Interseção de fonte célula a célula: **20 de 20** células do Drive estão
  no Engenharia; a única célula a mais no Engenharia é o selo "Open in
  Colab" (célula 0), que aponta para um repo antigo
  `rafaeldjsm/estruturas_metalicas` (não para o Engenharia).
- A diferença de bytes (60.085 × 44.990) é metadado de widgets/Colab, não
  conteúdo.
- **Veredito:** mesma versão. O melhorado (com
  `teste_dimensionamento_secao_ue.py`) já cobre este arquivo; nada a
  resgatar da cópia do Engenharia além do registro histórico.

Referências externas no original (quebradas ou frágeis, ver §4):
`TabMomDist.csv` lido de `raw.githubusercontent.com/rafaeldjsm/estruturas_metalicas/main/...`
(repo antigo, não o Engenharia) e imagem `perfilUe.JPG` do mesmo repo
antigo — o arquivo local é `imagens/perfilUe.PNG`. A última célula grava
`Tabela_perfis_Ue.xlsx` (origem do XLSX da pasta, §2).

### 1.2 Estruturas de Aço 3 — mesma linhagem, versões distintas

| Arquivo | Bytes | SHA-256 (16) | Células (código/markdown) |
|---|---:|---|---|
| Engenharia `ESTRUTURAS_DE_ACO_3.ipynb` | 4.125.076 | `419a14ba6c9546e1` | 204 (116/88) |
| Drive `estruturas_de_aco_3_original.ipynb` | 645.911 | `d05aa38a0de4050e` | 202 (113/89) |
| `estruturas_de_aco_3_melhorado.ipynb` | 40.466 | `d58810322a3547e6` | 22 (10/12) |

- Fonte total quase igual: 149.845 × 148.802 caracteres (+1.043 no
  Engenharia); código 84.872 × 83.934; markdown 64.770 × 64.667. Títulos e
  ordem das seções coincidem desde o início.
- Interseção de fonte exata célula a célula: **173 hashes comuns**;
  código exato 89 células comuns, markdown exato 84. O restante são
  contrapartes editadas (mesmo título, texto alterado), não capítulos
  diferentes: ex. coeficientes de ponderação (similaridade 0,85),
  propriedades geométricas da seção (0,88; 2.664 × 3.212 caracteres),
  vinculação na compressão (0,999), flechas (0,995). Há ainda células só
  de um lado de natureza menor: no Engenharia, o selo do Colab (aponta
  corretamente para `Engenharia/.../ESTRUTURAS_DE_ACO_3.ipynb`), uma célula
  `DataTable(df_steel.iloc[...])` e `Esb_M, Esb_A`; no Drive, dois links de
  navegação interna e uma célula de exibição do perfil escolhido.
- O arquivo do Engenharia é 6,4× maior **por outputs salvos**, não por
  conteúdo: outputs serializados de 3.537.685 × 297.868 caracteres (169 ×
  162 outputs; 31 × 29 em HTML; 1 imagem embutida em cada um) e metadados
  de widgets de ~153 mil × ~149 mil caracteres.
- **Veredito:** versões distintas do mesmo notebook, nenhuma é cópia da
  outra; sem histórico no clone raso, não dá para dizer qual é mais
  recente (o README do `engenh-orca` data o do Drive: criado em
  2021-07-09, modificado em 2022-09-05).
- **Consequência prática:** o melhorado foi feito a partir da versão do
  Drive. As células divergentes da versão do Engenharia **não foram
  incorporadas nem conferidas** — antes de declarar que o melhorado
  substitui as duas, vale uma passada de leitura nas contrapartes com
  menor similaridade (fatores de combinação ψ, propriedades geométricas,
  coeficientes de ponderação, entrada da seção) para confirmar que não há
  correção presente só na versão do GitHub. Até lá, manter as duas
  versões onde estão e declarar a divergência (feito no README proposto).

Referências externas do original (iguais nas duas versões): `allperf2.csv`,
`Tabela_perfis_Ue.csv` e `TabMomDist.csv` via raw do Engenharia; base AISC
de outro repo (`Engenharia-Structural-Engineering`); 5 imagens de
`imagens/` via raw, misturando branch `main` e `master` (§3, §4).

## 2. Tabelas de perfis e de momento distorcional

| Arquivo | Bytes | SHA-256 (16) | Conteúdo lido | Relação |
|---|---:|---|---|---|
| `Tabela_perfis_Ue.csv` | 35.633 | `f5a735774265d63b` | 85 perfis Ue + cabeçalho, 27 colunas (massa, dimensões, área, Ix/Wx/rx, Iy/Wy/ry, It, esbeltez, Cw, pintura, xg/x0/r0, razões e verificação) | Saída calculada do notebook do Ue |
| `Tabela_perfis_Ue.xlsx` | 25.653 | `4e5f04b88b81820f` | 1 aba (`Sheet1`, A1:AA86), mesmo cabeçalho e mesmos 85 perfis do CSV, **sem fórmulas**; metadado: gerado por openpyxl em 2021-07-09 | Duplicata do CSV (exportação `df_perf.to_excel`) |
| `TabMomDist.csv` | 4.548 | `f7ff06a6242836eb` | 83 perfis, 7 colunas (`Perfil,bw,bf,D,e,Mdist,x (kNm),Ndist`) | **Entrada** dos dois originais (Ue célula 14; Aço 3 célula 200) |
| `allperf2.csv` | 321.075 | `cddf51fb00d29765` | 2.369 linhas, 23 colunas; perfis W, CS, VS, HP, HSS, Pipe etc.; só 2.330 nomes únicos (há duplicados e nomenclaturas mistas) | Entrada do Aço 3 (célula 65) |
| `Dim_perfil_aço.csv` | 15.729 | `2dda43d13240d5df` | 88 perfis W (W 150×13,0 a W 610×174,0), cabeçalho em 3 linhas, 24 colunas | Subconjunto do `allperf2.csv` (88/88 presentes); **nenhum notebook o referencia** |
| `analise mom distorconal nbr 14762 v2.ods` | 51.938 | `027e0505fa409dbf` | 3 abas (`prfs nbr 6355_2`, `reglin`, `Planilha3`), ~1.305 fórmulas; LibreOffice 6.0.6.2, criado 2021-07-05, modificado 2021-07-07, 8 ciclos de edição | Memória de cálculo da Tabela 14 / distorcional |
| `analise mom distorconal nbr 14762 v2.xlsx` | 35.679 | `276fcb5fdb7fc57c` | Mesmas 3 abas e datas (87×30, 27×9, 10×4), ~1.315 células com fórmula; nomes definidos `a,b,ci,rm,u1i` como `#REF!` | Conversão do ODS (appName "Calc") |

Observações que importam:

- `TabMomDist.csv` × `Tabela_perfis_Ue.csv`: só 80 perfis em comum. Ficam
  fora do TabMomDist: `125 x 50 x 17 x 3,75`, `200 x 75 x 25 x 3,75`,
  `200 x 75 x 25 x 4,25`, `250 x 85 x 25 x 6,3`, `300 x 85 x 25 x 6,3`;
  e o TabMomDist tem 3 que a tabela de perfis não tem
  (`125 x 50 x 20 x 3,75`, `250 x 85 x 30 x 6,3`, `300 x 85 x 30 x 6,3`)
  — justamente a divergência de enrijecedor 25 × 30 mm ligada à correção
  de espessura 6,3 mm já declarada no melhorado. Qualquer cópia trazida
  deve declarar isso, não "consertar" em silêncio.
- O melhorado do Ue recalcula os 85 perfis internamente e trata `M_dist`
  como entrada opcional declarada (sem baixar CSV); o melhorado do Aço 3
  não usa tabelas comerciais (declarado fora de escopo no README dele).
  Logo, nenhuma tabela é dependência dos melhorados hoje.
- A planilha `analise mom distorconal...` é a origem documentada da
  interpolação/regressão da Tabela 14 que o melhorado substituiu por
  `RegularGridInterpolator` linear com clamp sinalizado. Valor é de
  proveniência, não de uso.

## 3. Imagens (`imagens/`, README de 40 bytes: "Pasta de imagens usadas nos códigos")

| Arquivo | Bytes | Dimensões | Onde é usada |
|---|---:|---|---|
| `perfilUe.PNG` | 23.925 | 1329×252 | Aço 3 (célula 191, seção Ue; desenho cotado h/b/d/e e legenda) via raw `master`; o notebook do Ue tenta `perfilUe.JPG` de repo antigo (link quebrado) |
| `coef_vento_plana.png` | 44.649 | 789×344 | Aço 3 (célula 130, vento); é a Tabela 17 de coeficiente de pressão em cobertura a uma água plana (recorte de norma/livro) |
| `download_furos_rasgos.png` | 250.951 | 1766×488 | Aço 3 (célula 96, exercício de ligação parafusada); pelo contexto, tabela de furos/rasgos |
| `TABELA_F1.PNG` | 202.282 | 796×1022 | Aço 3 (célula 180, flambagem local); Tabela F.1 (recorte de norma) |
| `image132.png` | 2.972 | 509×448 | Aço 3 (célula 137, escolha da seção); esquema de perfil I cotado (d, bf, tw, tf, k1, kdet) |

Todas as 5 são dependência de exibição do original do Aço 3 (markdown com
URL raw absoluta, `main` em 2 e `master` em 3). Proveniência/direitos dos
recortes de norma não estão declarados na pasta.

## 4. Estado geral da pasta e referências frágeis

- `Readme.md` atual: 59 bytes, uma linha ("# Arquivos relacionado a cálculo
  de estruturas metálicas"). Substituível pelo README proposto ao lado
  deste índice (`README-proposto.md`, a renomear para `Readme.md` ao
  publicar no Engenharia).
- Links a corrigir se o original continuar publicado como está:
  1. Ue: selo do Colab e leituras apontam para o repo antigo
     `rafaeldjsm/estruturas_metalicas`; imagem `perfilUe.JPG` inexistente
     (o arquivo é `imagens/perfilUe.PNG`).
  2. Aço 3: imagens em branch `master` × `main` misturadas; CSVs e imagens
     por URL raw absoluta em vez de caminho relativo (quebra em fork/clone
     offline e no Colab se o repo mudar de nome).
  3. Aço 3 depende ainda da base AISC de outro repo
     (`Engenharia-Structural-Engineering`), fora desta pasta.
- Nada nesta pasta tem licença declarada nem fonte das tabelas comerciais
  (`allperf2.csv`, `Dim_perfil_aço.csv`) e dos recortes de norma.

## 5. Relação com `engenharia-de-orcamento/notebooks` (já feito, não duplicar)

Já existem, em `engenh-orca/notebooks/` (slug futuro
`engenharia-de-orcamento`): `dimensionamento_secao_ue_original/melhorado`
+ `teste_dimensionamento_secao_ue.py`, `estruturas_de_aco_3_original/melhorado`
+ `teste_estruturas_de_aco_3.py` e README com correções declaradas
(espessura 6,3 mm, `interp2d`→grade linear, bug `Mr_dist == MRd_flt`,
combinação M+V, flecha, unidades mm/MPa/N/N·mm; no Aço 3: Ix/12 a mais,
cisalhamento, `cpi=-3,0`, combinações, inércia de figura qualquer) e a
ponte com o orçamento pela massa linear (kg/m × comprimento; área de
pintura idem). Esse é o lugar canônico de **uso**; o Engenharia é o lugar
canônico de **arquivo histórico** (originais como publicados, dados,
imagens, memória de cálculo).

## 6. Recomendação de publicação

1. **Não duplicar notebooks melhorados no Engenharia** (nem originais de
   volta no orçamento): duas cópias divergem. No Engenharia, manter os
   dois originais como estão e trocar só o `Readme.md` pelo proposto,
   que aponta para os melhorados e declara a divergência de versão do
   Aço 3. Publicar os melhorados uma única vez, no
   `engenharia-de-orcamento/notebooks/`, com os testes.
2. **Tabelas — o que vale trazer:** só `TabMomDist.csv`, como cópia
   documentada em `engenharia-de-orcamento/notebooks/dados/` (é a única
   entrada de dados que o melhorado do Ue consome como `M_dist` opcional;
   sem ela, a verificação distorcional fica "pendente" por desenho).
   Trazer com checksum e a nota dos 80/83/85 perfis e do enrijecedor
   25 × 30 mm; a fonte continua sendo o Engenharia. Não trazer:
   `Tabela_perfis_Ue.csv/.xlsx` (recalculados pelo melhorado; duplicados
   entre si), `Dim_perfil_aço.csv` (subconjunto sem uso), `allperf2.csv`
   inteiro sem curadoria (duplicados, nomenclatura mista, proveniência
   não declarada — referenciar no Engenharia; se um dia entrar no
   orçamento, entrar limpo e com fonte), e a planilha distorcional
   (proveniência; manter no Engenharia — de preferência só o ODS
   original, arquivando o XLSX convertido, decisão do Rafael).
3. **Imagens — não trazer agora.** Ficam no Engenharia servindo ao
   original; corrigir os links para caminho relativo/`main` se o original
   for republicado. Para os melhorados, se ganharem figuras, redesenhar
   o esquema do Ue e o do perfil I (são desenhos simples) em vez de
   copiar recortes de norma sem fonte declarada
   (`coef_vento_plana.png`, `TABELA_F1.PNG`, `download_furos_rasgos.png`).
4. **Antes de declarar substituição total:** leitura comparada das
   células divergentes do Aço 3 (§1.2) e, se aparecer correção só na
   versão do GitHub, incorporá-la ao melhorado com declaração — ou
   registrar que foi conferida e não há nada a incorporar.
5. Limites a manter declarados em qualquer publicação: formulações como
   nos originais (NBR 14762:2010 no Ue; NBR 8800:2008 e NBR 6123 no
   Aço 3) — conferir normas vigentes; material de estudo, não substitui
   projeto estrutural.
