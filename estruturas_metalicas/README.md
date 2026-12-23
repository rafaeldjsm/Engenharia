<!--
  README proposto para estruturas_metalicas/ do repo rafaeldjsm/Engenharia.
  Ao publicar: renomear para Readme.md (substituindo o atual, de uma linha)
  e conferir os links do engenharia-de-orcamento depois que ele for publicado
  (slug proposto; em 22/12/2026 ainda é preparação local, não publicado).
-->
# Estruturas metálicas

Arquivos relacionados a cálculo de estruturas metálicas: notebooks
originais, tabelas de perfis e de momento distorcional, memória de cálculo
e imagens usadas nos códigos.

> **Versões melhoradas:** os dois notebooks desta pasta têm versões
> reorganizadas, corrigidas e testadas no repositório
> [`engenharia-de-orcamento`](https://github.com/rafaeldjsm/engenharia-de-orcamento),
> pasta `notebooks/` — é lá que elas são mantidas, para não haver duas
> cópias divergindo. Esta pasta guarda os originais como foram publicados,
> os dados e as imagens.

## Notebooks

### Dimensionamento de seção U enrijecida (Ue)

- Original: [`Dimensionamento_secao_Ue.ipynb`](Dimensionamento_secao_Ue.ipynb)
  — propriedades geométricas e verificações de perfil Ue de chapa dobrada
  pela formulação da ABNT NBR 14762:2010 citada no próprio notebook.
- Melhorado:
  [`dimensionamento_secao_ue_melhorado.ipynb`](https://github.com/rafaeldjsm/engenharia-de-orcamento/blob/main/notebooks/dimensionamento_secao_ue_melhorado.ipynb)
  (+ teste `teste_dimensionamento_secao_ue.py` na mesma pasta): unidades
  únicas (mm, MPa, N, N·mm), correções declaradas (entre elas a espessura
  de 6,3 mm lida como dois números, a interpolação da Tabela 14 e a
  combinação momento + cortante) e tabela-resumo dos 85 perfis com massa
  linear e área de pintura, que alimenta o orçamento
  (kg = massa linear × comprimento).

### Estruturas de aço 3

- Original: [`ESTRUTURAS_DE_ACO_3.ipynb`](ESTRUTURAS_DE_ACO_3.ipynb) —
  notebook de estudo e de projeto: combinações de ações, tração, ligações
  parafusadas, contraventamento, vento (NBR 6123), flexão de viga I,
  compressão, cisalhamento e seção Ue, nas formulações citadas nele
  (NBR 8800:2008 entre elas).
- Melhorado:
  [`estruturas_de_aco_3_melhorado.ipynb`](https://github.com/rafaeldjsm/engenharia-de-orcamento/blob/main/notebooks/estruturas_de_aco_3_melhorado.ipynb)
  (+ teste `teste_estruturas_de_aco_3.py` na mesma pasta): os mesmos temas
  como funções documentadas, sem widgets nem estado global, com correções
  declaradas e inércia numérica de figura qualquer (polígono exato e
  grade de pixels conferidos contra casos analíticos).
- Nota de versão: o original desta pasta e a cópia de trabalho da qual o
  melhorado partiu são versões distintas do mesmo notebook (mesma
  estrutura, células editadas dos dois lados). O original daqui fica
  preservado como publicado; divergências conhecidas estão registradas no
  índice de organização do projeto.

## Tabelas e memória de cálculo

| Arquivo | O que é |
|---|---|
| `Tabela_perfis_Ue.csv` / `Tabela_perfis_Ue.xlsx` | Propriedades calculadas dos 85 perfis Ue (o XLSX é a exportação da mesma tabela; o notebook melhorado recalcula esses valores) |
| `TabMomDist.csv` | Momento e força normal distorcionais de 83 perfis Ue; entrada dos notebooks originais e do `M_dist` opcional do melhorado. Atenção: 5 perfis da tabela acima não estão aqui e 3 daqui têm enrijecedor de 30 mm onde a outra tabela tem 25 mm |
| `allperf2.csv` | Tabela ampla de perfis comerciais (W, CS, VS, HP, HSS, tubos etc.) usada pelo notebook original de Estruturas de Aço 3; contém nomes duplicados e nomenclaturas mistas — conferir antes de usar |
| `Dim_perfil_aço.csv` | Subconjunto de perfis W da tabela acima, em formato de catálogo (cabeçalho em 3 linhas) |
| `analise mom distorconal nbr 14762 v2.ods` / `.xlsx` | Memória de cálculo da flambagem distorcional e da Tabela 14 da NBR 14762 (interpolação e regressão); o ODS é o original, o XLSX é conversão dele |

## Imagens

`imagens/` guarda as figuras exibidas pelo notebook original (esquema do
perfil Ue, perfil I cotado e tabelas de vento, furos/rasgos e flambagem
local). A fonte dos recortes de tabela não está declarada; conferir antes
de reutilizar fora deste contexto.

## Limites

Material de estudo e de trabalho pessoal. As formulações seguem as normas
citadas nos originais (NBR 14762:2010, NBR 8800:2008, NBR 6123) — conferir
as edições vigentes antes de qualquer uso real. **Não substitui projeto
estrutural.**
