# Estruturas metálicas

Arquivos relacionados a cálculo de estruturas metálicas: notebooks
originais, versões melhoradas testadas, tabelas de perfis e de momento
distorcional, memória de cálculo e imagens usadas nos códigos.

A precificação do perfil (massa linear × comprimento = kg na composição)
mora no repositório
[engenharia-de-orcamento](https://github.com/rafaeldjsm/engenharia-de-orcamento);
aqui fica o dimensionamento.

## Notebooks

### Dimensionamento de seção U enrijecida (Ue)

- Original: [`Dimensionamento_secao_Ue.ipynb`](Dimensionamento_secao_Ue.ipynb)
  — propriedades geométricas e verificações de perfil Ue de chapa dobrada
  pela formulação da ABNT NBR 14762:2010 citada no próprio notebook.
- Melhorado: [`melhorados/dimensionamento_secao_ue_melhorado.ipynb`](melhorados/dimensionamento_secao_ue_melhorado.ipynb)
  (+ `melhorados/teste_dimensionamento_secao_ue.py`): unidades únicas
  (mm, MPa, N, N·mm), correções declaradas (entre elas a espessura de
  6,3 mm lida como dois números, a interpolação da Tabela 14 e a
  combinação momento + cortante) e tabela-resumo dos 85 perfis com massa
  linear e área de pintura.

### Estruturas de aço 3

- Original: [`ESTRUTURAS_DE_ACO_3.ipynb`](ESTRUTURAS_DE_ACO_3.ipynb) —
  combinações de ações, tração, ligações parafusadas, contraventamento,
  vento (NBR 6123), flexão de viga I, compressão, cisalhamento e seção Ue,
  nas formulações citadas nele (NBR 8800:2008 entre elas).
- Melhorado: [`melhorados/estruturas_de_aco_3_melhorado.ipynb`](melhorados/estruturas_de_aco_3_melhorado.ipynb)
  (+ `melhorados/teste_estruturas_de_aco_3.py`): os mesmos temas como
  funções documentadas, sem widgets nem estado global, com correções
  declaradas e inércia numérica de figura qualquer (polígono exato e
  grade de pixels conferidos contra casos analíticos).
- Nota de versão: o original desta pasta e a cópia do Drive da qual o
  melhorado partiu (`melhorados/estruturas_de_aco_3_original_drive.ipynb`)
  são versões distintas do mesmo notebook. Os dois originais ficam
  preservados até a conferência das células divergentes.

Detalhes, correções e limites em [`melhorados/README.md`](melhorados/README.md).

## Tabelas e memória de cálculo

| Arquivo | O que é |
|---|---|
| `Tabela_perfis_Ue.csv` / `Tabela_perfis_Ue.xlsx` | Propriedades calculadas dos 85 perfis Ue (o XLSX é a exportação da mesma tabela; o notebook melhorado recalcula esses valores) |
| `TabMomDist.csv` | Momento e força normal distorcionais de 83 perfis Ue; entrada dos notebooks originais e do `M_dist` opcional do melhorado. Atenção: 5 perfis da tabela acima não estão aqui e 3 daqui têm enrijecedor de 30 mm onde a outra tabela tem 25 mm |
| `allperf2.csv` | Tabela ampla de perfis comerciais (W, CS, VS, HP, HSS, tubos etc.) usada pelo notebook original de Estruturas de Aço 3; contém nomes duplicados e nomenclaturas mistas — conferir antes de usar |
| `Dim_perfil_aço.csv` | Subconjunto de perfis W da tabela acima, em formato de catálogo (cabeçalho em 3 linhas) |
| `analise mom distorconal nbr 14762 v2.ods` / `.xlsx` | Memória de cálculo da flambagem distorcional e da Tabela 14 da NBR 14762; o ODS é o original, o XLSX é conversão dele |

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
