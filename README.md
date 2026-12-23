# Engenharia

Aplicações de engenharia civil em notebooks e módulos Python (2021–2022, com
versões melhoradas documentadas): avaliação de imóveis, estruturas
metálicas, geometria de estradas, terraplenagem e mecânica dos fluidos.

Orçamento (SINAPI, curva ABC, curva S, HH) mora no repositório
[engenharia-de-orcamento](https://github.com/rafaeldjsm/engenharia-de-orcamento),
com a ferramenta web e os módulos Python de orçamento. Aqui fica a ponte:
o dimensionamento escolhe o perfil, a massa linear × comprimento vira a
quantidade em kg na composição do orçamento.

## Mapa do repositório

| Pasta / arquivo | Conteúdo | Estado |
|---|---|---|
| `Avaliacao de Imoveis/` | Origem dos notebooks RegLin e depreciação Ross-Heidecke, com dados de exemplo | Histórico; RegLin vivo no [reglin-avaliacao](https://github.com/rafaeldjsm/reglin-avaliacao); Ross-Heidecke melhorado em `melhorados/avaliacao/` |
| `estruturas_metalicas/` | Dimensionamento de seção U enrijecido (NBR 14762), estruturas de aço (NBR 8800), tabelas de perfis, memória distorcional e imagens | Originais históricos + versões melhoradas testadas em `estruturas_metalicas/melhorados/` |
| `Geometria_Estradas/` | Tratriz e trajetórias de veículos | Original histórico; módulo melhorado em `melhorados/` |
| `TERRAPLENAGEM/` | Visualização de MDT em TIN | Original histórico; cálculo de volumes em `melhorados/` |
| `Mec_Flu/` | Regime de escoamento (número de Reynolds) | Original histórico; módulo melhorado em `melhorados/` |
| `melhorados/` | Módulos Python documentados, vetorizados e testados, reimplementando as ideias dos originais com correções declaradas | Versão recomendada para uso e estudo |

## Como usar os módulos melhorados

```bash
python3 melhorados/avaliacao/teste_ross_heidecke.py
python3 melhorados/estradas-fluidos-terraplenagem/executar_testes.py
python3 estruturas_metalicas/melhorados/teste_dimensionamento_secao_ue.py
python3 estruturas_metalicas/melhorados/teste_estruturas_de_aco_3.py
```

Cada módulo é função pura, sem estado global nem widgets, com docstrings e
type hints em português.

## Limites

Formulações como nos originais (NBR 8800:2008, NBR 14762:2010, NBR 6123
citada); conferir as normas vigentes antes de uso real. Nada aqui substitui
projeto de engenharia.
