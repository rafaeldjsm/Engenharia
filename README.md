# Engenharia

Aplicações de engenharia civil em notebooks e módulos Python (2021–2022, com
versões melhoradas documentadas): avaliação de imóveis, orçamento e SINAPI,
estruturas metálicas, geometria de estradas, terraplenagem, mecânica dos
fluidos e curva S.

## Mapa do repositório

| Pasta / arquivo | Conteúdo | Estado |
|---|---|---|
| `Avaliacao de Imoveis/` | Origem dos notebooks RegLin e depreciação Ross-Heidecke, com dados de exemplo | Histórico; trabalho vivo no [reglin-avaliacao](https://github.com/rafaeldjsm/reglin-avaliacao) |
| `ORCAMENTO/` | Insumos SINAPI, inflação de insumos, curva ABC e curva S | Histórico; ferramenta viva em [engenharia-de-orcamento](https://github.com/rafaeldjsm/engenharia-de-orcamento) |
| `estruturas_metalicas/` | Dimensionamento de seção U enrijecido (NBR 14762), estruturas de aço (NBR 8800), tabelas de perfis e imagens | Histórico e dados; notebooks melhorados em [engenharia-de-orcamento/notebooks](https://github.com/rafaeldjsm/engenharia-de-orcamento/tree/main/notebooks) |
| `Geometria_Estradas/` | Tratriz e trajetórias de veículos | Original histórico; módulo melhorado em `melhorados/` |
| `TERRAPLENAGEM/` | Visualização de MDT em TIN | Original histórico; cálculo de volumes em `melhorados/` |
| `Mec_Flu/` | Regime de escoamento (número de Reynolds) | Original histórico; módulo melhorado em `melhorados/` |
| `Curvas_S.ipynb` | Curvas S de custos (trapézio, normal, logística) | Original histórico; módulo melhorado em `melhorados/` |
| `melhorados/` | Módulos Python documentados, vetorizados e testados, reimplementando as ideias dos originais com correções declaradas | Versão recomendada para uso e estudo |

## Como usar os módulos melhorados

```bash
python3 melhorados/avaliacao-orcamento/teste_avaliacao_orcamento.py
python3 melhorados/estradas-fluidos-terraplenagem/executar_testes.py
```

Cada módulo é função pura, sem estado global nem widgets, com docstrings e
type hints em português. Os índices em `melhorados/*/INDICE.md` declaram, por
arquivo original, o que foi mantido como histórico, o que foi referenciado
para o trabalho consolidado e o que foi reimplementado, com as correções.

## Limites

Formulações como nos originais (NBR 8800:2008, NBR 14762:2010, NBR 6123
citada); conferir as normas vigentes antes de uso real. Nada aqui substitui
projeto de engenharia. Dados SINAPI antigos nas pastas são registro histórico;
para orçamento atual, importar o pacote oficial vigente da Caixa na
ferramenta Engenharia de Orçamento.
