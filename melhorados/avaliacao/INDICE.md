# Avaliação de imóveis — módulo melhorado

Ross-Heidecke é avaliação, não orçamento: fica neste repositório.
Os módulos de orçamento (curva ABC, curvas S, inflação de insumos)
moram no repositório engenharia-de-orcamento, pasta `python/`.

| Arquivo | Origem | O que entrega |
|---|---|---|
| `ross_heidecke.py` | `Avaliacao de Imoveis/Depreciacao_ross_heidecke.ipynb`, `idade_ref.csv` | `kr`/`kh`/`krh`, método evolutivo completo, tabela de idade referencial e tabela `krh` vetorizada |
| `teste_ross_heidecke.py` | — | Confere contra os outputs salvos do notebook original: `python3 teste_ross_heidecke.py` |

RegLin consolidado vive no repositório reglin-avaliacao, só referenciado.
