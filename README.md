# VFC_Solver

O Desafio Valente Fazedor de Chuva consiste em "escolher um estado dentro da Federação e percorrer todos os municípios
que o compõe, segundo informações oficiais do IBGE ou estadual." [^1]

Para auxiliar o motociclista neste desafio, criei este programa, com o auxílio do Deep Seek, para resolver o Problema do
Caixeiro Viajante (TSP) utilizando rotas reais terrestres obtidas a partir do OpenStreetMap, via API OSRM, ou cálculo geodésico 
(linha reta). A ideia é encontrar a menor rota e a rota mais rápida visitando todos os pontos a visitar (prefeituras municipais),
iniciando sempre no primeiro ponto da lista.

Os diretórios contém a lista de pontos das prefeituras dos respectivos estados, bem como as rotas calculadas com estes pontos.
Os pontos foram obtidos pesquisando no Google Maps e podem estar desatualizados. Sugiro verificar os pontos antes de iniciar o roteiro. 
Caso encontre algum erro no arquivo CSV, por favor informe. Demais Estados serão adicionados com tempo. Se possui um arquivo CSV
com os pontos de um Estado e quiser adicionar ao repositório, me avisa.

Você pode, se desejar, quebrar a lista de pontos em listas menores e recalcular as rotas para dividir o desafio em partes. A consulta 
de distância e tempo via API OSRM é demorada, uma vez que há limites no número de consultas via API. Se precisar de resultados precisos e
de uma consulta mais rápida, considere configurar e rodar uma [instância local do OSRM](https://github.com/Project-OSRM/osrm-backend).

## Funcionalidades

- Leitura de pontos a partir de um arquivo CSV (latitude, longitude, descrição)
- Consulta de rotas reais entre pares de pontos usando a API pública do OSRM (ou fallback para cálculo geodésico)
- Construção de matrizes de distância e tempo
- Resolução otimizada do TSP com Google OR-Tools
- Geração de duas rotas:
    - Rota mais curta (menor distância em metros)
    - Rota mais rápida (menor tempo em segundos)
- Visualização interativa das rotas em mapa HTML (usando Folium)
- Exportação das rotas para arquivos GPX (compatível com GPS e aplicativos de navegação)
- Sistema de cache para evitar consultas repetidas à API
- Modo offline: cálculo geodésico quando a API não está disponível

## Requisitos

- Python 3.8 ou superior
- Bibliotecas: `pip install pandas numpy ortools folium gpxpy requests polyline geop` 

## Formato do Arquivo CSV de Entrada

O arquivo CSV deve conter as seguintes colunas exatamente com estes nomes (sem acentos ou cedilha):
| Coluna | Descrição | Exemplo |
| :--- | :--- | :--- |
| latitude  | Latitude em graus decimais            | -5.784374           |
| longitude | Longitude em graus decimais           | -35.207513          |
| descricao | Descrição do local (pode ter espaços) | Prefeitura de Natal |

Exemplo:
```
latitude,longitude,descricao
-5.784374,-35.207513,Prefeitura de Natal
-6.474867,-35.43553,Prefeitura de Nova Cruz
-6.091055,-35.208756,Prefeitura de Nísia Floresta
-6.702349,-36.945032,Prefeitura de Ouro Branco
-6.484956,-38.3127,Prefeitura de Paraná
```


## Como Usar

Execute o programa no terminal: `python vfc_solver.py`

O programa perguntará:

- Caminho do arquivo CSV – informe o caminho para o seu arquivo (ex: pontos.csv)
- Prefixo para arquivos de saída – nome base para os arquivos gerados (padrão: viagem)
- Usar API online do OSRM? (s/n) – digite s para usar rotas reais (requer internet) ou n para usar cálculo geodésico (linha reta, offline)

### Após a execução, o programa:

- Calcula as matrizes de distância e tempo
- Encontra a melhor ordem de visita para minimizar distância e tempo
- Gera dois mapas HTML interativos (rota_mais_curta_*.html e rota_mais_rapida_*.html)
- Gera dois arquivos GPX (viagem_menor_distancia.gpx e viagem_menor_tempo.gpx)

### Arquivos Gerados
| Tipo      | Nome (exemplo)                             | Descrição                                   |
|:----------|:-------------------------------------------|:--------------------------------------------|
| Mapa HTML | rota_rota_mais_curta_20250216_123456.html  | Visualização interativa da rota mais curta  |
| Mapa HTML | rota_rota_mais_rapida_20250216_123456.html | Visualização interativa da rota mais rápida |
| GPX       | viagem_menor_distancia.gpx                 | Rota mais curta no formato GPS              |
| GPX       | viagem_menor_tempo.gpx                     | Rota mais rápida no formato GPS             |


## Observações

- O modo online depende da disponibilidade do serviço público OSRM (router.project-osrm.org). Considere executar um servidor local para maior confiabilidade (veja dica ao final do programa).
- Para um número muito grande de pontos (> 20), o tempo de processamento pode aumentar significativamente devido ao número de pares a serem consultados.
- As velocidades consideradas para estimativa de tempo são baseadas nos dados da OSRM (que incluem limites de velocidade e tipo de via).


## Referências

[^1]: https://fazedoresdechuva.com/forums/node/299
