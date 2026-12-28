# Testes preliminares: não usar na análise

Execuções de validação feitas em 27/12/2026, antes do lote completo, com uma repetição por condição.
Os dados do artigo estão em `../resultados/`. O histórico das correções está na seção 7 do
`../PROTOCOLO.md`.

| Pasta | Conteúdo | Situação |
|---|---|---|
| `resultados_teste_antes_correcao/` | primeiro teste 4.3, interrompido na 8ª de 12 execuções | **inválida**: na montagem antiga, o drone 5 caiu antes do cronômetro (APF, cen. 1) |
| `resultados_teste/` | teste 4.3 refeito, 12 execuções | montagem corrigida; anterior à correção da telemetria perdida |
| `resultados_teste_vento/` | APF e híbrido nos cenários 2 e 4 | igual à anterior |
| `resultados_teste_correcao2/` | Virtual Structure e Consensus no cenário 1 | código final do lote |

O campo `sucesso` do `resumo.json` e do `progresso.csv` significa só que a missão foi concluída, mesmo
com drones caídos.
