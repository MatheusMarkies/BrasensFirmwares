# VibSensor 3.0 HAL — revisão de consumo e validação física

Atualizado em 22/10/2026. Horários abaixo em **America/Sao_Paulo (UTC−3)**; os logs brutos usam UTC.

O projeto original foi alterado, recompilado integralmente e gravado com verificação. A imagem operacional atual é a **candidate-06**, do sensor **1111B**, UID **1047383132343238002f004d**. Aquisição, temperatura, armazenamento, envio completo e confirmação do servidor foram observados fisicamente. A comparação de consumo de um ciclo completo entre o firmware original e o otimizado ainda não foi realizada nas mesmas condições de rede.

**Validação funcional concluída:** a sequência 2 começou às **17:54:04.476** e a seguinte às **18:09:03.168**, no mesmo boot da candidate-06, sem reset ou nova gravação entre os marcadores. Ambas foram entregues e confirmadas. O intervalo real no relógio do host foi **898,692 s**. O firmware agenda 900.000 ms na sua base RTC/LSI; a diferença observada foi de 1,308 s em relação aos 900 s nominais. A calibração absoluta dessa base de tempo não foi certificada.

## Imagem instalada e arquivos alterados

- Projeto: [VibSensor 3.0 HAL](<D:/BrasensFirmwares/VibSensor 3.0 HAL>).
- Imagem operacional: [sensor-v2-1111B-lowpower.hex](<D:/BrasensFirmwares/sensor-power-evidence-20261022/candidate-06/sensor-v2-1111B-lowpower.hex>).
- [ELF](<D:/BrasensFirmwares/sensor-power-evidence-20261022/candidate-06/sensor-v2-1111B-lowpower.elf>) SHA-256: `16696e608ce69d2661b84ca7d69f835967589a506a0087f1c75c8f2e41ba6a6c`.
- [Manifesto do build](<D:/BrasensFirmwares/sensor-power-evidence-20261022/candidate-06/sensor-v2-1111B-lowpower-full-build.json>) e [log de gravação/verificação](<D:/BrasensFirmwares/sensor-power-evidence-20261022/candidate06-program.log>). O campo `flashed: false` do manifesto descreve o build; a gravação posterior está comprovada no log separado.

Foram modificados quatro arquivos:

| Arquivo | Mudança final |
| --- | --- |
| [main.c](<D:/BrasensFirmwares/VibSensor 3.0 HAL/Core/Src/main.c>) | Limpa eventos de rádio fora das janelas válidas; usa STOP durante a estabilização do KX122 e a conversão de temperatura; coloca o acelerômetro em standby após guardar as amostras; usa SLEEP na espera do FIFO; acrescenta contexto ao log de retry. |
| [LORA.c](<D:/BrasensFirmwares/VibSensor 3.0 HAL/Core/Src/LORA.c>) | Reset com helper de baixo consumo e margem de um tick; verificação antecipada de versão. Na candidate-06, as duas esperas de CPU da transmissão passam pelo helper, que usa WFI quando não há evento de rádio pendente, preservando as operações SPI, os registradores, os períodos de polling e o timeout existentes. |
| [SensorPower.c](<D:/BrasensFirmwares/VibSensor 3.0 HAL/Core/Src/SensorPower.c>) | Desabilita retenção de debug em baixo consumo, habilita ULP e espera a referência interna estabilizar ao despertar. Conserva o SysTick quando HSI/SWS/HSIRDY estão corretos e trata despertares externos menores que o quantum do RTC. |
| [SensorPowerPolicy.h](<D:/BrasensFirmwares/VibSensor 3.0 HAL/Core/Inc/SensorPowerPolicy.h>) | Solicita fatias de STOP de até 130 ms, dentro do orçamento calculado para o watchdog existente. Prescaler e reload do IWDG foram mantidos. |

O diff completo contra o estado inicial está em [firmware-changes.patch](<D:/BrasensFirmwares/sensor-power-evidence-20261022/firmware-changes.patch>), com hashes e contagem de linhas em [firmware-changes.json](<D:/BrasensFirmwares/sensor-power-evidence-20261022/firmware-changes.json>).

A aquisição continua com **4096 XYZ de 16 bits e 3200 Hz nominais**, com os mesmos parâmetros de rádio, janelas de resposta, backoff e identidade. O KX122 tem sua configuração de buffer alterada em standby; a espera conservadora de 1306 ms ocorre após a última transição PC1 e termina com descarte dos dados de startup. A conversão de temperatura conserva a espera de 300 ms. O limite de 300 µs dos bursts de leitura do FIFO continua verificado pelo firmware. A taxa nominal configurada não equivale a uma calibração absoluta da base de tempo.

## Builds e testes

A candidate-06 recompilou **37 unidades**, com GCC 13.3 do CubeIDE, `-Os`, protocolo v2 e debug serial habilitado. Ocupa **57.684 bytes de Flash**, **3.424 bytes de RAM estática**, com **512 bytes de heap** e **2.560 bytes de stack** reservados; há **1.696 bytes** acima dessas reservas. O maior frame individual vinculado é `Sensor_SendPending`, com 864 bytes. O máximo dinâmico da stack e a soma das cadeias de chamadas não foram medidos.

Para reconstruir sem substituir o artefato já verificado:

```powershell
& 'C:\Python313\python.exe' 'C:\Users\Matheus Markies\Documents\ChatGPT\Analise de Vibração\multi-mainboard-implementation\build_firmware.py' sensor --capture-version 2 --sensor-code 1111B --lowpower 1 --sensor-debug 1 --output-dir 'D:\BrasensFirmwares\sensor-power-evidence-20261022\candidate-06-rebuild'
```

Há **105 grupos emulados aprovados**:

- **93 grupos** no [resumo da candidate-06](<D:/BrasensFirmwares/sensor-power-evidence-20261022/tests-candidate-06/summary.json>): energia/RTC/watchdog, agendamento, falhas e rollover, transporte, recibos, codec e transições dos sensores. Incluem fixtures de leitura do FIFO, abortos SPI, temperatura negativa e SOC.
- **12 comparações de transmissão LoRa** em [lora-tx-comparison/results.json](<D:/BrasensFirmwares/sensor-power-evidence-20261022/lora-tx-comparison/results.json>): os dois códigos produziram os mesmos bytes SPI/NSS, registradores, polling, retorno e tempo no modelo, incluindo timeout e despertares antecipados. O helper permite WFI quando não há evento de rádio pendente; conserva a espera ativa quando há evento para tratar.

Esses testes executam ARM Cortex-M0+ no Unicorn com periféricos simulados. A energia e a temporização física são verificações separadas. Os ELF em `tests-*`, `measurement-fixture` e `lora-tx-comparison` são fixtures, não imagens operacionais.

## Entregas físicas verificadas

As duas capturas abaixo pertencem ao mesmo UID 1111B e à sessão `00000001`. O backend registra o dispositivo técnico sem ativo vinculado (`asset_id = null`), condição aceita pelo serviço. Não foi necessário criar um ativo, mudar vínculos ou inserir medições manualmente.

| Evidência | Sequência 1 — candidate-05 | Sequência 2 — candidate-06 |
| --- | --- | --- |
| Amostras no banco | 4096 XYZ; 108/108 pacotes; 24.576 bytes | 4096 XYZ; 108/108 pacotes; 24.576 bytes |
| CRC32 recalculado | `214138538` | `491791314` |
| SHA-256 do payload | `a9a976c1a9b22def1cc4f1f7d19add5d6b8157bf0a53e279ed14a41c256361be` | `841fcbfff6167407615cffc0da9fa9147c0cd2b884d4365c8124a2e00e214e23` |
| Temperatura reportada | 26,6875 °C | 26,0625 °C |
| SOC reportado pelo MAX17048 | 0,03125% | 0,03125% |
| Recibo HTTP `committed` | 17:46:13.410 | 17:56:07.061 |
| Sensor: confirmação persistida | 17:46:13.604 | 17:56:07.254 |
| Cobertura independente no log USB | Parcial: 3260 XYZ visíveis, todos iguais ao banco | Completa: todos os 4096 XYZ reconstruídos, byte a byte iguais ao banco |

As presenças, o CRC, o SHA-256, o resumo D e o identificador do recibo conferem com o banco. `sensor_device.completed_sequence` chegou a 2. Para a sequência 2, o digest também foi recalculado diretamente de todos os XYZ do log USB, sem depender do payload SQL. O sensor registrou a confirmação 193 ms depois do recibo HTTP e voltou a STOP repetidamente com `error=0`.

Os valores de temperatura e SOC comprovam leitura e transporte, sem demonstrar calibração ou exatidão absoluta. O SOC muito baixo é o valor retornado pelo componente, não uma estimativa de autonomia feita neste relatório.

Evidências: [sequência 1](<D:/BrasensFirmwares/sensor-power-evidence-20261022/backend-capture-20261022T204941Z.json>), [sequência 2](<D:/BrasensFirmwares/sensor-power-evidence-20261022/capture-seq2-independent-readonly.json>), [sensor.log](<D:/BrasensFirmwares/sensor-power-evidence-20261022/server-on-complete/sensor.log>) e [bridge.log](<D:/BrasensFirmwares/sensor-power-evidence-20261022/server-on-complete/bridge.log>). O log do sensor informa sucesso da rotina de persistência, que usa journal e escrita FRAM verificada; essa coleta não fez uma leitura independente posterior da FRAM física.

A **sequência 3**, adquirida após o repouso, também passou na conferência: 108/108 pacotes, 4096 XYZ e 24.576 bytes reconstruídos do USB, todos iguais ao banco. CRC32 `2827437533`, SHA-256 `802f9728e4435dfaeb8edba1d7ae23eff1898b0c166294d95ea49ba6fade0808`, temperatura 26,25 °C. O recibo HTTP chegou às **18:11:05.878**, e o sensor registrou confirmação persistida às **18:11:06.069**. Os 30 relatórios de repouso seguintes têm erro zero. A consulta somente leitura posterior, às 20:51, ainda encontrou essa captura íntegra e mostrou `completed_sequence=13`, evidência adicional de continuidade da operação. [Conferência final da sequência 3](<D:/BrasensFirmwares/sensor-power-evidence-20261022/capture-seq3-final-readonly.json>).

## Fases do firmware e consumo

O [registro de fases](<D:/BrasensFirmwares/sensor-power-evidence-20261022/firmware-phases.json>) separa:

1. **Candidate-05**, ELF `7cd4344aea51096b8d1e174e310e7e0c515ad5d214158bf0f7c686de18898c88`: recebeu o fim da sequência 1 após o caminho ESP/backend voltar a funcionar. O início dessa aquisição não está inteiramente registrado nesta pasta.
2. **Candidate-06**, ELF `16696e608ce69d2661b84ca7d69f835967589a506a0087f1c75c8f2e41ba6a6c`: instalada e verificada antes do boot das 17:54:03.392, adquiriu e entregou a sequência 2. A sequência de boot imediatamente anterior ainda pertencia à candidate-05 e não constitui um ciclo natural de 15 minutos.

A medição usa INA226 com shunt físico de **0,1 Ω**, confirmado pelo usuário, aproximadamente 100 Hz e tensão de barramento próxima de 3,27 V. O passo nominal de corrente é de aproximadamente **25 µA** nessa configuração. A análise integra os timestamps do ESP por trapézios, conserva sinais negativos e picos, e explicita gaps, resets e limites das janelas.

As correntes baixas depois da confirmação mostram o comportamento em repouso com o caminho de comunicação disponível. **A queda observada ao ligar o ESP da ponte não pode ser atribuída somente ao firmware:** terminar a entrega também encerra as janelas longas de RX e as novas tentativas. Os ensaios anteriores com servidor indisponível e os posteriores com entrega saudável representam cargas de trabalho diferentes.

Não há ainda uma medição do **firmware original em um ciclo completo com a mesma rede saudável**, portanto este relatório não apresenta uma porcentagem global de economia nem extrapola autonomia. O relatório histórico da etapa 05 conserva as comparações controladas anteriores, inclusive o ensaio sem LoRa e a diferença de repouso abaixo de um LSB nominal: [relatório anterior completo](<C:/Users/Matheus Markies/Documents/ChatGPT/Analise de Vibração/firmware-verification/sensor-power-20261022/README.md>). Os trechos antigos que descrevem entrega bloqueada retratam o estado anterior à restauração da ponte; as duas entregas acima atualizam esse estado.

**Consumo absoluto do ciclo completo 2→3:** os marcadores de 17:54:04.476 e 18:09:03.168 delimitam o mesmo boot e a mesma imagem, com aquisição, entrega da sequência 2, confirmação persistida e repouso até a próxima aquisição. A [auditoria de energia](<D:/BrasensFirmwares/sensor-power-evidence-20261022/cycle-energy-audit.json>) confirmou amostras antes/depois das duas bordas, intervalo máximo de 10 ms entre leituras e nenhuma lacuna na janela.

| Grandeza integrada | Candidate-06, ciclo 2→3 |
| --- | ---: |
| Duração no relógio do host | 898,692 s |
| Duração coberta no relógio do ESP | 898,674 s |
| Amostras INA dentro da janela | 89.867 |
| Corrente média ponderada | 5,596 mA |
| Carga | 1,397 mAh |
| Energia | 16,431 J |
| Potência média ponderada | 18,284 mW |
| Tensão média de barramento | 3,274 V |

O trecho após o recibo e antes da próxima captura consumiu em média **0,221 mA**. A janela de entrega e espera pelo recibo concentrou **96,35% da energia** deste ciclo; essa parcela inclui MCU e periféricos, sem isolar eletricamente o rádio. Houve três tentativas sem resposta nas sequências 2 e 3, recuperadas automaticamente sem perda dos dados conferidos. O valor médio de um único ciclo depende dessas tentativas e não define uma autonomia garantida.

![Consumo medido no ciclo completo](<D:/BrasensFirmwares/sensor-power-evidence-20261022/candidate06-cycle.png>)

As 75 leituras negativas da janela foram mantidas; não houve remoção de picos. A diferença de 18 ms entre as durações do host e do ESP foi registrada. Esses números são a medição absoluta desta placa e desta condição, não uma economia calculada contra o firmware original. A [prévia gráfica anterior](<D:/BrasensFirmwares/sensor-power-evidence-20261022/candidate06-cycle-preview.png>) foi produzida em um recorte parcial e está separada da auditoria completa. Os critérios de integração e comparação estão em [cycle-evidence-criteria.md](<D:/BrasensFirmwares/sensor-power-evidence-20261022/cycle-evidence-criteria.md>).

## Preservação e recuperação

O estado inicial continua preservado em C:, sem mover ou substituir o projeto original:

- [Flash original, 65.536 bytes](<C:/Users/Matheus Markies/Documents/ChatGPT/Analise de Vibração/firmware-verification/sensor-power-20261022/flash-before.bin>), SHA-256 `b40b59c4093a05b3c05977de173f08afc8882365634c5a7f44674a131d546d50`.
- [Fontes anteriores](<C:/Users/Matheus Markies/Documents/ChatGPT/Analise de Vibração/firmware-verification/sensor-power-20261022/source-before>) e [hashes dos fontes](<C:/Users/Matheus Markies/Documents/ChatGPT/Analise de Vibração/firmware-verification/sensor-power-20261022/source-before-sha256.json>).
- [Registro anterior de execução](<C:/Users/Matheus Markies/Documents/ChatGPT/Analise de Vibração/firmware-verification/sensor-power-20261022/execution-result.json>), [imagem normal anterior candidate-05](<C:/Users/Matheus Markies/Documents/ChatGPT/Analise de Vibração/firmware-verification/sensor-power-20261022/candidate-05/sensor-v2-1111B-lowpower.hex>) e [LORA.c da etapa 05](<D:/BrasensFirmwares/sensor-power-evidence-20261022/LORA-candidate05.c>).

Esses artefatos permitem reconstruir ou restaurar a Flash interna da mesma placa, conferindo o UID antes da operação. A FRAM externa e seus journals não são incluídos no backup de Flash interna e não foram apagados neste trabalho. Um reset pode reiniciar o agendamento em RAM e provocar reenvio da captura pendente; intervalos com programação ou reset não entram na comparação de ciclos naturais.

## Reprodução da conferência somente leitura

Para renovar a conferência da sequência 3 já entregue:

```powershell
& 'C:\Python313\python.exe' 'D:\BrasensFirmwares\sensor-power-evidence-20261022\verify_capture_readonly.py' --sequence 3 --output 'D:\BrasensFirmwares\sensor-power-evidence-20261022\capture-seq3-independent-readonly.json'
```

O helper consulta o PostgreSQL em transação somente leitura, confere as 4096 amostras, bitmap de pacotes, CRC/SHA, resumo D e recibo, e correlaciona a confirmação do sensor. Ele não gera pacotes, não altera banco ou serviços e não acessa COM/ST-Link. Escreve apenas o relatório em D:.

O intervalo natural 2→3, sua energia e a entrega posterior ao repouso foram observados. A captura instrumental de 30 minutos terminou normalmente, com 180.011 leituras INA válidas e zero erros nas três portas; os arquivos brutos foram preservados. O consumo absoluto da candidate-06 continua separado de uma economia comparativa ainda não medida contra o original em rede saudável. A análise dos demais componentes, os seis ensaios locais anteriores, os limites do INA226 e as referências de datasheet estão no relatório histórico vinculado acima.
