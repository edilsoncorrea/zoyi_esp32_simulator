# zoyi_esp32_simulator

*An ESP32-C3 that answers like a ZOYI ZT-702S or ZT-703S running OpenOSC, over Wi-Fi and Bluetooth LE, to develop
client apps without the instrument.*

Um ESP32-C3 que responde como um multímetro/osciloscópio ZOYI ZT-702S ou ZT-703S com o firmware
[OpenOSC](https://github.com/bve/OpenOSC). Serve para desenvolver e testar aplicativos sem ter o aparelho. A placa fica
avulsa, ligada só ao USB: **não a ligue ao multímetro**.

Projeto independente, sem vínculo com a ZOYI nem com o OpenOSC. O protocolo segue a documentação e o comportamento do
OpenOSC; o código é próprio.

> **Estado:** o núcleo passa nos testes no PC e os dois modelos compilam. Wi-Fi e Bluetooth ainda não foram testados em
> uma placa.

## Compilar e gravar

Um ambiente do PlatformIO por aparelho:

```
pio run -e c3_zt702s -t upload -t monitor
pio run -e c3_zt703s -t upload -t monitor
```

O console USB mostra o nome da rede, a senha, o endereço e o PIN do Bluetooth. A senha e o PIN são sorteados na primeira
partida e ficam gravados na placa.

Testes do núcleo no PC, sem placa (precisa de um GCC no PATH):

```
pio run -e native -t exec
```

## Conectar

| | |
| --- | --- |
| Rede própria | `OpenOSC-SIM-xxxx`, endereço `192.168.4.1` |
| Rede da casa | Copie `include/secrets.example.h` para `include/secrets.h` (ignorado pelo Git) e preencha |
| WebSocket | `ws://<endereço>:5026/scpi` |
| TCP | `<endereço>:5025` |
| Bluetooth LE | `OpenOSC-SIM-xxxx`, Nordic UART Service, com PIN |

Há **uma sessão por vez**, somando os três meios: a segunda é recusada (HTTP 409 no WebSocket). Páginas da web são
recusadas (403). O nome `openosc.local` ainda não é anunciado.

## O que é simulado

| | ZT-702S | ZT-703S |
| --- | --- | --- |
| Entradas | 1 | 2 |
| Gerador | Quadrada de 3 V | Várias formas, nível ajustável |
| Registro | até 524.288 pontos | até 524.288 pontos, divididos entre as entradas |

- **Osciloscópio:** escalas, posição, acoplamento, trigger de borda, Auto/Normal/Single, Roll, Auto Setup, medidas e as
  consultas `WAV:FRAM?`, `VIEW?`, `ENV?`, `PRE?`, `DATA?` e `MEAS?`. As ondas são calculadas durante o envio; a mesma
  captura sempre devolve os mesmos pontos.
- **Multímetro:** 13 funções, faixas, HOLD, REL, estatísticas e frequência.
- **Gerador:** ligado à entrada 1. Desligado, a entrada recebe a referência de 1 kHz.

**Ainda não:** FFT, Bode, decodificador do aparelho, calibração, menus e captura da tela. `SYST:CAP?` não os anuncia.
Os outros tipos de trigger são aceitos, mas funcionam como borda.

**Aproximado:** taxa de amostragem, faixas do multímetro, código de saúde da leitura, formas HALF e POS (saem como seno) e
a velocidade do aparelho. Não use o simulador para avaliar precisão nem desempenho.

## Comandos só do simulador

| Comando | Efeito |
| --- | --- |
| `SIM:INFO?` | Identifica o simulador |
| `SIM:CHAN<n>:SHAP` | `GEN`, `SIN`, `SQU`, `TRI`, `RAMP`, `UART` ou `DC` |
| `SIM:CHAN<n>:FREQ`, `AMPL`, `OFFS`, `DUTY`, `NOIS`, `BAUD` | Ajustam o sinal (amplitude e ruído em volts de pico) |
| `SIM:DMM:VAL <v>`, `SIM:DMM:OVER ON` | Fixam a leitura ou forçam `OL` |
| `SIM:FAUL:DEL <ms>` | Atrasa cada resposta |
| `SIM:FAUL:SIL <n>` | Deixa as próximas `n` consultas sem resposta |
| `SIM:FAUL:TRUN <n>` | Corta pela metade os próximos `n` blocos |
| `SIM:FAUL:DROP <n>` | Derruba a conexão depois de `n` comandos |
| `SIM:FAUL:CLE` | Cancela as falhas |

O sinal `UART` transmite `ZOYI SIM\r\n` em 8N1, a 9600 bit/s se nada for mudado.

## Organização

- `lib/simcore`: a simulação, sem nada do ESP32. As diferenças entre os modelos ficam em `profile.hpp`.
- `src`: Wi-Fi, Bluetooth e a sessão única.
- `test/core_test.cpp`: um cliente que envia comandos e decodifica as respostas.

Licença MIT.
