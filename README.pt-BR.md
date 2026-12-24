# zoyi_esp32_simulator

[English](README.md) | **Português**

Um ESP32-C3 que responde como um multímetro/osciloscópio ZOYI ZT-702S ou ZT-703S com o firmware
[OpenOSC](https://github.com/bve/OpenOSC). Serve para desenvolver e testar aplicativos sem ter o aparelho. A placa fica
avulsa, ligada só ao USB: **não a ligue ao multímetro**.

Projeto independente, sem vínculo com a ZOYI nem com o OpenOSC. O protocolo segue a documentação e o comportamento do
OpenOSC; o código é próprio.

## Por que existe

Para desenvolver e testar aplicativos que conversam com o OpenOSC **sem precisar do multímetro e sem pôr um em risco**. O
celular ou o computador se conecta à placa por rádio de verdade, então dá para testar o que um simulador só no PC não
mostra: pareamento com PIN, velocidade do Bluetooth, queda e reconexão. Os sinais são conhecidos e repetíveis, e as
falhas (atraso, silêncio, bloco cortado, conexão derrubada) são provocadas por comando. Ele nasceu para o
[zoyi_android_gui](https://github.com/edilsoncorrea/zoyi_android_gui), mas serve a qualquer cliente SCPI.

Não é um osciloscópio, não mede nada e não substitui o teste no aparelho real.

> **Estado:** o núcleo passa nos testes no PC e os dois modelos compilam. O 702S foi testado em um
> ESP32-C3 por Wi-Fi (cerca de 14 quadros por segundo) e por Bluetooth (cerca de 9), este também com o `zoyi_gui` 0.1.31
> no Windows. O 703S foi testado com o núcleo rodando no PC, por TCP, com o código do `zoyi_android_gui` e com o
> `zoyi_gui`; na placa, só foi compilado.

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

Teste da placa pela rede (só precisa do Python):

```
python test/link_test.py <endereço>
```

## Conectar

| | |
| --- | --- |
| Rede própria | `OpenOSC-SIM-xxxx`, endereço `192.168.4.1` |
| Rede da casa | Copie `include/secrets.example.h` para `include/secrets.h` (ignorado pelo Git) e preencha |
| WebSocket | `ws://<endereço>:5026/scpi` |
| TCP | `<endereço>:5025` |
| Bluetooth LE | `OpenOSC-SIM-xxxx`, Nordic UART Service, com PIN |

### Wi-Fi ou Bluetooth, um por vez

O C3 tem um só rádio. Com o Bluetooth ligado, o Wi-Fi da placa testada perdeu a maior parte dos pacotes, por isso só um
deles funciona. A partida é com Wi-Fi; para mudar:

- na compilação: `#define SIM_RADIO Bluetooth` em `include/secrets.h`;
- com a placa ligada: `SIM:RADIO BLE` ou `SIM:RADIO WIFI`. Ela reinicia e guarda a escolha até a próxima gravação.

### Gerador externo

O gerador do ZT702S só faz onda quadrada, e o simulador respeita isso. Para testar outras formas, há um gerador externo
simulado, ligado à entrada CH1. Cada toque no botão **BOOT** (GPIO9 para GND), com a placa funcionando, passa ao próximo
sinal, sem derrubar a conexão:

quadrada do aparelho → senoide → triângulo → rampa → trapézio → quadrada do aparelho

Com o gerador externo ligado (também por `SIM:GEN EXT`), o simulador informa `GEN=AWG`, e o `zoyi_gui` mostra forma,
amplitude e offset em volts na tela do gerador. Ele só lê isso ao conectar: use *Disconnect* e *Connect* uma vez.
`SIM:GEN INT` desliga. A placa lembra se o gerador externo estava ligado e recomeça pela senoide.

Há **uma sessão por vez**: a segunda é recusada (HTTP 409 no WebSocket). Páginas da web são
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

**Aproximado:** taxa de amostragem, faixas do multímetro, código de saúde da leitura e
a velocidade do aparelho. Não use o simulador para avaliar precisão nem desempenho.

## Comandos só do simulador

| Comando | Efeito |
| --- | --- |
| `SIM:INFO?` | Identifica o simulador |
| `SIM:RADIO WIFI`, `SIM:RADIO BLE` | Troca o rádio e reinicia a placa |
| `SIM:GEN EXT`, `SIM:GEN INT` | Liga ou desliga o gerador externo |
| `SIM:CHAN<n>:SHAP` | `GEN`, `SIN`, `SQU`, `TRI`, `RAMP`, `HALF`, `POS`, `TRAP`, `UART`, `CRSF`, `SBUS`, `DSH` (DShot), `MAVL` (MAVLink) ou `DC` |
| `SIM:CHAN<n>:FREQ`, `AMPL`, `OFFS`, `DUTY`, `NOIS`, `BAUD` | Ajustam o sinal (amplitude e ruído em volts de pico) |
| `SIM:DMM:VAL <v>`, `SIM:DMM:OVER ON` | Fixam a leitura ou forçam `OL` |
| `SIM:FAUL:DEL <ms>` | Atrasa cada resposta |
| `SIM:FAUL:SIL <n>` | Deixa as próximas `n` consultas sem resposta |
| `SIM:FAUL:TRUN <n>` | Corta pela metade os próximos `n` blocos |
| `SIM:FAUL:DROP <n>` | Derruba a conexão depois de `n` comandos |
| `SIM:FAUL:CLE` | Cancela as falhas |

O sinal `UART` transmite `ZOYI SIM\r\n` em 8N1, a 9600 bit/s se nada for mudado. `CRSF` (420 kbit/s) e `SBUS` (100 kbit/s, invertido)
levam 16 canais, os quatro primeiros em 1000, 1500, 2000 e 1250 µs. `DSH` manda o acelerador 1046 a 300 kbit/s, e `MAVL` um
HEARTBEAT a 57600 bit/s. `SIM:CHAN<n>:BAUD` muda a taxa de todos eles.

## Organização

- `lib/simcore`: a simulação, sem nada do ESP32. As diferenças entre os modelos ficam em `profile.hpp`.
- `src`: Wi-Fi, Bluetooth e a sessão única.
- `test/core_test.cpp`: um cliente que envia comandos e decodifica as respostas.

Licença MIT.
