# Cortina persiana smart

Automação de cortina persiana com corrente de bolinhas, usando ESP32, ponte H BTS7960 e um motor DC de 12V. O controle é feito pelo app Blynk e pela Alexa (via Sinric Pro).

O projeto não usa encoder nem fim de curso: a posição é estimada pelo tempo de movimento, com os limites calibrados pelo app.

## Recursos

- Abrir, fechar, parar e alternar pelo Blynk
- Abrir, fechar e ir para uma porcentagem pela Alexa
- Calibração dos limites pelo app, sem regravar o código
- Posição gravada na memória a cada 2 s durante o movimento, para sobreviver à falta de energia
- Partida suave e pausa antes de inverter o sentido
- Parada por segurança se a conexão usada no comando cair
- Botões físicos opcionais

## Componentes

| Item | Observação |
|---|---|
| ESP32 (ESP32 Dev Module) | |
| HW-039 / BTS7960 | Ponte H do motor |
| Motor JGB37-520, 12V, 7 RPM | 2 fios, sem encoder |
| Fonte 12V / 3A | Com fusível de 3A na saída |
| Step-down LM2596 | Ajustado para 5,0V, alimenta o ESP32 |
| 2 botões | Opcionais |

As peças impressas em 3D ainda não estão neste repositório.

## Ligação

![Esquema de montagem](docs/esquema.png)

| ESP32 | Destino |
|---|---|
| GPIO25 | RPWM (abrir) |
| GPIO26 | LPWM (fechar) |
| GPIO27 | R_EN e L_EN |
| 3V3 | VCC do HW-039 (veja a nota 2 do esquema) |
| GND | GND do HW-039 |
| GPIO32 / GPIO33 | Botões ABRIR / FECHAR para o GND (opcionais) |

> **Cuidados**
> - Confira a polaridade do step-down antes de ligar: invertida, ela queima o módulo.
> - Ajuste a saída para 5,0V **antes** de conectar o ESP32.
> - Ao gravar por USB, desligue os 12V e solte o fio de 5V/VIN.

## Instalação

1. No Arduino IDE, instale o pacote de placas **esp32** (Espressif), versão 3.x.
2. Instale as bibliotecas **Blynk**, **SinricPro**, **ArduinoJson** e **WebSockets**.
3. Na pasta `cortina_blynk`, copie `segredos.example.h` para `segredos.h` e preencha com os seus dados:

   ```bash
   cp cortina_blynk/segredos.example.h cortina_blynk/segredos.h
   ```

4. Abra `cortina_blynk/cortina_blynk.ino`, selecione **ESP32 Dev Module** e carregue. Se aparecer "Sketch too big", use **Partition Scheme → Huge APP**.

O `segredos.h` está no `.gitignore`. Nunca publique esse arquivo.

Para testar só a ligação do motor, sem Wi-Fi, use `teste_motor/teste_motor.ino`: ele faz 3 ciclos curtos de abrir e fechar. Rode com a corrente fora da polia.

## Configuração do Blynk

Crie os datastreams virtuais abaixo. V0 a V3 e V5 a V7 são `Integer` de 0 a 1, com botão no modo **Push**.

| Pino | Função |
|---|---|
| V0 | ABRIR |
| V1 | FECHAR |
| V2 | PARAR |
| V3 | ALTERNAR |
| V4 | Mensagens (`String`, widget Terminal) |
| V5 | CALIBRAR (entra e sai) |
| V6 | SALVAR ABERTA |
| V7 | SALVAR FECHADA |

## Calibração

Fique ao lado da cortina: durante a calibração o motor não conhece o fim do curso.

1. Toque em **CALIBRAR**.
2. Segure **ABRIR** ou **FECHAR** para mover e solte para parar. Cada aperto move no máximo 15 s.
3. Leve até o ponto fechado e toque em **SALVAR FECHADA**.
4. Leve até o ponto aberto e toque em **SALVAR ABERTA**.
5. Volte até o ponto fechado e toque em **SALVAR FECHADA**.
6. Toque em **CALIBRAR** para gravar e sair.

Recalibre sempre que trocar a polia, o motor ou a fonte. Para corrigir só a posição, entre na calibração, leve até um dos limites, salve e saia.

## Alexa

1. No [Sinric Pro](https://portal.sinric.pro), crie um dispositivo do tipo **Blinds**.
2. Copie o App Key, o App Secret e o Device ID para o `segredos.h`.
3. No app Alexa, ative a skill **Sinric Pro** e peça "Alexa, procurar dispositivos".

0% é fechada e 100% é aberta. A Alexa só move a cortina depois de calibrada. Para compilar sem ela, use `USAR_ALEXA 0` no código.

## LED do ESP32 (GPIO2)

| LED | Significado |
|---|---|
| Aceso por 1,5 s | Ponto salvo |
| Piscando rápido | Calibrando |
| Piscando devagar | Sem calibração ou posição desconhecida |

## Limitações

- A posição é estimada. Se a corrente escorregar ou travar, a referência se perde e é preciso corrigi-la.
- Não há detecção de obstáculo nem de motor travado.
- Uma queda de energia durante o movimento pode causar até 2 s de erro.

## Licença

[MIT](LICENSE)
