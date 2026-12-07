# Simulação e missão do Projeto 1 (quadrado)

Autoria e declaração de uso de IA estão no README da raiz do repositório.

É a simulação do quadrado que o grupo fez em 04/12, completada com falhas, ruído e o resumo dos erros do P1, e a
mesma missão ligada ao drone real pelo app de `android_app/`. A aplicação principal dos dois projetos é a estação
(`drone_system/`). Esta pasta é a referência da simulação, a ferramenta para testar o app com o drone e a reserva
para o voo do quadrado.

A missão é a função `run_mission` de `drone_sim.py`, e ela voa igual no simulador e no drone de verdade: lê posição e
velocidade, manda velocidade e chama os ganchos de decolagem, pouso e problema do drone. O `SimulatedDrone` e o
`DjiDrone` (em `ponte.py`) têm os mesmos métodos, então o código que passou na simulação é o mesmo que voa.

## Simulação

É só software, nenhum comando vai para o drone. O relógio é o do simulador, com passo de 0,1 s, e roda mais rápido
que o tempo real, então estes resultados são de simulação e ficam em `results/`, separados dos de voo real em
`voos/`, como pede o P06.

### Como rodar

    pip install matplotlib
    python drone_sim.py --config config.json --out results/nominal.csv
    python plot_trajectory.py results/nominal.csv --save results/nominal.png

Cada execução grava o log em CSV, uma linha por ciclo de 10 Hz, e um resumo `<nome>_summary.json` com os erros que
o enunciado pede para o Projeto 1 e os critérios do T01. As colunas `x_m`, `y_m` e `z_m` são o que a missão lê, com
ruído quando ele está ligado, e `x_ref_m`, `y_ref_m` e `z_ref_m` são a posição verdadeira do simulador, que é a
referência dos erros.

### Cenários

| Config | O que testa | Resultado em `results/` |
|---|---|---|
| `config.json` | missão nominal | 60 s em A, B, C e D sem reinício, 268,5 s de missão, toque a 0,03 m/s |
| `config_disturbance.json` | empurrão de 0,4 m aos 100 s, no meio dos 60 s em B | a contagem zera, o drone volta e B fecha em 91,0 s |
| `config_failsafe.json` | empurrão de 0,8 m aos 100 s, para fora do volume | estado FAILSAFE e pouso no lugar, a 2,3 m de A |
| `config_noise.json` | ruído de 2 cm na posição e de 2 cm/s na velocidade lidas, semente 1 | completa sem reinício |

### Ruído da telemetria e o T01

Rodando com ruído maior, com o mesmo desvio na posição e na velocidade e as sementes 1, 2 e 3:

| Desvio | Resultado |
|---|---|
| 2 cm | os quatro vértices fecham, com no máximo um reinício |
| 2,5 cm | fecha, mas um vértice chega a levar 623 s |
| 3 cm | nenhum vértice fecha em 20 min |

Quem derruba a contagem é o limite de velocidade vertical de 0,1 m/s. Com 3 cm ele falhou 186 vezes em HOLD, contra
12 da faixa de altura. Por isso o ruído da altura e da velocidade vertical lidas no drone é o número mais importante
a medir, e se ele passar de 2 cm a saída é filtrar a leitura (a média móvel da Estimação, no nível n) antes de
comparar com o T01, sem mexer nas tolerâncias.

### Simplificações

- ponto material, sem atitude, vento ou efeito solo
- a velocidade pedida chega um ciclo depois (100 ms, perto dos 120 ms de latência que a DJI informa) e muda com
  aceleração limitada
- o empurrão é um deslocamento instantâneo
- decolagem e pouso usam o mesmo controle de velocidade, e no drone vão ser as chamadas de decolagem e pouso do SDK

### O que mudou da versão de 04/12

- O lado do quadrado: o `config.json` estava com 1,8 m e a validação aceitava de 1,5 a 1,8 m, mas o P02 fixa
  A=(0; 0; 1,80), B=(1,50; 0; 1,80), C=(1,50; 1,50; 1,80) e D=(0; 1,50; 1,80). Agora outro valor dá erro.
- Os limites de pairado e de pouso suave saíram do meio do código e foram para o `Config`, com os valores do T01.
- O drone virou a classe `SimulatedDrone`. A missão só lê posição e velocidade e manda velocidade, que é a mesma
  conversa que ela vai ter com o adaptador DJI.
- Latência, ruído com semente e empurrões configuráveis.
- Estado FAILSAFE quando o drone sai do volume, com pouso no lugar.
- O reinício da contagem aparece uma vez por reinício, e não a cada ciclo fora da tolerância.
- Resumo em JSON com erro de altura, de trajetória e de fechamento, tempo e reinícios por vértice e velocidade no
  toque.
- Gráfico com o quadrado do P02, o círculo de 0,30 m em cada vértice, a faixa de altura e os pontos de reinício.
- A missão saiu do `main()` para a função `run_mission`, que recebe o drone. Os quatro cenários deram exatamente os
  mesmos CSV e resumos depois da mudança.

## No drone de verdade

| Arquivo | Para que serve |
|---|---|
| `ponte.py` | cliente do app da ponte e a classe `DjiDrone`, com os mesmos métodos do `SimulatedDrone` |
| `teste_ponte.py` | os testes antes da missão, um de cada vez: `ler`, `foto`, `eixos` e `pairar` |
| `voo_real.py` | a missão no drone |
| `ponte_djibridge.py` | o lado do notebook do app djibridge, com os mesmos métodos do cliente de `ponte.py` |
| `app_falso.py` | imita os dois apps no próprio notebook, para testar tudo isso sem celular e sem drone |

Com o djibridge, que é o padrão, o notebook espera o celular na porta 5000:

    python teste_ponte.py ler
    python teste_ponte.py eixos
    python teste_ponte.py pairar
    python voo_real.py

Com o app reserva ponte-dji-g08, que fica no repositório ReisHugo123/psi3442-p2-grupo08, cada comando leva `--app ponte --ip <IP do celular>`, por exemplo
`python voo_real.py --app ponte --ip <IP do celular>`.

A ordem importa: a missão só voa depois de o teste de eixos dar EIXOS OK e de o `pairar` medir o ruído da altura e
da velocidade vertical, que é o número que decide se o T01 fecha sem filtro (seção do ruído acima). O `pairar` e o
`voo_real.py` gravam o log em `voos/`, no mesmo formato da simulação, então o `plot_trajectory.py` serve para os dois.

O que muda no drone de verdade:

- A decolagem é a automática da DJI, que para perto de 1,2 m. Antes dela a missão confere bateria (mínimo de 40 %),
  conexão e altura lida no chão, e zera o deslocamento com o drone parado. Depois que ele estabiliza, a missão liga o
  virtual stick e sobe até 1,80 m com o próprio controlador.
- O pouso é o automático da DJI, no ponto onde o drone está. A velocidade do toque é a maior velocidade vertical
  nos últimos 0,3 m da descida, porque a DJI só avisa que pousou quando os motores param.
- Bateria abaixo de 20 %, telemetria parada por mais de 1 s ou um valor faltando levam ao FAILSAFE, com pouso no
  lugar.
- Conexão perdida, telemetria parada por mais de 3 s ou virtual stick desligado pelo piloto encerram a missão sem
  mandar mais nada, e a mensagem diz o que o piloto faz em cada app. O resumo sai com `final_state` ABORTED e o
  motivo.
- Ctrl+C no notebook desliga o virtual stick no ponte-dji-g08 e liga a emergência no djibridge, em que o drone paira
  e o app para de aceitar comando. Com o djibridge, o Ctrl+C vem antes da pausa no controle (README da raiz).

## Testando sem o drone

    python app_falso.py
    python teste_ponte.py eixos
    python voo_real.py

O app falso voa o ponto material do simulador em tempo real, virado 30 graus para o leste do norte, então a conversão
entre os referenciais é exercitada de verdade. Por padrão ele imita o djibridge: conecta no notebook em
127.0.0.1:5000, tentando de segundo em segundo, e repassa a velocidade sem limite, como o app, então os limites do
notebook também são exercitados. Com `--protocolo ponte` ele imita o ponte-dji-g08 e espera o notebook na porta 8765:

    python app_falso.py --protocolo ponte
    python teste_ponte.py --app ponte --ip 127.0.0.1 eixos

Ele lê os eixos do mesmo jeito que a ponte supõe, então não substitui o teste de eixos no drone. Com
`--eixos trocados` dá para ver o que esse teste mostra quando os eixos estão errados. Como ele fala pelo loopback, os
logs dessas rodadas saem com `environment` igual a `fake app, no aircraft`, e só um celular de verdade gera
`real flight`.

