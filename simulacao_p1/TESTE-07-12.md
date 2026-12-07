# Teste de integração com o drone, 07/12

Ainda não é a missão. O objetivo é sair da aula sabendo se a ponte conversa com o drone do laboratório e com os
números reais que faltam para fechar o T01.

## Qual app e qual notebook

| Plano | App | Notebook | No notebook |
|---|---|---|---|
| A | djibridge, com o APK que já está no grupo | o do Giovanni, que já recebe o celular | a estação, e o `teste_ponte.py` para as medidas |
| B | ponte-dji-g08, o app reserva do Hugo | qualquer um | `python teste_ponte.py --app ponte --ip <IP da tela> ler` |
| C | exemplo da DJI | nenhum | seção no fim |

No djibridge quem conecta é o celular, e o notebook do Hugo não recebe essa conexão: o firewall do Windows bloqueia o
Python, e o mesmo vale para o `EstacaoDrone.exe`, porque liberar pede administrador. Por isso o plano A roda no
notebook do Giovanni, que já testou a estação com o app em 06/12. A estação e o `teste_ponte.py` usam a mesma porta
5000, então um de cada vez: fechar um antes de abrir o outro. O `teste_ponte.py` só precisa de Python 3 e da pasta
`simulacao_p1/`, sem biblioteca extra. O plano B roda em qualquer notebook, porque nele quem conecta é o notebook, mas
depende da App Key no secret e do APK compilado (README do repositório ReisHugo123/psi3442-p2-grupo08, onde ele fica).

## Antes da aula

1. Instalar o djibridge e abrir uma vez com internet, para registrar no SDK.
2. No notebook do plano A, sem drone: `python teste_ponte.py ler`, e no app o IP que o script mostra e a porta 5000.
   O esperado é a telemetria chegando, com `connected` False porque o drone não está ligado.
3. Levar o celular com o app, o cabo USB do controle para o celular e o notebook com este repositório e a estação.

## Na aula

1. **Controle:** RC-N2 ou RC-N3, sem tela, com o celular preso nele. Se for o DJI RC 2, com tela, o SDK não roda
   nele e é preciso falar com o professor antes de tudo.
2. Anotar o firmware do drone e do controle e conferir na nota de versão do SDK.
3. Com o DJI Fly fechado, ligar o controle no celular e abrir o app.
4. `teste_ponte.py ler` com o drone no chão. Anotar se a altura vem ou fica nula sem GPS, o desvio de cada campo
   com o drone parado e o maior intervalo entre duas mensagens. A estação aborta com telemetria mais velha que 0,5 s,
   então intervalos acima disso no Wi-Fi da sala derrubam a missão dela.
5. `teste_ponte.py foto`, para ver se a câmera chega no notebook (base do Projeto 2).
6. **Se o professor deixar voar**, sempre com alguém no controle pronto para a pausa e outra pessoa no notebook:
   - **Com o djibridge, para parar: primeiro Ctrl+C no `teste_ponte.py` (ou o botão de emergência da estação),
     depois a pausa no controle.** O app religa o virtual stick a cada comando do notebook, então a pausa sozinha não
     segura o drone enquanto a missão manda.
   - `teste_ponte.py eixos`, e só seguir com EIXOS OK. Se o drone for para o lado errado, parar na hora.
   - `teste_ponte.py pairar` por 60 s, anotando o desvio da altura e da velocidade vertical e o maior trecho
     dentro do T01. É isso que diz se o T01 fecha sem filtro (ver o README da missão).
   - filmar o pouso ao lado de uma trena, para comparar com a velocidade de toque que o teste calcula
   - ver se o drone segura a posição no piso da sala
7. Anotar tudo com a hora, porque vira evidência de teste sem missão no relatório. Os logs do `pairar` ficam em
   `voos/`.

## Plano C: o exemplo da DJI

Para não perder a aula se nenhum dos dois apps funcionar: o app de exemplo da DJI lê os mesmos valores na tela
*Key Values* e tem uma tela de virtual stick. Ele precisa de outra App Key, cadastrada com o pacote
`com.dji.sampleV5.aircraft`, e de compilar `SampleCode-V5/android-sdk-v5-as` do repositório
github.com/dji-sdk/Mobile-SDK-Android-V5 (versão 5.21.0) no Android Studio, com a chave em `AIRCRAFT_API_KEY` no
`gradle.properties`. Vale anotar a mensagem de erro que o app mostrou.

## Depois

Com EIXOS OK e os números do `pairar`, o próximo passo é o quadrado inteiro, pela estação ou pelo `voo_real.py`.
