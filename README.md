# PSI3442, segunda prova, grupo 08

Hugo dos Reis (NUSP 12544308), Matheus Rafael de Souza (NUSP 13684658) e Giovanni Antonio Silva de Oliveira
(NUSP 14575064).
Usamos IA como apoio no código e no relatório e entendemos cada trecho deles. O registro está na seção 12 do
relatório e nos `LOG_IA.md` da estação e do app.

Projeto 1 (quadrado) e Projeto 2 (balões) com o DJI Mini 4 Pro, em duas camadas: a missão roda em Python no notebook
e um app Android com o Mobile SDK v5 da DJI faz a ponte até o drone.

```
notebook (drone_system/)  <-- Wi-Fi, TCP porta 5000 -->  celular com o app (android_app/)  <-- USB -->  controle RC-N2/N3  <-- rádio -->  drone
```

O relatório, com a arquitetura, a integração com a DJI, os resultados, a matriz de rastreabilidade e o uso de IA,
está em [`RELATORIO.md`](RELATORIO.md).

| Pasta | O que tem |
|---|---|
| `drone_system/` | a estação: aplicação de missão com interface gráfica para os dois projetos, supervisão, logs e testes automáticos. Instalação e execução no [`README`](drone_system/README.md) dela, e o protocolo com o app em [`docs/ANDROID_BRIDGE_PROTOCOL.md`](drone_system/docs/ANDROID_BRIDGE_PROTOCOL.md) |
| `android_app/` | o app de ponte (Kotlin, MSDK 5.21.0), aberto no Android Studio |
| `modelo/` | o modelo SysML 2.0 (níveis 0 e 1, estados e requisitos), o projeto exportado do SysON e as vistas em PNG |
| `simulacao_p1/` | a simulação do quadrado de 04/12, com falhas e ruído, e a mesma missão ligada ao drone pelo app, com os testes de integração (ler, foto, eixos, pairar) e um app falso para testar sem drone |
| `evidencias/` | os registros dos testes, separados por data e ambiente |

## Segurança no voo

- **Para tirar o drone da missão: primeiro o botão de emergência da estação (ou Ctrl+C na `simulacao_p1/`), depois a
  pausa no controle.** O app religa o virtual stick a cada comando de velocidade que chega do notebook, então a pausa
  sozinha não segura o drone enquanto o notebook está comandando.
- O app não limita velocidade. Os limites ficam no notebook: `drone_system/config/system.yaml` na estação, e
  `simulacao_p1/ponte_djibridge.py` na simulação ligada ao drone.
- Failsafe do controle configurado para pairar ou pousar, nunca para voltar por GNSS.

## Rede

Quem abre a conexão é o celular, na porta 5000 do notebook. Então o Windows do notebook tem que deixar o Python (ou o
executável da estação) receber conexão, e na primeira vez o firewall pergunta. Permitir pede administrador: um
notebook sem essa permissão não recebe o celular. Rede de universidade costuma bloquear conexão entre aparelhos, e o
jeito mais seguro é ligar o roteador do celular ou do notebook e conectar o outro nele.
