// PSI3442 - Projeto de Sistemas Embarcados, segunda prova (modelo entregue em 27/11/2026)
// Grupo 08: Hugo dos Reis (NUSP 12544308), Matheus Rafael de Souza (NUSP 13684658) e
// Giovanni Antonio Silva de Oliveira (NUSP 14575064)
// Usamos IA (Claude, da Anthropic) como apoio na escrita deste modelo e entendemos cada elemento dele.

package 'Grupo 08 P2' {
    doc /* PSI3442, segunda prova (enunciado v2.5 de 15/11/2026). Grupo 08: Matheus, Hugo e Giovanni.
           Entrega intermediária de 27/11/2026: requisitos, nível 0, nível 1 e os estados da missão, para os dois
           projetos (Projeto 1, o quadrado de familiarização, e Projeto 2, os balões) com o DJI Mini 4 Pro. */

    // ================= Requisitos (enunciado v2.5) =================

    requirement <P01> 'Decolagem até 1,80 m' {
        doc /* Decolar na vertical a partir do ponto inicial e atingir 1,80 m em relação ao piso, medidos sempre no
               mesmo ponto de referência da aeronave. */
    }
    requirement <P02> 'Quadrado de 1,50 m' {
        doc /* Percorrer o quadrado A=(0;0;1,80), B=(1,50;0;1,80), C=(1,50;1,50;1,80), D=(0;1,50;1,80), em metros, com
               A acima do ponto inicial e a altura mantida em 1,80 m. */
    }
    requirement <P03> 'Permanência de 60 s nos vértices' {
        doc /* Pairar pelo menos 60 s contínuos em A, B, C e D, nessa sequência, e voltar a A sem segunda espera. */
    }
    requirement <P04> 'Retorno e pouso suave' {
        doc /* Voltar ao ponto inicial e pousar com velocidade vertical controlada, com o pouso comprovado por telemetria. */
    }
    requirement <P05> 'Tolerâncias declaradas antes dos testes' {
        doc /* Tolerâncias de posição e altura, velocidade de pairado e velocidade no toque definidas e aprovadas antes
               dos testes, registradas ao longo do tempo. A contagem de permanência reinicia se forem excedidas. */
    }
    requirement <P06> 'Modelo, implementação e evidências do Projeto 1' {
        doc /* Modelo SysML 2.0 nos níveis 0, 1 e n, implementação executável, configuração da trajetória, logs e
               evidências em voo real, com os estados de decolagem, deslocamento, permanência, retorno, pouso e falha. */
    }
    requirement <R01> 'Configuração por arquivo' {
        doc /* Cores-alvo, limites de tempo, condições iniciais e parâmetros da missão lidos de um arquivo documentado. */
    }
    requirement <R02> 'Percepção dos balões' {
        doc /* Detectar e classificar balões nas imagens da câmera do drone durante o voo real. */
    }
    requirement <R03> 'Autonomia' {
        doc /* Buscar, escolher o alvo, aproximar, confirmar, afastar e seguir para o próximo até concluir ou abortar.
               O operador só inicia e interrompe. */
    }
    requirement <R04> 'Distância e permanência' {
        doc /* Balão concluído só depois de 60 s contínuos com 0 < d <= 0,05 m entre a bexiga e o envelope do drone,
               hélices incluídas, sem colisão. A contagem reinicia ao sair da faixa e não há contagem duplicada. */
    }
    requirement <R05> 'Estimação da distância' {
        doc /* Estimar a distância com as observações disponíveis e justificar a incerteza. A medição de referência
               serve só para avaliar e não entra no algoritmo. */
    }
    requirement <R06> 'Restrições de afastamento' {
        doc /* Evitar paredes, teto, piso, mobiliário e bexigas não selecionadas, com margens definidas antes. */
    }
    requirement <R07> 'Tratamento de falhas' {
        doc /* Tratar ausência de alvos, perda de detecção, estimativa inválida, tempo excedido, perda de comunicação e
               bateria insuficiente, com estados de espera, recuperação e término seguro. Sem retorno por GNSS. */
    }
    requirement <R08> 'Observabilidade' {
        doc /* Mostrar estado da missão, alvo atual, distância estimada, tempo, eventos e falhas num painel, com logs
               exportáveis. */
    }
    requirement <R09> 'Reprodutibilidade' {
        doc /* Execução documentada em outro computador, com dependências, versões, parâmetros e sementes. */
    }
    requirement <T01> 'Critérios de aceitação do Projeto 1 (proposta para P05)' {
        doc /* Altura 1,80 m +/- 0,10 m, posição horizontal no vértice +/- 0,30 m, pairado com velocidade horizontal
               <= 0,2 m/s e vertical <= 0,1 m/s, toque com velocidade vertical <= 0,5 m/s. A submeter aos docentes. */
    }

    // ================= Itens que fluem =================

    item def 'Configuração e comandos' {
        doc /* Arquivo de configuração da missão (R01) e os comandos de iniciar e interromper (R03). */
    }
    item def 'Painel e logs' {
        doc /* Estado da missão, alvo, distância, tempo, eventos e falhas na tela, e logs exportáveis (R08). */
    }
    item def 'Parâmetros e comandos';
    item def 'Estado da missão e alarmes';
    item def 'Comandos de voo' {
        doc /* Comandos de velocidade e de decolagem e pouso, pelo Mobile SDK. */
    }
    item def 'Vídeo e telemetria' {
        doc /* Vídeo da câmera e estado da aeronave (atitude, velocidade, altura, bateria), pelo enlace DJI. */
    }
    item def 'Bateria carregada';
    item def 'Cena visual' {
        doc /* Balões, cores não alvo, obstáculos, piso e iluminação da sala. */
    }
    item def 'Empuxo e movimento';
    item def 'Cena e telemetria simuladas';
    item def 'Comandos simulados';
    item def 'Parâmetros da missão';
    item def 'Limites e tolerâncias';
    item def 'Cores-alvo';
    item def 'Imagem';
    item def 'Telemetria';
    item def 'Detecções';
    item def 'Estado estimado';
    item def 'Referência de movimento';
    item def 'Comando de velocidade';
    item def 'Eventos de supervisão';
    item def 'Estado da missão';
    item def 'Alarmes';

    port def Entrada {
        in item carga;
    }
    port def Saida {
        out item carga;
    }

    // ================= Nível 0: o sistema e o que está fora dele =================

    part def 'Contexto da missão' {
        doc /* Função global: cumprir sozinho a missão configurada, o quadrado do Projeto 1 ou a busca e a destruição
               simbólica dos balões do Projeto 2, numa sala de aula, com o operador só iniciando e interrompendo.
               Sistema de interesse: estação do operador, aplicação de missão e drone DJI Mini 4 Pro. Fora dele: o
               operador, o ambiente físico e o simulador, que é ambiente de teste e é opcional. */
    }

    part contexto : 'Contexto da missão' {
        part 'Operador' {
            doc /* Ator externo. Prepara o arquivo de configuração, carrega a bateria, inicia e interrompe a missão. */
            out port config : Saida;
            out port bateria : Saida;
            in port painel : Entrada;
        }
        part 'Estação do operador' {
            doc /* Sistema. Notebook com a configuração e o painel de acompanhamento. */
            in port config : Entrada;
            out port painel : Saida;
            out port parametros : Saida;
            in port estado : Entrada;
        }
        part 'Aplicação de missão' {
            doc /* Sistema. A lógica de missão (Python, no notebook) e o adaptador DJI (aplicação Android com o Mobile SDK,
                   no celular ligado ao controle remoto). Não roda no controlador de voo do drone. */
            in port parametros : Entrada;
            out port estado : Saida;
            out port comandos : Saida;
            in port video : Entrada;
            in port sim : Entrada;
            out port simComandos : Saida;
        }
        part 'Drone DJI Mini 4 Pro' {
            doc /* Sistema. Aeronave e controle remoto, fechados, acessados pelo Mobile SDK. */
            in port comandos : Entrada;
            out port video : Saida;
            in port bateria : Entrada;
            in port cena : Entrada;
            out port movimento : Saida;
        }
        part 'Ambiente físico' {
            doc /* Fora do sistema. Sala de aula com paredes, piso, teto, mobiliário e os balões. */
            out port cena : Saida;
            in port movimento : Entrada;
        }
        part 'Simulador (opcional)' {
            doc /* Fora do sistema. Ambiente de teste com a mesma interface do adaptador DJI. Não substitui o voo real. */
            out port sim : Saida;
            in port simComandos : Entrada;
        }

        flow of 'Configuração e comandos' from 'Operador'.config.carga to 'Estação do operador'.config.carga;
        flow of 'Painel e logs' from 'Estação do operador'.painel.carga to 'Operador'.painel.carga;
        flow of 'Parâmetros e comandos' from 'Estação do operador'.parametros.carga to 'Aplicação de missão'.parametros.carga;
        flow of 'Estado da missão e alarmes' from 'Aplicação de missão'.estado.carga to 'Estação do operador'.estado.carga;
        flow of 'Comandos de voo' from 'Aplicação de missão'.comandos.carga to 'Drone DJI Mini 4 Pro'.comandos.carga;
        flow of 'Vídeo e telemetria' from 'Drone DJI Mini 4 Pro'.video.carga to 'Aplicação de missão'.video.carga;
        flow of 'Bateria carregada' from 'Operador'.bateria.carga to 'Drone DJI Mini 4 Pro'.bateria.carga;
        flow of 'Cena visual' from 'Ambiente físico'.cena.carga to 'Drone DJI Mini 4 Pro'.cena.carga;
        flow of 'Empuxo e movimento' from 'Drone DJI Mini 4 Pro'.movimento.carga to 'Ambiente físico'.movimento.carga;
        flow of 'Cena e telemetria simuladas' from 'Simulador (opcional)'.sim.carga to 'Aplicação de missão'.sim.carga;
        flow of 'Comandos simulados' from 'Aplicação de missão'.simComandos.carga to 'Simulador (opcional)'.simComandos.carga;
    }

    // ================= Nível 1: funções alocadas aos elementos =================

    part def 'Sistema de missão' {
        doc /* Paradigma: autonomia em duas camadas. A lógica de missão decide (percepção, estimação, planejamento e
               supervisão) e o controlador de voo da DJI executa e estabiliza, ligados pelo Mobile SDK. A borda tem
               as mesmas entradas e saídas que cruzam a fronteira do sistema no nível 0. */
    }

    part sistema : 'Sistema de missão' {
        in port 'E1 Configuração e comandos (operador)' : Entrada;
        in port 'E2 Bateria carregada (operador)' : Entrada;
        in port 'E3 Cena visual (ambiente)' : Entrada;
        in port 'E4 Cena e telemetria simuladas (simulador)' : Entrada;
        out port 'S1 Painel e logs (operador)' : Saida;
        out port 'S2 Empuxo e movimento (ambiente)' : Saida;
        out port 'S3 Comandos simulados (simulador)' : Saida;

        part 'Configuração' {
            doc /* Estação do operador. Lê e valida o arquivo da missão e repassa os comandos do operador (R01, R03). */
            in port arquivo : Entrada;
            out port cores : Saida;
            out port missao : Saida;
            out port limites : Saida;
        }
        part 'Painel e registro' {
            doc /* Estação do operador. Mostra estado, alvo, distância, tempo, eventos e falhas, e grava os logs (R08). */
            in port estadoMissao : Entrada;
            in port alarmes : Entrada;
            out port painel : Saida;
        }
        part 'Percepção' {
            doc /* Aplicação de missão. Detecta e classifica os balões por cor na imagem e descarta as cores não alvo (R02). */
            in port cores : Entrada;
            in port imagem : Entrada;
            out port deteccoes : Saida;
        }
        part 'Estimação' {
            doc /* Aplicação de missão. Estima posição e velocidade do drone e a distância ao balão, com a incerteza (R04, R05). */
            in port deteccoes : Entrada;
            in port telemetria : Entrada;
            out port paraPlanejador : Saida;
            out port paraSupervisor : Saida;
            out port paraControle : Saida;
        }
        part 'Planejador de missão' {
            doc /* Aplicação de missão. Executa a máquina de estados: escolhe o vértice ou o balão e conta os 60 s (P02, P03, R03). */
            in port missao : Entrada;
            in port estado : Entrada;
            in port eventos : Entrada;
            out port referencia : Saida;
            out port estadoMissao : Saida;
        }
        part 'Controle de aproximação' {
            doc /* Aplicação de missão. Transforma a referência e o estado estimado em comando de velocidade (P01, P04, R04). */
            in port referencia : Entrada;
            in port estado : Entrada;
            out port comando : Saida;
        }
        part 'Supervisor' {
            doc /* Aplicação de missão. Confere tolerâncias, margens, tempo, bateria e enlace, e gera os eventos de falha (P05, R06, R07). */
            in port limites : Entrada;
            in port estado : Entrada;
            out port eventos : Saida;
            out port alarmes : Saida;
        }
        part 'Adaptador DJI (Android)' {
            doc /* Aplicação de missão. Aplicação Android com o Mobile SDK: manda o comando de velocidade e recebe vídeo e
                   telemetria. Em teste, a mesma interface fala com o simulador. */
            in port comando : Entrada;
            in port enlaceIn : Entrada;
            in port simIn : Entrada;
            out port imagem : Saida;
            out port telemetria : Saida;
            out port enlaceOut : Saida;
            out port simOut : Saida;
        }
        part 'Controle remoto' {
            doc /* Drone. Controle remoto compatível com o Mini 4 Pro, ligado ao celular por USB e à aeronave pelo enlace DJI. */
            in port doAdaptador : Entrada;
            in port doDrone : Entrada;
            out port paraAdaptador : Saida;
            out port paraDrone : Saida;
        }
        part 'Aeronave DJI Mini 4 Pro' {
            doc /* Drone. Câmera, sensores de visão e unidade inercial, controlador de voo da DJI, propulsão e bateria. */
            in port bateria : Entrada;
            in port cena : Entrada;
            in port comandos : Entrada;
            out port videoTelemetria : Saida;
            out port movimento : Saida;
        }

        flow of 'Configuração e comandos' from 'E1 Configuração e comandos (operador)'.carga to 'Configuração'.arquivo.carga;
        flow of 'Bateria carregada' from 'E2 Bateria carregada (operador)'.carga to 'Aeronave DJI Mini 4 Pro'.bateria.carga;
        flow of 'Cena visual' from 'E3 Cena visual (ambiente)'.carga to 'Aeronave DJI Mini 4 Pro'.cena.carga;
        flow of 'Cena e telemetria simuladas' from 'E4 Cena e telemetria simuladas (simulador)'.carga to 'Adaptador DJI (Android)'.simIn.carga;
        flow of 'Parâmetros da missão' from 'Configuração'.missao.carga to 'Planejador de missão'.missao.carga;
        flow of 'Limites e tolerâncias' from 'Configuração'.limites.carga to 'Supervisor'.limites.carga;
        flow of 'Cores-alvo' from 'Configuração'.cores.carga to 'Percepção'.cores.carga;
        flow of 'Vídeo e telemetria' from 'Aeronave DJI Mini 4 Pro'.videoTelemetria.carga to 'Controle remoto'.doDrone.carga;
        flow of 'Comandos de voo' from 'Controle remoto'.paraDrone.carga to 'Aeronave DJI Mini 4 Pro'.comandos.carga;
        flow of 'Vídeo e telemetria' from 'Controle remoto'.paraAdaptador.carga to 'Adaptador DJI (Android)'.enlaceIn.carga;
        flow of 'Comandos de voo' from 'Adaptador DJI (Android)'.enlaceOut.carga to 'Controle remoto'.doAdaptador.carga;
        flow of 'Imagem' from 'Adaptador DJI (Android)'.imagem.carga to 'Percepção'.imagem.carga;
        flow of 'Telemetria' from 'Adaptador DJI (Android)'.telemetria.carga to 'Estimação'.telemetria.carga;
        flow of 'Detecções' from 'Percepção'.deteccoes.carga to 'Estimação'.deteccoes.carga;
        flow of 'Estado estimado' from 'Estimação'.paraPlanejador.carga to 'Planejador de missão'.estado.carga;
        flow of 'Estado estimado' from 'Estimação'.paraSupervisor.carga to 'Supervisor'.estado.carga;
        flow of 'Estado estimado' from 'Estimação'.paraControle.carga to 'Controle de aproximação'.estado.carga;
        flow of 'Referência de movimento' from 'Planejador de missão'.referencia.carga to 'Controle de aproximação'.referencia.carga;
        flow of 'Comando de velocidade' from 'Controle de aproximação'.comando.carga to 'Adaptador DJI (Android)'.comando.carga;
        flow of 'Eventos de supervisão' from 'Supervisor'.eventos.carga to 'Planejador de missão'.eventos.carga;
        flow of 'Estado da missão' from 'Planejador de missão'.estadoMissao.carga to 'Painel e registro'.estadoMissao.carga;
        flow of 'Alarmes' from 'Supervisor'.alarmes.carga to 'Painel e registro'.alarmes.carga;
        flow of 'Painel e logs' from 'Painel e registro'.painel.carga to 'S1 Painel e logs (operador)'.carga;
        flow of 'Empuxo e movimento' from 'Aeronave DJI Mini 4 Pro'.movimento.carga to 'S2 Empuxo e movimento (ambiente)'.carga;
        flow of 'Comandos simulados' from 'Adaptador DJI (Android)'.simOut.carga to 'S3 Comandos simulados (simulador)'.carga;

        // rastreabilidade: que elemento atende cada requisito
        satisfy P01 by 'Controle de aproximação';
        satisfy P02 by 'Planejador de missão';
        satisfy P03 by 'Planejador de missão';
        satisfy P04 by 'Controle de aproximação';
        satisfy P05 by 'Supervisor';
        satisfy R01 by 'Configuração';
        satisfy R02 by 'Percepção';
        satisfy R03 by 'Planejador de missão';
        satisfy R04 by 'Estimação';
        satisfy R05 by 'Estimação';
        satisfy R06 by 'Supervisor';
        satisfy R07 by 'Supervisor';
        satisfy R08 by 'Painel e registro';
    }

    // ================= Estados da missão (os mesmos para os dois projetos) =================

    // ---------- Eventos que disparam as transições ----------

    item def 'Iniciar missão' {
        doc /* Comando do operador, com a configuração carregada e o pré-voo aprovado (R01, R03). Se o pré-voo
               reprovar, a missão fica em espera e não decola. */
    }
    item def 'Altura de 1,80 m atingida' {
        doc /* Altura dentro da tolerância declarada no P05 (P01). */
    }
    item def 'Vértice ou alvo escolhido' {
        doc /* P1: próximo vértice da sequência A, B, C, D. P2: balão de cor-alvo detectado e ainda não concluído (R02, R03). */
    }
    item def 'Entrou na faixa' {
        doc /* P1: dentro da tolerância de posição do vértice (P05). P2: 0 < d <= 0,05 m sem colisão (R04). */
    }
    item def 'Saiu da faixa' {
        doc /* Tolerância ou faixa excedida, ou alvo sem confirmação: a contagem zera e o drone volta a se aproximar (P05, R04). */
    }
    item def '60 s contínuos' {
        doc /* 60 s em tempo real sem sair da faixa (P03, R04). */
    }
    item def 'Área desocupada' {
        doc /* Fora da margem do alvo (R06). No P2 o balão fica marcado como concluído e não conta de novo (R04). */
    }
    item def 'Todos concluídos ou sem alvos' {
        doc /* P1: os quatro vértices feitos. P2: todos os balões concluídos, ou a busca terminou sem alvo (R07). */
    }
    item def 'Perdeu detecção ou estimativa' {
        doc /* P2: perdeu o balão de vista ou a distância ficou inválida. P1 e P2: estimativa de posição inválida (R07). */
    }
    item def 'Recuperou ou esgotou a espera' {
        doc /* Recuperou: volta para a busca, o mesmo alvo é escolhido e a contagem recomeça do zero. Esgotou: o alvo
               fica como perdido e a busca segue para o próximo (R07). */
    }
    item def 'No ponto inicial e estável' {
        doc /* P1: chegou de volta em A, acima do ponto de decolagem, e estabilizou (P03, P04). P2: posição de partida. */
    }
    item def 'Toque confirmado' {
        doc /* Pouso confirmado por telemetria (P04). */
    }
    item def 'Falha crítica ou interrupção' {
        doc /* Operador interrompe, bateria insuficiente, perda de comunicação, tempo de missão excedido ou colisão (R03, R07). */
    }
    item def 'Pouso de emergência' {
        doc /* Pouso no lugar. Em sala não vale retorno automático por GNSS (R07). */
    }

    // ---------- A máquina de estados ----------

    state def 'Missão do drone' {
        doc /* P06 pede os estados de decolagem, deslocamento, permanência, retorno, pouso e falha. R07 pede espera,
               recuperação e término seguro adequados a uma sala. */

        entry; then 'Inicialização / Espera';

        state 'Inicialização / Espera' {
            entry action 'carregar configuração (R01) e fazer o pré-voo';
        }

        state 'Missão ativa' {
            doc /* Da decolagem até concluir os alvos. Qualquer falha crítica ou interrupção aqui leva ao término seguro (R07). */
            entry; then 'Decolagem';

            state 'Decolagem' {
                do action 'subir na vertical até 1,80 m (P01)';
            }
            state 'Execução da missão' {
                entry; then '1) Busca / Deslocamento';

                state '1) Busca / Deslocamento' {
                    do action 'P1: ir ao vértice | P2: procurar o alvo';
                }
                state '2) Aproximação' {
                    do action 'P1: tolerância do vértice | P2: 0 < d <= 5 cm';
                }
                state '3) Permanência (60 s)' {
                    entry action 'zerar a contagem';
                    do action 'pairar e contar em tempo real';
                }
                state '4) Afastamento' {
                    do action 'desocupar a área do alvo';
                }

                transition first '1) Busca / Deslocamento' accept 'Vértice ou alvo escolhido' then '2) Aproximação';
                transition first '2) Aproximação' accept 'Entrou na faixa' then '3) Permanência (60 s)';
                transition first '3) Permanência (60 s)' accept 'Saiu da faixa' then '2) Aproximação';
                transition first '3) Permanência (60 s)' accept '60 s contínuos' then '4) Afastamento';
                transition first '4) Afastamento' accept 'Área desocupada' then '1) Busca / Deslocamento';
            }
            state 'Espera / Recuperação' {
                do action 'pairar no lugar e tentar recuperar';
            }

            transition first 'Decolagem' accept 'Altura de 1,80 m atingida' then 'Execução da missão';
            transition first 'Execução da missão' accept 'Perdeu detecção ou estimativa' then 'Espera / Recuperação';
            transition first 'Espera / Recuperação' accept 'Recuperou ou esgotou a espera' then 'Execução da missão';
        }

        state 'Retorno' {
            do action 'voltar ao ponto inicial';
        }
        state 'Pouso suave' {
            do action 'reduzir a velocidade vertical de forma controlada';
        }
        state 'Falha / Término seguro' {
            entry action 'parar a missão, pairar e registrar';
        }

        transition first 'Inicialização / Espera' accept 'Iniciar missão' then 'Missão ativa';
        transition first 'Missão ativa' accept 'Todos concluídos ou sem alvos' then 'Retorno';
        transition first 'Missão ativa' accept 'Falha crítica ou interrupção' then 'Falha / Término seguro';
        transition first 'Retorno' accept 'No ponto inicial e estável' then 'Pouso suave';
        transition first 'Retorno' accept 'Falha crítica ou interrupção' then 'Falha / Término seguro';
        transition first 'Falha / Término seguro' accept 'Pouso de emergência' then 'Pouso suave';
        transition first 'Pouso suave' accept 'Toque confirmado' then done;
    }
}
