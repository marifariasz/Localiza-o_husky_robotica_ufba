# Fusão Sensorial com Filtro de Kalman em ROS

**Autora:** Mariana Farias da Silva

Este pacote foi desenvolvido como parte da atividade da disciplina na UFBA, PPGEE0037 - TOPICOS ESPECIAIS EM ENGENHARIA ELETRICA IV - T01 (2026.1), utilizando o robô Clearpath Husky e o ambiente simulado do laboratório LaR no Gazebo.

> **Aviso Importante:** É obrigatório ter o ambiente simulado `lar_gazebo` clonado e configurado no seu computador para que este projeto funcione. A execução do pacote depende do contêiner Docker e do modelo do robô fornecidos por ele (https://github.com/lar-deeufba/lar_gazebo).

## Objetivo

Comparar o desempenho de três configurações de Fusão Sensorial usando o Filtro de Kalman Estendido (EKF) do pacote `robot_localization`:

1. **Modo 1:** Odometria
2. **Modo 2:** Odometria + IMU
3. **Modo 3:** Odometria + IMU + GPS

Para a correta utilização do GPS no Filtro, foi implementado um nó customizado em Python (`gps_to_odom.py`) que converte os dados brutos de latitude e longitude do tópico `/navsat/fix` para coordenadas locais Cartesianas (x, y) via aproximação equirretangular local. O resultado é publicado no tópico `/gps/odom` no formato `nav_msgs/Odometry`.

Um nó avaliador (`evaluate_metrics.py`) foi criado para escutar as saídas do EKF e do Ground Truth (`/gazebo_ground_truth/odom`) sincronizadas no tempo, fornecendo métricas de desempenho e gráficos.

## Como Executar

Este projeto foi feito para rodar dentro do ambiente Docker fornecido pelo `lar_gazebo`.

1. **Inicie o simulador Gazebo (Terminal 1):**
   Vá para a pasta onde você clonou o ambiente `lar_gazebo`:
   ```bash
   cd caminho/para/o/lar_gazebo
   ./scripts/run_husky.sh
   ```

2. **Execute o Filtro e a Avaliação (Terminal 2):**
   Lembre-se que **todos os comandos ROS precisam ser executados dentro do Docker**. Abra um novo terminal e faça o seguinte:
   ```bash
   # 1. Vá para a pasta do laboratório
   cd caminho/para/o/lar_gazebo
   
   # 2. Entre no container Docker
   ./scripts/shell.sh
   
   # 3. Vá para a raiz do workspace dentro do container
   cd /ws

   # 4. Compile e execute o código
   catkin build
   source devel/setup.bash

   # Execute a avaliação simultânea dos 3 modos (Odometria, Odom+IMU, Odom+IMU+GPS)
   roslaunch localizacao_husky_robotica test_fusion_all.launch
   ```

3. **Movimente o robô pelo cenário (Terminal 3):**
   Novamente, abra um novo terminal, vá até a pasta e entre no container para executar o controle:
   ```bash
   cd caminho/para/o/lar_gazebo
   ./scripts/shell.sh

   rosrun teleop_twist_keyboard teleop_twist_keyboard.py cmd_vel:=/husky_velocity_controller/cmd_vel
   ```
   Após mover o robô livremente, cancele o processo no Terminal 2 com `Ctrl+C`. O script exibirá as métricas de erro (RMSE, posições, orientação) no próprio terminal e salvará a imagem correspondente da trajetória.

## Métricas Extraídas

A **avaliação simultânea** roda os 3 filtros ao mesmo tempo, permitindo uma comparação direta e justa na exata mesma trajetória percorrida pelo robô. As seguintes métricas são extraídas:

- Erro de posição absoluto a cada instante.
- RMSE (Root Mean Square Error).
- Erro Final da Posição.
- Erro médio de Orientação (Yaw).

### Resultados do Teste Simultâneo

Para a avaliação simultânea com a coleta de **724 amostras** (pontos de comparação com o Ground Truth), as métricas finais extraídas foram:

| Modo de Fusão | Sensores Utilizados | RMSE | Erro Final | Erro Yaw Médio |
| :--- | :--- | :--- | :--- | :--- |
| **Modo 1** | Somente Odometria | `1.3814 m` | `1.3515 m` | `16.52 graus` |
| **Modo 2** | Odometria + IMU | `0.1848 m` | `0.4242 m` | `0.09 graus` |
| **Modo 3** | Odometria + IMU + GPS | `0.0070 m` | `0.0034 m` | `0.09 graus` |

Os números mostram a contribuição de cada sensor adicionado ao filtro. Passar da odometria pura (Modo 1) para a fusão com a IMU (Modo 2) reduz bastante o RMSE, e o efeito aparece sobretudo na orientação: o erro de Yaw cai de 16,52° para 0,09°. Ou seja, a IMU é o sensor que corrige o ângulo.

Acrescentar o GPS (Modo 3) reduz ainda mais o erro de posição, levando RMSE e Erro Final para a casa do milímetro. O erro de Yaw fica igual ao do Modo 2 (0,09°), porque o GPS adiciona informação de posição, e não de orientação. Vale notar o Erro Final do Modo 2 (0,4242 m), maior que o seu RMSE (0,1848 m): isso indica drift, ou seja, o desvio de posição é maior no fim do percurso do que na média, por faltar uma referência absoluta. No Modo 3, RMSE e Erro Final ficam ambos próximos de zero.

## Discussão dos Resultados

Através da execução dos três modos pelo laboratório, observam-se os seguintes padrões:

- **Somente Odometria (Modo 1):** A odometria de rodas é suscetível a escorregamentos e ruídos nos encoders. Sem correções, a estimativa diverge da posição real (Ground Truth) com erro cumulativo.
- **Odometria + IMU (Modo 2):** A IMU melhora a estimativa de orientação (Yaw) e suaviza o movimento com os acelerômetros e giroscópios. A trajetória acompanha o GT no curto prazo, mas, sem uma referência absoluta, o erro de translação volta a divergir (drift) em simulações mais longas.
- **Odometria + IMU + GPS (Modo 3):** O GPS fornece ao filtro leituras de posição absoluta. Apesar do ruído das coordenadas, o EKF combina a referência do GPS com a estimativa local da IMU/Odometria e limita o drift. O erro deixa de ser cumulativo ao longo do tempo, e o RMSE final é o menor entre os três modos.

## Gráficos Gerados

Abaixo estão os gráficos comparando a estimativa do Filtro de Kalman com o Ground Truth da simulação.

### Comparação Simultânea (Todos os Modos)

![Comparação Simultânea](grafico_comparativo_todos_modos.png)

- **Painel superior (trajetórias no plano XY):** o Modo 3 (verde) se sobrepõe ao Ground Truth (preto). O Modo 1 (vermelho) é o que mais se afasta do percurso real e extrapola a região percorrida pelo robô. O Modo 2 (laranja) mantém o formato geral da trajetória, mas corta caminho nas curvas.
- **Painel inferior (erro absoluto ao longo do tempo):** até cerca de 60 s os três modos ficam próximos de zero. A partir desse ponto, o Modo 1 cresce de forma contínua e atinge cerca de 3,6 m no fim da execução. O Modo 2 sobe junto no início, mas estabiliza em um patamar menor (pico em torno de 0,6 m) e recua nos instantes finais. O Modo 3 fica próximo de zero durante toda a trajetória.
