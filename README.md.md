\# Robô Caçador de Balões (ESP32-CAM)



Projeto da disciplina de \*\*Sistemas Embarcados\*\* (1º período, Engenharia da Computação, POLI/UPE). Um robô com câmera que reconhece a cor de um balão, vai até ele e o estoura. Também pode ser dirigido manualmente por uma página web servida pelo próprio robô.



Resultado: \*\*melhor desempenho entre os grupos, nota 10\*\*.



\## O que o robô faz



\- \*\*Reconhecimento de cores:\*\* a câmera (ESP32-CAM) analisa cada imagem e conta os pixels da cor escolhida (vermelho, amarelo, azul ou verde). A imagem é dividida em três faixas (esquerda, centro e direita) para saber para que lado virar.

\- \*\*Modo autônomo:\*\* gira procurando o balão, se aproxima corrigindo a direção, estoura e para. Se não houver progresso, recua e gira para tentar de novo.

\- \*\*Modo manual:\*\* controle por botões na página (frente, ré, esquerda, direita, parar).

\- \*\*Interface web:\*\* o robô cria a própria rede Wi-Fi e serve uma página em HTML, CSS e JavaScript, com escolha da cor, início da missão, troca de modo, flash e visão da câmera ao vivo.



\## Hardware



\- ESP32-CAM (AI-Thinker)

\- Ponte H L298N e motores

\- Alimentação para os motores



\## Como usar



1\. Abra `robo\_cacador\_baloes/robo\_cacador\_baloes.ino` na \*\*Arduino IDE\*\* com o suporte a placas ESP32 instalado.

2\. Escolha a placa \*\*AI Thinker ESP32-CAM\*\*.

3\. Em `AP\_SENHA`, defina uma senha de pelo menos 8 caracteres e envie o código para a placa.

4\. Conecte o celular ou o computador à rede Wi-Fi do robô (nome em `AP\_SSID`).

5\. Abra `http://192.168.4.1` no navegador.



\## Autoria



**Projeto desenvolvido em grupo na disciplina de Introdução a Programação**

**Minha parte: reconhecimento de cores com a ESP32-CAM.**

**Autora: Heloisa Paiva do Nascimento (@helonascc)**



\## Vídeo



\[Assista ao robô funcionando](COLE-O-LINK-AQUI)

